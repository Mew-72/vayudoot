"""Mission boundary file loading and validation (design section 9, brief task 4).

The organisers hand out the search-area boundary during the 5-minute setup. Accepted formats:
Mission Planner / QGC ``.waypoints`` (or ``.txt`` with a ``QGC WPL`` header; fence-vertex rows 5001 preferred),
Mission Planner ``.poly``, ``.kml``, ``.kmz``, ``.geojson``/``.json`` and ``.csv`` (lat/lon columns).

``parse_mission_file`` returns a validated ``MissionFile`` or raises ``MissionFileError(code, detail)``.
Error codes: FILE_TOO_LARGE, UNSUPPORTED_FORMAT, PARSE_ERROR, UNSAFE_XML, BAD_COORDINATE, TOO_FEW_POINTS,
SELF_INTERSECTING, AREA_TOO_LARGE. Errors are recoverable: the GCS keeps its previous state.
Pure functions, stdlib + shapely only.
"""
from __future__ import annotations

import csv
import io
import json
import math
import re
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass
from pathlib import PurePath

from shapely.geometry import Polygon
from shapely.validation import explain_validity

from geo import LocalFrame

MAX_FILE_BYTES = 5 * 1024 * 1024
MAX_KMZ_UNCOMPRESSED = 20 * 1024 * 1024
MAX_AREA_HA = 10.0
AREA_TOLERANCE = 0.15            # 10 ha + 15 % -> error above 11.5 ha
SMALL_AREA_HA = 0.2
MAX_VERTICES_WARN = 100
CMD_WAYPOINT = 16
CMD_FENCE_VERTEX = 5001          # MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
FORMATS = {".waypoints": "waypoints", ".txt": "waypoints", ".poly": "poly", ".kml": "kml", ".kmz": "kmz",
           ".geojson": "geojson", ".json": "geojson", ".csv": "csv"}
LAT_NAMES = {"lat", "latitude"}
LON_NAMES = {"lon", "lng", "long", "longitude"}
_UNSAFE_XML_RE = re.compile(rb"<!\s*(DOCTYPE|ENTITY)", re.I)

LatLon = tuple[float, float]


@dataclass(frozen=True)
class MissionFile:
    name: str
    source_format: str
    boundary_ll: tuple[LatLon, ...]
    home_ll: LatLon | None
    area_m2: float
    warnings: tuple[str, ...]


class MissionFileError(ValueError):
    def __init__(self, code: str, detail: str):
        super().__init__(f"{code}: {detail}")
        self.code = code
        self.detail = detail


# ---------------------------------------------------------------------------------------------- helpers
def _text(data: bytes | str) -> str:
    return data if isinstance(data, str) else data.decode("utf-8-sig", errors="replace")


def _num(s: str, what: str) -> float:
    try:
        v = float(s)
    except (TypeError, ValueError):
        raise MissionFileError("PARSE_ERROR", f"{what}: {s!r} is not a number") from None
    return v


def _ring_area_m2(points: list[LatLon]) -> float:
    if len(points) < 3:
        return 0.0
    lat0 = sum(p[0] for p in points) / len(points)
    lon0 = sum(p[1] for p in points) / len(points)
    f = LocalFrame(lat0, lon0)
    xy = [f.to_xy(la, lo) for la, lo in points]
    s = 0.0
    for (x1, y1), (x2, y2) in zip(xy, xy[1:] + xy[:1]):
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


def clean_points(points: list[LatLon]) -> list[LatLon]:
    """Range-check coordinates; drop consecutive duplicates and the closing duplicate."""
    out: list[LatLon] = []
    for i, (lat, lon) in enumerate(points):
        if not (math.isfinite(lat) and math.isfinite(lon)) or not -90 <= lat <= 90 or not -180 <= lon <= 180:
            raise MissionFileError("BAD_COORDINATE", f"vertex {i + 1}: lat {lat}, lon {lon} out of range")
        p = (float(lat), float(lon))
        if not out or out[-1] != p:
            out.append(p)
    while len(out) > 1 and out[-1] == out[0]:
        out.pop()
    return out


# ---------------------------------------------------------------------------------------------- parsers
def parse_waypoints(text: str):
    lines = [ln for ln in _text(text).splitlines() if ln.strip()]
    if not lines or not lines[0].strip().startswith("QGC WPL"):
        raise MissionFileError("PARSE_ERROR", "not a QGC WPL waypoints file (first line must start with 'QGC WPL')")
    fence, wps, home = [], [], None
    for n, line in enumerate(lines[1:], start=2):
        f = line.split()
        if len(f) < 12:
            raise MissionFileError("PARSE_ERROR", f"line {n}: expected 12 columns, got {len(f)}")
        seq = int(_num(f[0], f"line {n} seq"))
        cmd = int(_num(f[3], f"line {n} command"))
        lat, lon = _num(f[8], f"line {n} lat"), _num(f[9], f"line {n} lon")
        if seq == 0:
            if (lat, lon) != (0.0, 0.0):
                home = (lat, lon)
            continue
        if cmd == CMD_FENCE_VERTEX:
            fence.append((lat, lon))
        elif cmd == CMD_WAYPOINT and (lat, lon) != (0.0, 0.0):
            wps.append((lat, lon))
    warnings = []
    if fence:
        pts = fence
        if wps:
            warnings.append(f"used the {len(fence)} fence-vertex rows (5001); ignored {len(wps)} waypoint rows")
    else:
        pts = wps
    return pts, home, warnings


def parse_poly(text: str):
    pts = []
    for n, line in enumerate(_text(text).splitlines(), start=1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        f = line.replace(",", " ").split()
        if len(f) < 2:
            raise MissionFileError("PARSE_ERROR", f"line {n}: expected 'lat lon'")
        pts.append((_num(f[0], f"line {n} lat"), _num(f[1], f"line {n} lon")))
    return pts, None, []


def _local(tag) -> str:
    return tag.rsplit("}", 1)[-1] if isinstance(tag, str) else ""


def _kml_coords(text: str) -> list[LatLon]:
    pts = []
    for tup in text.split():
        f = tup.split(",")
        if len(f) < 2:
            raise MissionFileError("PARSE_ERROR", f"KML coordinate {tup!r} is not lon,lat[,alt]")
        pts.append((_num(f[1], "KML latitude"), _num(f[0], "KML longitude")))
    return pts


def parse_kml(text: str | bytes):
    raw = text.encode("utf-8") if isinstance(text, str) else text
    if _UNSAFE_XML_RE.search(raw):
        raise MissionFileError("UNSAFE_XML", "DOCTYPE/ENTITY declarations are not allowed in KML")
    try:
        root = ET.fromstring(raw)
    except ET.ParseError as e:
        raise MissionFileError("PARSE_ERROR", f"KML is not well-formed XML: {e}") from None
    rings = []
    for poly in (el for el in root.iter() if _local(el.tag) == "Polygon"):
        ring_el = None
        for ob in (el for el in poly.iter() if _local(el.tag) == "outerBoundaryIs"):
            ring_el = ob
            break
        search = ring_el if ring_el is not None else poly
        coords = next((el for el in search.iter() if _local(el.tag) == "coordinates"), None)
        if coords is not None and coords.text and coords.text.strip():
            rings.append(clean_points(_kml_coords(coords.text)))
    if not rings:
        raise MissionFileError("PARSE_ERROR", "no Polygon outerBoundaryIs/LinearRing/coordinates in KML")
    warnings = []
    ring = rings[0]
    if len(rings) > 1:
        ring = max(rings, key=_ring_area_m2)
        warnings.append(f"KML has {len(rings)} polygons; using the largest")
    return ring, None, warnings


def parse_kmz(data: bytes):
    try:
        zf = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise MissionFileError("PARSE_ERROR", "KMZ is not a valid zip archive") from None
    with zf:
        infos = zf.infolist()
        total = sum(i.file_size for i in infos)
        if total > MAX_KMZ_UNCOMPRESSED:
            raise MissionFileError("FILE_TOO_LARGE",
                                   f"KMZ expands to {total / 1e6:.0f} MB (limit {MAX_KMZ_UNCOMPRESSED // 2**20} MB)")
        kmls = [i for i in infos if i.filename.lower().endswith(".kml") and not i.is_dir()]
        doc = next((i for i in kmls if PurePath(i.filename).name.lower() == "doc.kml"), None) or \
            (kmls[0] if kmls else None)
        if doc is None:
            raise MissionFileError("PARSE_ERROR", "KMZ contains no .kml file")
        with zf.open(doc) as fh:
            raw = fh.read(MAX_KMZ_UNCOMPRESSED + 1)
        if len(raw) > MAX_KMZ_UNCOMPRESSED:
            raise MissionFileError("FILE_TOO_LARGE", "KML inside the KMZ is larger than declared")
    return parse_kml(raw)


def parse_geojson(text: str):
    try:
        obj = json.loads(_text(text))
    except ValueError as e:
        raise MissionFileError("PARSE_ERROR", f"not valid JSON: {e}") from None
    rings_raw = []

    def walk(g, depth=0):
        if not isinstance(g, dict) or depth > 20:
            return
        t = g.get("type")
        if t == "FeatureCollection":
            for f in g.get("features") or []:
                walk(f, depth + 1)
        elif t == "Feature":
            walk(g.get("geometry"), depth + 1)
        elif t == "GeometryCollection":
            for sub in g.get("geometries") or []:
                walk(sub, depth + 1)
        elif t == "Polygon":
            c = g.get("coordinates")
            if isinstance(c, list) and c:
                rings_raw.append(c[0])
        elif t == "MultiPolygon":
            for p in g.get("coordinates") or []:
                if isinstance(p, list) and p:
                    rings_raw.append(p[0])

    walk(obj)
    if not rings_raw:
        raise MissionFileError("PARSE_ERROR", "no Polygon or MultiPolygon found in GeoJSON")
    rings = []
    for r in rings_raw:
        pts = []
        for c in r if isinstance(r, list) else []:
            if not isinstance(c, list) or len(c) < 2:
                raise MissionFileError("PARSE_ERROR", "GeoJSON positions must be [lon, lat]")
            if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in c[:2]):
                raise MissionFileError("PARSE_ERROR", "GeoJSON positions must be numbers")
            pts.append((float(c[1]), float(c[0])))
        rings.append(clean_points(pts))
    warnings = []
    ring = rings[0]
    if len(rings) > 1:
        ring = max(rings, key=_ring_area_m2)
        warnings.append(f"GeoJSON has {len(rings)} polygons; using the largest")
    return ring, None, warnings


def parse_csv(text: str):
    lines = [ln for ln in _text(text).splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    if not lines:
        raise MissionFileError("PARSE_ERROR", "CSV is empty")
    first = lines[0]
    delim = "\t" if "\t" in first else (";" if ";" in first and "," not in first else ",")
    rows = [[c.strip() for c in r] for r in csv.reader(lines, delimiter=delim)]
    rows = [r for r in rows if any(r)]

    def numeric(r):
        try:
            [float(c) for c in r[:2]]
            return len(r) >= 2
        except ValueError:
            return False

    warnings = []
    if not numeric(rows[0]):
        head = [c.lower() for c in rows[0]]
        lat_i = next((i for i, c in enumerate(head) if c in LAT_NAMES), None)
        lon_i = next((i for i, c in enumerate(head) if c in LON_NAMES), None)
        if lat_i is None or lon_i is None:
            raise MissionFileError("PARSE_ERROR", "CSV header must name a lat/latitude and a lon/lng/longitude column")
        body = rows[1:]
        pts = []
        for n, r in enumerate(body, start=2):
            if len(r) <= max(lat_i, lon_i):
                raise MissionFileError("PARSE_ERROR", f"CSV row {n}: missing lat/lon")
            pts.append((_num(r[lat_i], f"CSV row {n} lat"), _num(r[lon_i], f"CSV row {n} lon")))
    else:
        pts = []
        for n, r in enumerate(rows, start=1):
            if len(r) < 2:
                raise MissionFileError("PARSE_ERROR", f"CSV row {n}: expected lat,lon")
            pts.append((_num(r[0], f"CSV row {n} lat"), _num(r[1], f"CSV row {n} lon")))
        if any(abs(a) > 90 for a, _ in pts):
            pts = [(b, a) for a, b in pts]
            warnings.append("CSV has no header and the first column exceeds 90: read columns as lon,lat (swapped)")
    return pts, None, warnings


# ---------------------------------------------------------------------------------------------- top level
def file_format(filename: str, data: bytes) -> str:
    ext = PurePath(filename or "").suffix.lower()
    fmt = FORMATS.get(ext)
    if fmt is None:
        raise MissionFileError("UNSUPPORTED_FORMAT",
                               f"{ext or 'no extension'}: use .waypoints, .poly, .kml, .kmz, .geojson, .json or .csv")
    if ext == ".txt" and not _text(data[:64]).lstrip().startswith("QGC WPL"):
        raise MissionFileError("UNSUPPORTED_FORMAT", ".txt files are accepted only as QGC WPL waypoint files")
    return fmt


def parse_points(filename: str, data: bytes):
    """Dispatch by extension and parse; no area/shape validation.
    Returns (format, cleaned points, home_ll, warnings). Also used by tools/cache_tiles.py for the bbox."""
    if len(data) > MAX_FILE_BYTES:
        raise MissionFileError("FILE_TOO_LARGE", f"{len(data) / 2**20:.1f} MB (limit {MAX_FILE_BYTES // 2**20} MB)")
    fmt = file_format(filename, data)
    if fmt == "kmz":
        pts, home, warnings = parse_kmz(data)
    elif fmt == "kml":
        pts, home, warnings = parse_kml(data)
    else:
        parser = {"waypoints": parse_waypoints, "poly": parse_poly, "geojson": parse_geojson, "csv": parse_csv}[fmt]
        pts, home, warnings = parser(_text(data))
    pts = clean_points(pts)
    if home is not None:
        home = clean_points([home])[0]
    return fmt, pts, home, list(warnings)


def validate_boundary(points, *, max_area_ha: float = MAX_AREA_HA, tolerance: float = AREA_TOLERANCE):
    """Shape checks in the mission LocalFrame (origin = vertex mean). Returns (area_m2, warnings)."""
    points = list(points)
    if len(set(points)) < 3:
        raise MissionFileError("TOO_FEW_POINTS", f"{len(set(points))} distinct vertices; a boundary needs at least 3")
    lat0 = sum(p[0] for p in points) / len(points)
    lon0 = sum(p[1] for p in points) / len(points)
    f = LocalFrame(lat0, lon0)
    poly = Polygon([f.to_xy(la, lo) for la, lo in points])
    if not poly.is_valid or poly.area <= 0:
        raise MissionFileError("SELF_INTERSECTING", explain_validity(poly) if not poly.is_valid else "zero area")
    area = poly.area
    ha = area / 10_000.0
    limit = max_area_ha * (1.0 + tolerance)
    if ha > limit:
        raise MissionFileError("AREA_TOO_LARGE", f"area {ha:.2f} ha exceeds {max_area_ha:g} ha + {tolerance:.0%} "
                                                 f"({limit:.1f} ha)")
    warnings = []
    if ha > max_area_ha:
        warnings.append(f"area {ha:.2f} ha is above the {max_area_ha:g} ha brief limit (within tolerance)")
    if ha < SMALL_AREA_HA:
        warnings.append(f"area {ha:.2f} ha is very small; check the file is the search area")
    if poly.convex_hull.area - area > 1e-3 * area:
        warnings.append("boundary is non-convex: transits are routed inside the safe area")
    if len(points) > MAX_VERTICES_WARN:
        warnings.append(f"boundary has {len(points)} vertices; the fence is simplified for upload")
    return area, warnings


def _display_name(filename: str) -> str:
    name = PurePath((filename or "").replace("\\", "/")).name
    name = "".join(c for c in name if c.isprintable())
    return name[:100] or "mission"


def parse_mission_file(filename: str, data: bytes) -> MissionFile:
    fmt, pts, home, warnings = parse_points(filename, data)
    area, more = validate_boundary(pts)
    return MissionFile(name=_display_name(filename), source_format=fmt, boundary_ll=tuple(pts), home_ll=home,
                       area_m2=area, warnings=tuple(warnings + more))
