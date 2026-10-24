"""Download satellite tiles for a field BEFORE going offline: tiles/{z}/{x}/{y}.{ext} (design section 22).

    python tools/cache_tiles.py --mission field.kml --zoom 14-16
    python tools/cache_tiles.py --bbox=-35.3636,149.1646,-35.3629,149.1658 --zoom 14-16 --source eox_s2cloudless_2020

The tile source comes from gcs_config.json tiles.sources (URL template with {z} {x} {y}). Only use a source
whose licence allows bulk download and offline use. The default EOX Sentinel-2 cloudless layer is CC BY-NC-SA
4.0 (offline use with attribution, non-commercial) at ~10 m resolution (useful to about z16). For more detail
render your own orthophoto to XYZ tiles into tiles/, or configure a "custom" source you are licensed to cache.
OpenStreetMap's public tile servers, Google, Bing and Esri World Imagery forbid bulk/offline caching and are
refused here.

The GCS never downloads anything; it serves whatever is in tiles/ and draws a grid where nothing is cached.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gcs.config import ConfigError, load_config  # noqa: E402
from gcs.tiles import MAX_ZOOM, count_tiles, tiles_for_bbox  # noqa: E402

USER_AGENT = "RescueSwarm-tilecache/1.0"
FORBIDDEN_HOSTS = ("openstreetmap.org", "openstreetmap.fr", "google.", "googleapis.com", "virtualearth.net",
                   "bing.com", "arcgisonline.com", "arcgis.com")
LICENCE_NOTES = {"eox_s2cloudless_2020": "CC BY-NC-SA 4.0: offline use permitted with attribution, non-commercial."}
M_PER_DEG = 111_320.0
RETRIES = 3
DEFAULT_BUFFER_M = 300.0


class CacheError(RuntimeError):
    pass


# ---------------------------------------------------------------------------------------------- boundary input
def _ring_from_geojson(obj) -> list[tuple[float, float]]:
    """Largest polygon exterior ring of a FeatureCollection/Feature/Polygon/MultiPolygon, as (lat, lon)."""
    rings = []

    def walk(g):
        if not isinstance(g, dict):
            return
        t = g.get("type")
        if t == "FeatureCollection":
            for f in g.get("features", []):
                walk(f)
        elif t == "Feature":
            walk(g.get("geometry"))
        elif t == "Polygon":
            rings.append(g["coordinates"][0])
        elif t == "MultiPolygon":
            rings.extend(p[0] for p in g["coordinates"])

    walk(obj)
    if not rings:
        raise CacheError("no Polygon found in GeoJSON")
    ring = max(rings, key=len)
    return [(float(c[1]), float(c[0])) for c in ring]


def boundary_points(path: str) -> list[tuple[float, float]]:
    """Minimal boundary reader (.poly, .waypoints, GeoJSON, demo-config JSON) for picking a bbox.
    Full validation is gcs/mission_file.py's job (G2); here we only need the extent."""
    p = Path(path)
    text = p.read_text(encoding="utf-8", errors="replace")
    ext = p.suffix.lower()
    pts: list[tuple[float, float]] = []
    if ext == ".poly":
        for line in text.splitlines():
            line = line.split("#", 1)[0].strip()
            if line:
                a, b = line.split()[:2]
                pts.append((float(a), float(b)))
    elif ext in (".waypoints", ".txt"):
        lines = text.splitlines()
        if not lines or not lines[0].startswith("QGC WPL"):
            raise CacheError("not a QGC WPL .waypoints file")
        rows = [ln.split("\t") for ln in lines[1:] if ln.strip()]
        fence = [(float(r[8]), float(r[9])) for r in rows if len(r) >= 12 and int(float(r[3])) == 5001]
        wps = [(float(r[8]), float(r[9])) for r in rows
               if len(r) >= 12 and int(r[0]) > 0 and int(float(r[3])) == 16 and (float(r[8]), float(r[9])) != (0.0, 0.0)]
        pts = fence or wps
    elif ext in (".geojson", ".json"):
        obj = json.loads(text)
        if isinstance(obj, dict) and "boundary_latlon" in obj:
            pts = [(float(a), float(b)) for a, b in obj["boundary_latlon"]]
        else:
            pts = _ring_from_geojson(obj)
    else:
        raise CacheError(f"unsupported mission file type {ext!r} for --mission (use .poly/.waypoints/.geojson or --bbox)")
    if len(pts) < 2:
        raise CacheError(f"{path}: fewer than 2 boundary points")
    return pts


def bbox_of(points, buffer_m: float = 0.0) -> tuple[float, float, float, float]:
    lats = [a for a, _ in points]
    lons = [b for _, b in points]
    s, n, w, e = min(lats), max(lats), min(lons), max(lons)
    dlat = buffer_m / M_PER_DEG
    dlon = buffer_m / (M_PER_DEG * max(math.cos(math.radians((s + n) / 2)), 1e-6))
    return s - dlat, w - dlon, n + dlat, e + dlon


def parse_bbox(text: str) -> tuple[float, float, float, float]:
    try:
        s, w, n, e = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("expected S,W,N,E in degrees")
    if not (-90 <= s <= n <= 90 and -180 <= w <= e <= 180):
        raise argparse.ArgumentTypeError("bbox must satisfy S<=N, W<=E within lat/lon ranges")
    return s, w, n, e


def parse_zoom(text: str) -> tuple[int, int]:
    try:
        a, _, b = text.partition("-")
        zmin, zmax = int(a), int(b or a)
    except ValueError:
        raise argparse.ArgumentTypeError("expected Z or ZMIN-ZMAX")
    if not 0 <= zmin <= zmax <= MAX_ZOOM:
        raise argparse.ArgumentTypeError(f"zoom must be within 0..{MAX_ZOOM} and min <= max")
    return zmin, zmax


def check_source_allowed(url: str) -> None:
    host = (urlparse(url).hostname or "").lower()
    for bad in FORBIDDEN_HOSTS:
        if bad in host:
            raise CacheError(f"refusing tile host {host!r}: its terms do not allow bulk/offline caching")


# ---------------------------------------------------------------------------------------------- download
def fetch(url: str, opener, sleep, timeout: float = 20.0) -> bytes | None:
    """Bytes, or None for a definite miss (HTTP 404/204). Raises CacheError after RETRIES failed attempts."""
    last = None
    for attempt in range(RETRIES):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with opener(req, timeout=timeout) as resp:
                status = getattr(resp, "status", 200)
                if status == 204:
                    return None
                data = resp.read()
            if not data:
                raise CacheError("empty response")
            return data
        except urllib.error.HTTPError as e:
            if e.code in (404, 204):
                return None
            last = e
        except Exception as e:           # URLError, timeouts, connection resets
            last = e
        sleep(1.0 * (attempt + 1))
    raise CacheError(f"{url}: {last}")


def write_atomic(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".part")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def cache(bbox, zmin: int, zmax: int, *, source_name: str, url: str, ext: str, attribution: str, out: Path,
          max_tiles: int = 4000, rate: float = 4.0, opener=urllib.request.urlopen, sleep=time.sleep,
          log=print) -> dict:
    check_source_allowed(url)
    n = count_tiles(bbox, zmin, zmax)
    if n > max_tiles:
        raise CacheError(f"{n} tiles requested for z{zmin}-{zmax}, more than --max-tiles {max_tiles}; "
                         "narrow the bbox/zoom or raise the limit")
    stats = {"total": n, "fetched": 0, "skipped": 0, "missing": 0, "failed": 0}
    min_gap = 1.0 / rate if rate > 0 else 0.0
    last_t = None
    for z in range(zmin, zmax + 1):
        for x, y in tiles_for_bbox(*bbox, z):
            dst = out / str(z) / str(x) / f"{y}.{ext}"
            if dst.is_file():
                stats["skipped"] += 1
                continue
            if last_t is not None and min_gap:
                wait = min_gap - (time.monotonic() - last_t)
                if wait > 0:
                    sleep(wait)
            last_t = time.monotonic()
            try:
                data = fetch(url.format(z=z, x=x, y=y), opener, sleep)
            except CacheError as e:
                stats["failed"] += 1
                log(f"FAILED z{z} {x}/{y}: {e}")
                continue
            if data is None:
                stats["missing"] += 1
                continue
            write_atomic(dst, data)
            stats["fetched"] += 1
    meta_path = out / "source.json"
    zooms = set(range(zmin, zmax + 1))
    if meta_path.is_file():
        try:
            old = json.loads(meta_path.read_text(encoding="utf-8"))
            if old.get("source") == source_name:
                zooms |= set(old.get("zooms", []))
        except (OSError, ValueError):
            pass
    meta = {"source": source_name, "url": url, "attribution": attribution,
            "licence_note": LICENCE_NOTES.get(source_name, "confirm the source licence allows offline caching"),
            "fetched_at": datetime.now().astimezone().isoformat(timespec="seconds"), "zooms": sorted(zooms),
            "bbox": list(bbox), "ext": ext}
    out.mkdir(parents=True, exist_ok=True)
    write_atomic(meta_path, json.dumps(meta, indent=2).encode("utf-8"))
    return stats


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Cache map tiles for offline use by the RescueSwarm GCS")
    ap.add_argument("--config", default=str(ROOT / "gcs_config.json"), help="gcs_config.json with tiles.sources")
    ap.add_argument("--source", default=None, help="tile source name from the config (default: tiles.default_source)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--bbox", type=parse_bbox, help="S,W,N,E in degrees (write --bbox=-35.36,... when S is negative)")
    g.add_argument("--mission", help="boundary file (.poly, .waypoints, .geojson)")
    ap.add_argument("--buffer-m", type=float, default=None,
                    help=f"margin around the area (default {DEFAULT_BUFFER_M:.0f} m for --mission, 0 for --bbox)")
    ap.add_argument("--zoom", type=parse_zoom, default=(14, 19), help="Z or ZMIN-ZMAX (default 14-19)")
    ap.add_argument("--out", default=None, help="output directory (default: tiles.dir from the config)")
    ap.add_argument("--max-tiles", type=int, default=4000, help="refuse larger downloads (default 4000)")
    ap.add_argument("--rate", type=float, default=4.0, help="max requests per second (default 4)")
    return ap


def run(argv=None, opener=urllib.request.urlopen, sleep=time.sleep) -> int:
    a = build_parser().parse_args(argv)
    try:
        cfg = load_config(a.config)
        name = a.source or cfg.tiles.default_source
        src = cfg.tiles.sources.get(name)
        if src is None:
            raise CacheError(f"unknown tile source {name!r}; configured: {sorted(cfg.tiles.sources)}")
        if not src.url:
            raise CacheError(f"tile source {name!r} has no URL template in {a.config}")
        if a.bbox:                       # explicit bbox: used as given unless --buffer-m is passed
            bbox = a.bbox
            if a.buffer_m:
                bbox = bbox_of([(bbox[0], bbox[1]), (bbox[2], bbox[3])], a.buffer_m)
        else:
            bbox = bbox_of(boundary_points(a.mission), DEFAULT_BUFFER_M if a.buffer_m is None else a.buffer_m)
        zmin, zmax = a.zoom
        if zmax > src.max_zoom:
            print(f"note: source {name} is useful only up to z{src.max_zoom}; limiting to z{zmin}-{src.max_zoom}")
            zmax = src.max_zoom
            if zmin > zmax:
                raise CacheError(f"requested zooms are all above the source max_zoom {src.max_zoom}")
        out = Path(a.out) if a.out else cfg.tiles_dir
        n = count_tiles(bbox, zmin, zmax)
        print(f"{name}: bbox S{bbox[0]:.6f} W{bbox[1]:.6f} N{bbox[2]:.6f} E{bbox[3]:.6f}, z{zmin}-{zmax}, "
              f"{n} tiles -> {out}")
        stats = cache(bbox, zmin, zmax, source_name=name, url=src.url, ext=src.ext, attribution=src.attribution,
                      out=out, max_tiles=a.max_tiles, rate=a.rate, opener=opener, sleep=sleep)
    except (CacheError, ConfigError, OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(f"done: {stats}")
    if stats["failed"] and not stats["fetched"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(run())
