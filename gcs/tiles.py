"""Slippy-map (XYZ, Web Mercator) tile maths, cached-tile lookup and the offline grid fallback (section 22).

Tiles live in tiles/{z}/{x}/{y}.jpg|.png, filled beforehand by tools/cache_tiles.py (or by dropping in the
team's own orthophoto rendered with e.g. gdal2tiles --xyz). Nothing here touches the network.
"""
from __future__ import annotations

import functools
import json
import math
import struct
import zlib
from pathlib import Path
from typing import Iterator

MAX_ZOOM = 22
TILE_SIZE = 256
MAX_LAT = 85.0511287798066


def deg2tile(lat: float, lon: float, z: int) -> tuple[int, int]:
    """Tile (x, y) containing the point at zoom z (clamped to the valid range)."""
    n = 1 << z
    lat = max(-MAX_LAT, min(MAX_LAT, lat))
    x = int((lon + 180.0) / 360.0 * n)
    lat_r = math.radians(lat)
    y = int((1.0 - math.asinh(math.tan(lat_r)) / math.pi) / 2.0 * n)
    return min(max(x, 0), n - 1), min(max(y, 0), n - 1)


def tile2deg(x: int, y: int, z: int) -> tuple[float, float]:
    """(lat, lon) of the tile's north-west corner."""
    n = 1 << z
    lon = x / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    return lat, lon


def tile_range(south: float, west: float, north: float, east: float, z: int) -> tuple[int, int, int, int]:
    """(x0, x1, y0, y1) inclusive tile index ranges covering the bbox at zoom z."""
    if south > north or west > east:
        raise ValueError("bbox must be south <= north and west <= east")
    x0, y0 = deg2tile(north, west, z)
    x1, y1 = deg2tile(south, east, z)
    return x0, x1, y0, y1


def tiles_for_bbox(south: float, west: float, north: float, east: float, z: int) -> Iterator[tuple[int, int]]:
    x0, x1, y0, y1 = tile_range(south, west, north, east, z)
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            yield x, y


def count_tiles(bbox: tuple[float, float, float, float], zmin: int, zmax: int) -> int:
    total = 0
    for z in range(zmin, zmax + 1):
        x0, x1, y0, y1 = tile_range(*bbox, z)
        total += (x1 - x0 + 1) * (y1 - y0 + 1)
    return total


def valid_tile(z: int, x: int, y: int) -> bool:
    return 0 <= z <= MAX_ZOOM and 0 <= x < (1 << z) and 0 <= y < (1 << z)


def find_tile(tiles_dir, z: int, x: int, y: int) -> str | None:
    base = Path(tiles_dir) / str(z) / str(x)
    for ext in ("jpg", "png"):
        p = base / f"{y}.{ext}"
        if p.is_file() and p.stat().st_size > 0:
            return str(p)
    return None


def _png_chunk(kind: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


@functools.lru_cache(maxsize=1)
def grid_png() -> bytes:
    """256x256 dark tile with a light grid every 32 px and a brighter border: 'no imagery cached here'."""
    bg, line, edge = (38, 44, 52), (70, 80, 92), (110, 122, 136)
    rows = []
    for y in range(TILE_SIZE):
        row = bytearray(b"\x00")                       # filter type 0
        for x in range(TILE_SIZE):
            if x in (0, TILE_SIZE - 1) or y in (0, TILE_SIZE - 1):
                c = edge
            elif x % 32 == 0 or y % 32 == 0:
                c = line
            else:
                c = bg
            row += bytes(c)
        rows.append(bytes(row))
    ihdr = struct.pack(">IIBBBBB", TILE_SIZE, TILE_SIZE, 8, 2, 0, 0, 0)   # 8-bit RGB
    return (b"\x89PNG\r\n\x1a\n" + _png_chunk(b"IHDR", ihdr)
            + _png_chunk(b"IDAT", zlib.compress(b"".join(rows), 9)) + _png_chunk(b"IEND", b""))


def _tile_index(name: str, zoom: int) -> bool:
    """Only accept canonical decimal names that find_tile can address."""
    return (0 < len(name) <= len(str((1 << zoom) - 1)) and name.isascii()
            and name.isdecimal() and str(int(name)) == name and int(name) < 1 << zoom)


def _has_tile(directory: Path, zoom: int) -> bool:
    """Stop at the first addressable XYZ file, ignoring partial downloads."""
    for column in directory.iterdir():
        if not _tile_index(column.name, zoom) or not column.is_dir():
            continue
        for tile in column.iterdir():
            if (tile.suffix in (".jpg", ".png") and _tile_index(tile.stem, zoom)
                    and tile.is_file() and tile.stat().st_size):
                return True
    return False


def tile_info(tiles_dir) -> dict:
    """What the UI needs: source name, attribution and the zoom levels present on disk."""
    d = Path(tiles_dir)
    meta = {}
    src = d / "source.json"
    if src.is_file():
        try:
            data = json.loads(src.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                meta = data
        except (OSError, ValueError):
            meta = {}
    zooms = [z for z in range(MAX_ZOOM + 1)
             if (d / str(z)).is_dir() and _has_tile(d / str(z), z)]
    return {"cached": bool(zooms), "source": meta.get("source"),
            "attribution": meta.get("attribution") or ("" if zooms else "no cached imagery: grid only"),
            "zooms": zooms, "min_zoom": zooms[0] if zooms else None, "max_zoom": zooms[-1] if zooms else None,
            "fetched_at": meta.get("fetched_at")}
