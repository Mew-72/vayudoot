import json
import struct
import zlib

import pytest

from gcs import tiles

FIELD = (-35.363553, 149.164679, -35.362969, 149.165781)      # sitl_test_field bbox S, W, N, E


def test_deg2tile_known_values():
    assert tiles.deg2tile(0.0, 0.0, 0) == (0, 0)
    assert tiles.deg2tile(85.0, -180.0, 0) == (0, 0)
    assert tiles.deg2tile(0.0, 0.0, 1) == (1, 1)
    assert tiles.deg2tile(51.5, -0.12, 10) == (511, 340)            # London, widely published
    # Canberra SITL home at z16: x = floor(329.16523/360*65536) = 59922,
    # y = floor((1 - asinh(tan(-35.363261 deg))/pi)/2*65536) = floor(39657.9) = 39658 (worked by hand)
    assert tiles.deg2tile(-35.363261, 149.165230, 16) == (59922, 39658)


def test_tile2deg_corners_and_round_trip():
    assert tiles.tile2deg(0, 0, 0) == pytest.approx((tiles.MAX_LAT, -180.0))
    assert tiles.tile2deg(1, 1, 1) == pytest.approx((0.0, 0.0), abs=1e-9)
    for lat, lon, z in [(-35.363261, 149.16523, 16), (12.97, 77.59, 18), (60.1, -150.2, 5)]:
        x, y = tiles.deg2tile(lat, lon, z)
        north, west = tiles.tile2deg(x, y, z)
        south, east = tiles.tile2deg(x + 1, y + 1, z)
        assert south <= lat <= north and west <= lon <= east
        assert tiles.deg2tile(north - 1e-9, west + 1e-9, z) == (x, y)


def test_clamping_at_edges():
    assert tiles.deg2tile(89.9, 179.9999, 3) == (7, 0)
    assert tiles.deg2tile(-89.9, -180.0, 3) == (0, 7)


def test_bbox_ranges_at_several_zooms():
    for z in (14, 16, 18):
        x0, x1, y0, y1 = tiles.tile_range(*FIELD, z)
        assert (x0, y0) == tiles.deg2tile(FIELD[2], FIELD[1], z)
        assert (x1, y1) == tiles.deg2tile(FIELD[0], FIELD[3], z)
        got = list(tiles.tiles_for_bbox(*FIELD, z))
        assert len(got) == (x1 - x0 + 1) * (y1 - y0 + 1) and len(set(got)) == len(got)
    # ~100 x 65 m field: one tile up to z17, then 2x2 at z18 and 3x2 at z19 (z19 tile ~ 62 m wide here)
    assert [len(list(tiles.tiles_for_bbox(*FIELD, z))) for z in range(14, 20)] == [1, 1, 1, 1, 4, 6]
    assert list(tiles.tiles_for_bbox(*FIELD, 16)) == [tiles.deg2tile(-35.363261, 149.165230, 16)]
    with pytest.raises(ValueError):
        tiles.tile_range(1.0, 0.0, 0.0, 1.0, 5)


def test_count_tiles_is_sum_over_zooms():
    total = tiles.count_tiles(FIELD, 14, 19)
    assert total == sum(len(list(tiles.tiles_for_bbox(*FIELD, z))) for z in range(14, 20))
    assert tiles.count_tiles(FIELD, 16, 16) == len(list(tiles.tiles_for_bbox(*FIELD, 16)))


def test_valid_tile():
    assert tiles.valid_tile(0, 0, 0) and tiles.valid_tile(22, 2 ** 22 - 1, 0)
    assert not tiles.valid_tile(23, 0, 0) and not tiles.valid_tile(3, 8, 0) and not tiles.valid_tile(3, 0, -1)


def test_find_tile_prefers_jpg(tmp_path):
    d = tmp_path / "16" / "5"
    d.mkdir(parents=True)
    assert tiles.find_tile(tmp_path, 16, 5, 7) is None
    (d / "7.png").write_bytes(b"png")
    assert tiles.find_tile(tmp_path, 16, 5, 7).endswith("7.png")
    (d / "7.jpg").write_bytes(b"jpg")
    assert tiles.find_tile(tmp_path, 16, 5, 7).endswith("7.jpg")


def test_grid_png_is_valid_256_png():
    data = tiles.grid_png()
    assert data is tiles.grid_png()                     # cached
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    w, h, depth, ctype = struct.unpack(">IIBB", data[16:26])
    assert (w, h, depth, ctype) == (256, 256, 8, 2)
    # decode IDAT and check size + a grid line pixel
    pos, idat = 8, b""
    while pos < len(data):
        n = struct.unpack(">I", data[pos:pos + 4])[0]
        kind = data[pos + 4:pos + 8]
        if kind == b"IDAT":
            idat += data[pos + 8:pos + 8 + n]
        assert zlib.crc32(data[pos + 4:pos + 8 + n]) & 0xFFFFFFFF == struct.unpack(">I", data[pos + 8 + n:pos + 12 + n])[0]
        pos += 12 + n
    raw = zlib.decompress(idat)
    assert len(raw) == 256 * (1 + 256 * 3)


def test_tile_info(tmp_path):
    empty = tiles.tile_info(tmp_path / "none")
    assert empty["cached"] is False and empty["zooms"] == [] and empty["max_zoom"] is None
    for z in (14, 15, 16):
        column = tmp_path / str(z) / "1"
        column.mkdir(parents=True)
        (column / "2.jpg").write_bytes(b"jpeg")
    (tmp_path / "notazoom").mkdir()
    (tmp_path / "source.json").write_text(json.dumps({"source": "eox", "attribution": "EOX", "fetched_at": "x"}))
    info = tiles.tile_info(tmp_path)
    assert info == {"cached": True, "source": "eox", "attribution": "EOX", "zooms": [14, 15, 16],
                    "min_zoom": 14, "max_zoom": 16, "fetched_at": "x"}


def test_incomplete_cache_does_not_advertise_imagery(tmp_path):
    (tmp_path / "source.json").write_text("[]")
    (tmp_path / "16").mkdir()
    column = tmp_path / "15" / "3"
    column.mkdir(parents=True)
    for name in ("0.jpg.part", "40000.png", "01.jpg", "bad.png"):
        (column / name).write_bytes(b"partial")
    (column / "1.jpg").touch()
    assert tiles.tile_info(tmp_path)["cached"] is False
    assert tiles.find_tile(tmp_path, 15, 3, 1) is None
    (column / "1.png").write_bytes(tiles.grid_png())
    assert tiles.tile_info(tmp_path)["zooms"] == [15]
    assert tiles.find_tile(tmp_path, 15, 3, 1).endswith("1.png")
