"""tools/cache_tiles.py with an injected opener: no network."""
import io
import json
import urllib.error
from pathlib import Path

import pytest

from gcs import tiles
from tools import cache_tiles

ROOT = Path(__file__).resolve().parent.parent
FIELD = (-35.363553, 149.164679, -35.362969, 149.165781)
URL = "https://tiles.example.test/{z}/{y}/{x}.jpg"


class FakeResp(io.BytesIO):
    status = 200

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


class Opener:
    def __init__(self, fail_first=0, missing=()):
        self.calls, self.fail_first, self.missing = [], fail_first, set(missing)

    def __call__(self, req, timeout=None):
        url = req.full_url
        self.calls.append(url)
        assert req.get_header("User-agent") == cache_tiles.USER_AGENT
        if url in self.missing:
            raise urllib.error.HTTPError(url, 404, "nf", {}, None)
        if self.fail_first > 0:
            self.fail_first -= 1
            raise urllib.error.URLError("connection reset")
        return FakeResp(b"\xff\xd8JPEG" + url.encode())


def _cache(out, opener, **kw):
    args = dict(source_name="eox", url=URL, ext="jpg", attribution="EOX test", out=out, rate=0,
                opener=opener, sleep=lambda s: None, log=lambda *a: None)
    args.update(kw)
    return cache_tiles.cache(FIELD, 15, 16, **args)


def test_writes_zxy_files_and_source_json(tmp_path):
    op = Opener()
    stats = _cache(tmp_path, op)
    n = tiles.count_tiles(FIELD, 15, 16)
    assert stats == {"total": n, "fetched": n, "skipped": 0, "missing": 0, "failed": 0}
    for z in (15, 16):
        for x, y in tiles.tiles_for_bbox(*FIELD, z):
            p = tmp_path / str(z) / str(x) / f"{y}.jpg"
            assert p.read_bytes() == b"\xff\xd8JPEG" + URL.format(z=z, x=x, y=y).encode()
    assert not list(tmp_path.rglob("*.part"))
    meta = json.loads((tmp_path / "source.json").read_text())
    assert meta["source"] == "eox" and meta["url"] == URL and meta["attribution"] == "EOX test"
    assert meta["zooms"] == [15, 16] and "licence_note" in meta and "fetched_at" in meta
    assert tiles.tile_info(tmp_path)["max_zoom"] == 16


def test_skips_existing(tmp_path):
    _cache(tmp_path, Opener())
    op = Opener()
    stats = _cache(tmp_path, op)
    assert stats["skipped"] == stats["total"] and stats["fetched"] == 0 and op.calls == []


def test_refuses_more_than_max_tiles(tmp_path):
    op = Opener()
    with pytest.raises(cache_tiles.CacheError, match="max-tiles"):
        _cache(tmp_path, op, max_tiles=1)
    assert op.calls == [] and not (tmp_path / "source.json").exists()


def test_retries_then_succeeds(tmp_path):
    op = Opener(fail_first=2)
    stats = _cache(tmp_path, op)
    assert stats["failed"] == 0 and stats["fetched"] == stats["total"]
    assert len(op.calls) == stats["total"] + 2


def test_gives_up_after_three_attempts(tmp_path):
    op = Opener(fail_first=10 ** 6)
    stats = _cache(tmp_path, op)
    assert stats["failed"] == stats["total"] and len(op.calls) == 3 * stats["total"]


def test_404_is_missing_not_retried(tmp_path):
    x, y = next(tiles.tiles_for_bbox(*FIELD, 15))
    miss = URL.format(z=15, x=x, y=y)
    op = Opener(missing={miss})
    stats = _cache(tmp_path, op)
    assert stats["missing"] == 1 and op.calls.count(miss) == 1
    assert not (tmp_path / "15" / str(x) / f"{y}.jpg").exists()


@pytest.mark.parametrize("url", ["https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                                 "https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}",
                                 "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"])
def test_refuses_sources_that_forbid_caching(tmp_path, url):
    with pytest.raises(cache_tiles.CacheError, match="refusing"):
        _cache(tmp_path, Opener(), url=url)


def test_rate_limit_sleeps_between_requests(tmp_path):
    slept = []
    _cache(tmp_path, Opener(), rate=1000.0, sleep=slept.append)
    assert all(0 < s <= 0.001 for s in slept)


def test_cli_with_mission_file_and_zoom_clamp(tmp_path, capsys):
    op = Opener()
    out = tmp_path / "tiles"
    rc = cache_tiles.run(["--config", str(ROOT / "gcs_config.json"), "--mission", str(ROOT / "sitl_test_field.json"),
                          "--buffer-m", "0", "--zoom", "15-19", "--out", str(out), "--rate", "0"],
                         opener=op, sleep=lambda s: None)
    assert rc == 0
    assert "limiting to z15-16" in capsys.readouterr().out          # EOX max_zoom 16
    assert sorted(int(p.name) for p in out.iterdir() if p.is_dir()) == [15, 16]
    assert all("tiles.maps.eox.at" in u for u in op.calls)


def test_cli_errors(tmp_path):
    rc = cache_tiles.run(["--config", str(ROOT / "gcs_config.json"), "--source", "custom", "--bbox=-35.3636,149.1646,-35.3629,149.1658", "--out", str(tmp_path)], opener=Opener())
    assert rc == 2                                                   # custom source has no URL
    rc = cache_tiles.run(["--config", str(ROOT / "gcs_config.json"), "--source", "nope", "--bbox=-35.3636,149.1646,-35.3629,149.1658"], opener=Opener())
    assert rc == 2


def test_boundary_points_formats(tmp_path):
    poly = tmp_path / "f.poly"
    poly.write_text("# fence\n-35.1 149.1\n-35.2 149.2\n-35.1 149.2\n")
    assert cache_tiles.boundary_points(str(poly)) == [(-35.1, 149.1), (-35.2, 149.2), (-35.1, 149.2)]
    gj = tmp_path / "f.geojson"
    gj.write_text(json.dumps({"type": "Feature", "geometry": {"type": "Polygon", "coordinates": [
        [[149.1, -35.1], [149.2, -35.1], [149.2, -35.2], [149.1, -35.1]]]}}))
    assert cache_tiles.boundary_points(str(gj))[1] == (-35.1, 149.2)
    wp = tmp_path / "f.waypoints"
    rows = ["QGC WPL 110", "0\t1\t0\t16\t0\t0\t0\t0\t-35.0\t149.0\t0\t1",
            "1\t0\t3\t16\t0\t0\t0\t0\t-35.1\t149.1\t15\t1", "2\t0\t3\t16\t0\t0\t0\t0\t-35.2\t149.2\t15\t1"]
    wp.write_text("\n".join(rows) + "\n")
    assert cache_tiles.boundary_points(str(wp)) == [(-35.1, 149.1), (-35.2, 149.2)]
    fix = ROOT / "tests" / "fixtures" / "missions"
    for name in ("square.kml", "square.csv", "square_fence.waypoints"):        # via gcs.mission_file parsers
        pts = cache_tiles.boundary_points(str(fix / name))
        assert len(pts) == 4 and pts[0] == pytest.approx((-35.363553, 149.164679))
    s, w, n, e = cache_tiles.bbox_of([(-35.1, 149.1), (-35.2, 149.2)], 111.32)
    assert s == pytest.approx(-35.201) and n == pytest.approx(-35.099)
    assert w < 149.1 and e > 149.2


def test_invalid_http_success_does_not_poison_cache(tmp_path):
    stats = _cache(tmp_path, lambda *a, **kw: FakeResp(b"<html>sign in</html>"))
    assert stats["failed"] == stats["total"] > 0
    assert not tiles.tile_info(tmp_path)["cached"]
    x, y = next(tiles.tiles_for_bbox(*FIELD, 15))
    empty = tmp_path / "15" / str(x) / f"{y}.jpg"
    empty.parent.mkdir(parents=True, exist_ok=True)
    empty.touch()
    stats = _cache(tmp_path, Opener())
    assert stats["fetched"] == stats["total"]
    assert empty.read_bytes().startswith(b"\xff\xd8")
