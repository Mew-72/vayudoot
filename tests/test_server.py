import dataclasses
from pathlib import Path

import pytest
from flask import Blueprint, Flask, jsonify

from gcs import tiles
from gcs.config import load_config
from gcs.published import PublishedState
from gcs.server import AppContext, _origin_ok, create_app, require_post_guard

ROOT = Path(__file__).resolve().parent.parent
CFG = load_config(ROOT / "gcs_config.json")


class StubOrch:
    def __init__(self, pub=None):
        self.pub = pub or PublishedState(t=5.0, wall="w")

    def published(self):
        return self.pub


@pytest.fixture
def tiles_dir(tmp_path):
    d = tmp_path / "tiles"
    (d / "16" / "59922").mkdir(parents=True)
    (d / "16" / "59922" / "39658.jpg").write_bytes(b"\xff\xd8cached-jpeg")
    (d / "source.json").write_text('{"source": "eox_s2cloudless_2020", "attribution": "EOX"}')
    return d


@pytest.fixture
def client(tiles_dir):
    app = create_app(AppContext(cfg=CFG, orchestrator=StubOrch(), tiles_dir=tiles_dir))
    app.testing = True
    return app.test_client()


def test_health(client):
    r = client.get("/api/health")
    assert r.status_code == 200 and r.get_json() == {"ok": True}
    assert r.headers["Cache-Control"] == "no-store"


def test_state_schema_and_no_store(client):
    r = client.get("/api/state")
    assert r.status_code == 200 and r.headers["Cache-Control"] == "no-store"
    doc = r.get_json()
    assert doc["schema"] == 1 and [d["id"] for d in doc["drones"]] == ["scout", "deliveryA", "deliveryB"]


def test_index_served(client):
    with client.get("/") as r:
        assert r.status_code == 200 and b"RescueSwarm GCS" in r.data and r.mimetype == "text/html"


def test_cached_tile_served(client):
    with client.get("/tiles/16/59922/39658") as r:
        assert r.status_code == 200 and r.data == b"\xff\xd8cached-jpeg" and r.mimetype == "image/jpeg"
        assert "max-age=86400" in r.headers["Cache-Control"] and "X-Tile-Fallback" not in r.headers


def test_missing_tile_falls_back_to_grid(client):
    r = client.get("/tiles/16/59922/39659")
    assert r.status_code == 200 and r.mimetype == "image/png" and r.data == tiles.grid_png()
    assert r.headers["X-Tile-Fallback"] == "1"
    r = client.get("/tiles/22/1/1")
    assert r.headers["X-Tile-Fallback"] == "1"


@pytest.mark.parametrize("path", ["/tiles/23/0/0", "/tiles/3/8/0", "/tiles/3/0/8", "/tiles/-1/0/0",
                                  "/tiles/a/b/c"])
def test_tile_out_of_range_404(client, path):
    assert client.get(path).status_code == 404


def test_tiles_info(client):
    r = client.get("/api/tiles/info")
    assert r.status_code == 200 and r.headers["Cache-Control"] == "no-store"
    info = r.get_json()
    assert info["zooms"] == [16] and info["max_zoom"] == 16 and info["attribution"] == "EOX"


def test_tiles_dir_defaults_to_config(tmp_path):
    cfg = dataclasses.replace(CFG, base_dir=str(tmp_path))
    app = create_app(AppContext(cfg=cfg, orchestrator=StubOrch()))
    assert app.test_client().get("/api/tiles/info").get_json()["cached"] is False


def _cfg(host="127.0.0.1", port=8000):
    return dataclasses.replace(CFG, gcs=dataclasses.replace(CFG.gcs, host=host, port=port))


def _ok(cfg, host_header, origin=None):
    app = Flask(__name__)
    headers = {"Host": host_header}
    if origin:
        headers["Origin"] = origin
    with app.test_request_context("/api/x", method="POST", headers=headers):
        from flask import request
        return _origin_ok(request, cfg)


def test_origin_ok_rules():
    lo = _cfg()
    assert _ok(lo, "localhost:8000", "http://localhost:8000") is True
    assert _ok(lo, "127.0.0.1:8000", "http://127.0.0.1:8000") is True
    assert _ok(lo, "127.0.0.1:8000") is True                              # no Origin (same-origin fetch, curl)
    assert _ok(lo, "127.0.0.1:8000", "http://evil.example") is False
    assert _ok(lo, "evil.example:8000") is False                          # DNS rebinding on loopback bind
    assert _ok(lo, "127.0.0.1:9000", "http://127.0.0.1:9000") is False    # wrong port
    assert _ok(lo, "127.0.0.1") is False                                  # no port
    anyb = _cfg(host="0.0.0.0")
    assert _ok(anyb, "laptop.team:8000", "http://laptop.team:8000") is True
    ip = _cfg(host="192.168.50.2")
    assert _ok(ip, "192.168.50.2:8000") is True and _ok(ip, "localhost:8000") is True
    assert _ok(ip, "evil.example:8000") is False


def test_post_guard_decorator():
    app = create_app(AppContext(cfg=CFG, orchestrator=StubOrch()))
    bp = Blueprint("t", __name__)

    @bp.post("/api/test-guarded")
    @require_post_guard
    def guarded():
        return jsonify({"ok": True})

    app.register_blueprint(bp)
    c = app.test_client()
    base = {"Host": "127.0.0.1:8000"}
    assert c.post("/api/test-guarded", headers=base).status_code == 403                       # no header
    assert c.post("/api/test-guarded", headers=base | {"X-RescueSwarm": "1"}).status_code == 200
    assert c.post("/api/test-guarded", headers=base | {"X-RescueSwarm": "1", "Origin": "http://localhost:8000"}
                  ).status_code == 403                                                          # origin != host
    assert c.post("/api/test-guarded", headers={"Host": "localhost:8000", "X-RescueSwarm": "1",
                                                "Origin": "http://localhost:8000"}).status_code == 200
    assert c.post("/api/test-guarded", headers={"Host": "evil.example:8000", "X-RescueSwarm": "1"}).status_code == 403


def test_max_content_length():
    app = create_app(AppContext(cfg=CFG, orchestrator=StubOrch()))
    assert app.config["MAX_CONTENT_LENGTH"] == 6 * 1024 * 1024


def test_main_overrides_and_bind_warning(caplog):
    from gcs import __main__ as m
    cfg = m.apply_overrides(CFG, "0.0.0.0", 8765)
    assert (cfg.gcs.host, cfg.gcs.port) == ("0.0.0.0", 8765) and CFG.gcs.port == 8000
    assert m.apply_overrides(CFG, None, None) is CFG
    a = m.parse_args(["--cli", "--duration", "2", "--config", "x.json"])
    assert a.cli and a.duration == 2.0 and a.config == "x.json"
