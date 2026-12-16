"""HTTP routes for mission file loading and settings (design section 23, review fix #15)."""
import io
import json
from pathlib import Path

import pytest

from gcs.board_view import EmptyBoard
from gcs.config import load_config
from gcs.orchestrator import Orchestrator
from gcs.session_log import SessionLog
from gcs.settings import BUILTIN_PRESET_DIR, SettingsStore
from gcs.server import AppContext, create_app

ROOT = Path(__file__).resolve().parent.parent
FIX = Path(__file__).resolve().parent / "fixtures" / "missions"
CFG = load_config(ROOT / "gcs_config.json")
H = {"Host": "127.0.0.1:8000", "X-RescueSwarm": "1"}


class NoFleet:
    def snapshots(self):
        return {}


@pytest.fixture
def env(tmp_path):
    store = SettingsStore(CFG, preset_dirs=(BUILTIN_PRESET_DIR, tmp_path / "presets_user"))
    orch = Orchestrator(CFG, NoFleet(), store, EmptyBoard(), session_factory=lambda: SessionLog(tmp_path / "s"))
    orch.start()
    app = create_app(AppContext(cfg=CFG, orchestrator=orch, store=store, board=EmptyBoard()))
    app.testing = True
    yield app.test_client(), orch
    orch.stop()
    if orch.session:
        orch.session.close()


def upload(c, name, data=None, headers=H):
    data = (FIX / name).read_bytes() if data is None else data
    return c.post("/api/mission/load", headers=headers, data={"file": (io.BytesIO(data), name)},
                  content_type="multipart/form-data")


def post_json(c, path, body, headers=H):
    return c.post(path, headers=headers, data=json.dumps(body), content_type="application/json")


def test_load_kml_then_state_shows_plan(env):
    c, orch = env
    r = upload(c, "square.kml")
    assert r.status_code == 200, r.get_json()
    body = r.get_json()
    assert body["mission"]["name"] == "square.kml" and body["plan"]["fence"] and body["plan"]["safe"]
    orch.tick()
    st = c.get("/api/state").get_json()
    assert st["mission"]["state"] == "LOADED" and st["mission"]["file"]["format"] == "kml"
    assert st["mission"]["file"]["area_m2"] == pytest.approx(6504, abs=5)
    assert st["mission"]["session_dir"] and st["mission"]["time_limit_s"] == 1800
    p = st["plan"]
    assert len(p["boundary"]) == 4 and p["fence"] and p["safe"] and p["scout_path"]
    assert p["estimates"]["spacing_m"] > 0 and p["estimates"]["scout_time_s"] > 0
    assert p["validation"] == {"errors": [], "warnings": []}


def test_load_bowtie_400_state_unchanged(env):
    c, orch = env
    r = upload(c, "bowtie.geojson")
    assert r.status_code == 400 and r.get_json()["error"] == "SELF_INTERSECTING"
    orch.tick()
    st = c.get("/api/state").get_json()
    assert st["mission"]["state"] == "IDLE" and st["plan"]["boundary"] == []
    assert st["operator_log"][-1]["action"] == "load_mission" and st["operator_log"][-1]["ok"] is False


def test_load_requires_file_and_size_limit(env):
    c, _ = env
    r = c.post("/api/mission/load", headers=H, data={}, content_type="multipart/form-data")
    assert r.status_code == 400 and r.get_json()["error"] == "NO_FILE"
    r = upload(c, "big.geojson", data=b" " * (5 * 1024 * 1024 + 10))
    # Werkzeug spools this large multipart request to a temporary file.
    with r.request.input_stream:
        assert r.status_code == 400 and r.get_json()["error"] == "FILE_TOO_LARGE"


def test_settings_get(env):
    c, _ = env
    doc = c.get("/api/settings").get_json()
    assert set(doc) == {"schema", "values", "validation", "locked", "presets"}
    keys = [s["key"] for s in doc["schema"]]
    assert "ceiling_m" in keys and "drone.deliveryB.rtl_alt_m" in keys
    spec = next(s for s in doc["schema"] if s["key"] == "ceiling_m")
    assert spec["unit"] == "m" and spec["min"] == 10 and spec["max"] == 120 and spec["group"]
    assert doc["locked"] is False and doc["presets"]["builtin"] == ["default", "high_ceiling", "low_ceiling"]
    assert doc["validation"]["ok"] is True


def test_settings_post_valid_out_of_range_unknown(env):
    c, orch = env
    r = post_json(c, "/api/settings", {"values": {"ceiling_m": 50}})
    assert r.status_code == 200 and r.get_json()["values"]["ceiling_m"] == 50
    r = post_json(c, "/api/settings", {"values": {"ceiling_m": 500}})
    assert r.status_code == 400 and r.get_json()["error"] == "INVALID_SETTINGS"
    r = post_json(c, "/api/settings", {"values": {"ceiling_m": 45}, "extra": 1})
    assert r.status_code == 400 and "unknown keys" in r.get_json()["detail"]
    r = post_json(c, "/api/settings", {"values": {"no_such_setting": 1}})
    assert r.status_code == 400
    r = post_json(c, "/api/settings", {"values": [1]})
    assert r.status_code == 400
    assert orch.store.current()["ceiling_m"] == 50


def test_settings_change_moves_estimates(env):
    c, orch = env
    upload(c, "square.kml")
    orch.tick()
    before = c.get("/api/state").get_json()["plan"]["estimates"]["spacing_m"]
    r = post_json(c, "/api/settings", {"values": {"drone.scout.cruise_alt_m": 25}})
    assert r.status_code == 200
    orch.tick()
    after = c.get("/api/state").get_json()["plan"]["estimates"]["spacing_m"]
    assert after == pytest.approx(before * 25 / 18, abs=0.02)


def test_json_body_limits(env):
    c, _ = env
    big = json.dumps({"values": {"x": "a" * 70_000}})
    r = c.post("/api/settings", headers=H, data=big, content_type="application/json")
    assert r.status_code == 413
    r = c.post("/api/settings", headers=H, data="values=1", content_type="application/x-www-form-urlencoded")
    assert r.status_code == 400 and r.get_json()["error"] == "BAD_CONTENT_TYPE"
    r = c.post("/api/settings", headers=H, data="{bad", content_type="application/json")
    assert r.status_code == 400 and r.get_json()["error"] == "BAD_JSON"


def test_presets_routes(env):
    c, orch = env
    assert post_json(c, "/api/settings/preset/load", {"name": "nope"}).status_code == 404
    assert post_json(c, "/api/settings/preset/save", {"name": "bad name"}).status_code == 400
    assert post_json(c, "/api/settings/preset/save", {"name": "field_A"}).status_code == 201
    r = post_json(c, "/api/settings/preset/load", {"name": "low_ceiling"})
    assert r.status_code == 200 and r.get_json()["values"]["ceiling_m"] == 30
    assert "field_A" in c.get("/api/settings").get_json()["presets"]["user"]
    assert post_json(c, "/api/settings/preset/load", {"name": 3}).status_code == 400


def test_locked_settings_409(env):
    c, orch = env
    orch.store.lock()
    assert post_json(c, "/api/settings", {"values": {"ceiling_m": 50}}).status_code == 409
    assert post_json(c, "/api/settings/preset/load", {"name": "default"}).status_code == 409
    assert c.get("/api/settings").get_json()["locked"] is True


@pytest.mark.parametrize("path", ["/api/settings", "/api/settings/preset/load", "/api/settings/preset/save",
                                  "/api/mission/load"])
def test_post_guard(env, path):
    c, _ = env
    body = json.dumps({"name": "x"})
    assert c.post(path, headers={"Host": "127.0.0.1:8000"}, data=body,
                  content_type="application/json").status_code == 403
    assert c.post(path, headers=H | {"Origin": "http://evil.example"}, data=body,
                  content_type="application/json").status_code == 403


def test_same_origin_localhost_ok(env):
    c, _ = env
    hdr = {"Host": "localhost:8000", "Origin": "http://localhost:8000", "X-RescueSwarm": "1"}
    assert post_json(c, "/api/settings", {"values": {"ceiling_m": 41}}, headers=hdr).status_code == 200
    assert upload(c, "square.kml", headers=hdr).status_code == 200


def test_settings_without_store_503():
    class O:
        def published(self):
            from gcs.published import PublishedState
            return PublishedState()
    app = create_app(AppContext(cfg=CFG, orchestrator=O()))
    assert app.test_client().get("/api/settings").status_code == 503


def test_load_event_belongs_to_new_session(env):
    client, orch = env
    assert upload(client, "bowtie.geojson").status_code == 400
    assert orch.session is None
    assert upload(client, "square.kml").status_code == 200
    session = orch.session
    assert any(e["message"].startswith("IDLE -> LOADED") for e in session.recent_events())
    assert upload(client, "square.csv").status_code == 200
    assert orch.session is session
    assert any(e["message"].startswith("LOADED -> LOADED") for e in session.recent_events())
