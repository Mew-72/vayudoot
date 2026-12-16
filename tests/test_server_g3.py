"""Mission controls, state projections and the offline operator dashboard."""
import io
import threading
from dataclasses import replace
from types import SimpleNamespace

import pytest
from werkzeug.serving import make_server

from conftest import BASE_HOME, FAKES_CONFIG, FIXTURES
from gcs.config import load_config
from gcs.deconfliction import Conflict, DeconflictionResult, PadState
from gcs.mission_file import parse_mission_file
from gcs.orchestrator import OpResult, Orchestrator
from gcs.planner import CameraSpec, build_plan
from gcs.published import MissionCtx, MissionState as S, PublishedState
from gcs.scout import ScoutPhase, ScoutState
from gcs.server import AppContext, create_app
from gcs.settings import SettingsStore
from gcs.vehicle import LinkStatus, VehicleState

CFG = load_config(FAKES_CONFIG)
HEADERS = {"Host": "localhost:8000", "Origin": "http://localhost:8000", "X-RescueSwarm": "1"}
KML = FIXTURES / "missions" / "square.kml"


class Inbox(Orchestrator):
    """Drain each request synchronously so only the command can advance the test state."""

    def call(self, op, args=None):
        future = self.submit(op, args)
        self._drain_inbox()
        return future.result(timeout=1)


@pytest.fixture
def env():
    orch = Inbox(CFG, SimpleNamespace(snapshots=lambda: {}))
    app = create_app(AppContext(CFG, orch, store=orch.store))
    app.testing = True
    yield app.test_client(), orch
    orch.stop()


@pytest.mark.parametrize("action", ["prepare", "start", "recall", "abort"])
def test_guard_and_validation(env, action):
    c, orch = env
    path = "/api/mission/" + action
    assert c.post(path).status_code == 403
    assert c.post(path, headers=HEADERS | {"Origin": "http://evil.example"}).status_code == 403
    assert c.post(path, headers=HEADERS, json={"extra": True}).status_code == 400
    assert c.post(path, headers=HEADERS, json={"x": "a" * 65536}).status_code == 413
    assert not orch._op_log


def test_start_requires_explicit_confirmation(env):
    c, orch = env
    for body in ({}, {"confirm": 1}, {"confirm": False}, {"confirm": "true"}, {"confirm": None}):
        assert c.post("/api/mission/start", headers=HEADERS, json=body).status_code == 400
    assert not orch._op_log


def test_prepare_idle(env):
    c, orch = env
    assert c.post("/api/mission/prepare", headers=HEADERS).status_code == 409
    assert orch._op_log[-1]["action"] == "prepare"


def test_running_rejections_are_logged(env):
    c, orch = env
    orch._ctx = MissionCtx(S.RUNNING, start_t=orch._clock())
    orch.store.lock()
    cases = [
        ("settings", "update_settings", {"json": {"values": {"ceiling_m": 40}}}),
        ("settings/preset/load", "load_preset", {"json": {"name": "default"}}),
        ("settings/preset/save", "save_preset", {"json": {"name": "field"}}),
        ("preflight/diagnostics", "diagnostics", {"json": {}}),
        ("preflight/placement", "placement", {"json": {"run_id": "old", "confirmed": True}}),
        ("mission/load", "load_mission", {"data": {"file": (io.BytesIO(KML.read_bytes()), KML.name)}}),
        ("mission/prepare", "prepare", {"json": {}}),
        ("mission/start", "start", {"json": {"confirm": True}}),
    ]
    for path, action, kwargs in cases:
        r = c.post("/api/" + path, headers=HEADERS, **kwargs)
        assert r.status_code == 409, (path, r.json)
        assert orch._op_log[-1]["action"] == action and not orch._op_log[-1]["ok"]
    assert len(orch._op_log) == len(cases) and orch._ctx.state == S.RUNNING


@pytest.mark.parametrize("action, target", [("abort", S.EMERGENCY), ("recall", S.RECALLING)])
def test_running_control_same_origin(env, action, target):
    c, orch = env
    orch._ctx = MissionCtx(S.RUNNING, start_t=orch._clock())
    r = c.post("/api/mission/" + action, headers=HEADERS, json={})
    assert r.status_code == 202, r.json
    assert orch._ctx.state == target
    assert orch._op_log[-1]["action"] == action and orch._op_log[-1]["ok"]


def running():
    deconf = DeconflictionResult(
        pad=PadState("scout", "land", (("deliveryA", "land", 80.5),)),
        conflicts=(Conflict("scout", "deliveryA", 3.1415, 1, False, "deliveryA"),),
        holds={"deliveryA": "separation with scout"}, warnings=("stale position",))
    return PublishedState(
        t=100, mission=MissionCtx(S.RUNNING, start_t=30), allowed_actions=("recall", "abort"),
        settings_locked=True, settings={"time_limit_s": 1800, "recall_reserve_s": 180},
        scout=ScoutState(ScoutPhase.SURVEY), health={"scout": "ok", "deliveryB": "override"},
        deconf=deconf, progress={"unaccounted": ["deliveryB"]},
        events=({"source": "deconfliction", "level": "WARNING", "t_wall": "12:00", "message": "Conflict",
                 "data": {"kind": "conflict"}},),
        operator_log=({"action": "start", "ok": True, "message": "Countdown", "t_wall": "11:59"},))


def test_state_g3():
    state = running()
    c = create_app(AppContext(CFG, SimpleNamespace(published=lambda: state))).test_client()
    doc = c.get("/api/state").json
    assert doc["drones"][0]["phase"] == "SURVEY"
    assert doc["drones"][1]["hold"] == "separation with scout"
    assert doc["drones"][2]["health"] == "override"
    assert doc["mission"]["elapsed_s"] == 70 and doc["mission"]["recall_at_s"] == 1620
    assert doc["pad"] == {"holder": "scout", "holder_kind": "land",
                          "queue": [{"drone": "deliveryA", "kind": "land", "wait_s": 19.5}]}
    assert doc["conflicts"]["active"] == [{"a": "scout", "b": "deliveryA", "horiz_m": 3.14, "vert_m": 1,
                                           "yielder": "deliveryA"}]
    assert doc["conflicts"]["recent"] == list(state.events)
    assert "stale position" in doc["warnings"] and doc["progress"]["unaccounted"] == ["deliveryB"]
    state = replace(state, mission=MissionCtx(S.COMPLETE, since=90, start_t=30))
    assert c.get("/api/state").json["mission"]["elapsed_s"] == 60


@pytest.mark.e2e
def test_mission_dashboard(chromium_browser, tmp_path):
    """Drive the actual Flask routes and Leaflet with staged publications, without controlling vehicles."""
    from playwright.sync_api import expect

    calls = []

    def record(action, args=None):
        calls.append((action, args))
        return OpResult(True, 202, "accepted")

    store = SettingsStore(CFG)
    mission = parse_mission_file(KML.name, KML.read_bytes())
    plan = build_plan(mission, store.current(), CameraSpec.from_config(CFG.camera), {"scout": BASE_HOME})
    snaps = {d.id: VehicleState(d.id, d.role, d.sysid, LinkStatus.OK, lat=BASE_HOME[0],
                               lon=BASE_HOME[1] + i * 0.0001) for i, d in enumerate(CFG.drones)}
    flight = replace(running(), mission_file=mission, plan=plan, snaps=snaps)
    state = replace(flight, mission=MissionCtx(S.READY), settings_locked=False,
                    allowed_actions=("settings", "prepare", "start"), deconf=None)
    ctx = AppContext(CFG, SimpleNamespace(published=lambda: state, call=record), store=store, tiles_dir=tmp_path)
    server = make_server("127.0.0.1", 0, create_app(ctx), threaded=True)
    ctx.cfg = replace(CFG, gcs=replace(CFG.gcs, port=server.server_port))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with chromium_browser.new_page() as page:
            page.set_default_timeout(5000)
            page.goto(f"http://127.0.0.1:{server.server_port}/")
            start = page.locator("#btn-start")
            recall = page.locator("#btn-recall")
            abort = page.locator("#btn-abort")
            expect(page.locator("#mission-area")).to_contain_text("0.65 ha")
            expect(page.locator(".pad-zone")).to_have_count(1)
            expect(recall).to_be_disabled()
            expect(page.locator("#set-min_gps_sats")).to_be_enabled()
            with page.expect_response("**/api/mission/prepare"):
                page.locator("#btn-prepare").click()
            start.click()
            expect(start).to_have_text("Confirm start")
            expect(start).to_have_text("Start")  # Three-second confirmation expired without a POST.
            assert calls == [("prepare", None)]
            start.click()
            with page.expect_response("**/api/mission/start"):
                start.click()
            assert calls[-1] == ("start", {"confirm": True})

            state = replace(flight, mission=MissionCtx(S.COUNTDOWN, countdown_end=104))
            expect(page.locator("#mission-countdown")).to_have_text("4 s")
            expect(page.locator("#set-min_gps_sats")).to_be_disabled()
            expect(start).to_be_disabled()
            abort.click()
            expect(abort).to_have_text("Confirm abort")
            state = flight
            expect(page.locator("#mission-state")).to_have_text("RUNNING")
            expect(abort).to_have_text("Abort")
            expect(page.locator("#mission-elapsed")).to_have_text("01:10")
            expect(page.locator("#mission-limit")).to_have_text("30:00")
            expect(page.locator("#pad-queue")).to_contain_text("deliveryA")
            expect(page.locator(".conflict-line")).to_have_count(1)
            expect(page.locator("#fleet")).to_contain_text("HOLD")
            expect(page.locator("#fleet")).to_contain_text("OVERRIDE")
            expect(page.locator("#operator-log")).to_contain_text("Countdown")
            expect(page.locator("#events")).to_contain_text("Conflict")

            recall.click()
            expect(recall).to_have_text("Confirm recall all")
            with page.expect_response("**/api/mission/recall"):
                recall.click()
            state = replace(flight, mission=MissionCtx(S.RECALLING), allowed_actions=("abort",), deconf=None)
            expect(recall).to_be_disabled()
            expect(page.locator(".conflict-line")).to_have_count(0)
            abort.click()
            assert calls[-1] == ("recall", None)
            with page.expect_response("**/api/mission/abort"):
                abort.click()
            assert calls[-1] == ("abort", None)
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
