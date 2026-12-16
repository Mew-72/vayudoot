"""Read-only diagnostics through the operator inbox, HTTP and simulated telemetry."""
import json
from dataclasses import replace
from pathlib import Path

import pytest

from conftest import BASE_HOME, FAKES_CONFIG, FIXTURES, UdpMav, mavlink2, wait_for
from gcs import api_state
from gcs.config import load_config
from gcs.orchestrator import Orchestrator
from gcs.server import AppContext, create_app
from gcs.session_log import SessionLog
from gcs.vehicle import LinkStatus, VehicleState

CFG = load_config(FAKES_CONFIG)
MISSION = FIXTURES / "missions" / "square.kml"
URL = "/api/preflight/diagnostics"
HEADERS = {"Host": "127.0.0.1:8000", "X-RescueSwarm": "1"}


class SnapshotFleet:
    def __init__(self):
        lat, lon = BASE_HOME
        self.states = {d.id: VehicleState(
            d.id, d.role, d.sysid, LinkStatus.OK, link_age_s=0, sysid_seen=d.sysid,
            lat=lat, lon=lon, home=(lat, lon, 0), pos_age_s=0, gps_age_s=0, status_age_s=0,
            gps_fix=3, sats=18, hdop=1, batt_pct=95, companion_status=4, companion_age_s=0,
            rc_present=False) for d in CFG.drones}

    def snapshots(self):
        return self.states.copy()

    def change(self, did, **changes):
        self.states[did] = replace(self.states[did], **changes)


@pytest.fixture
def orch(tmp_path):
    o = Orchestrator(CFG, SnapshotFleet(), session_factory=lambda: SessionLog(tmp_path))
    yield o
    o.stop()
    if o.session:
        o.session.close()


def run(o, op="diagnostics", **args):
    future = o.submit(op, args)
    o.tick()
    return future.result(timeout=1)


def load(o):
    assert run(o, "load_mission", filename=MISSION.name, data=MISSION.read_bytes()).ok


def test_refresh_logs_and_invalidation(orch):
    load(orch)
    assert not orch.published().checklists
    for _ in range(2):
        assert run(orch).data["diagnostics"] == {"status": "pass", "counts": {"pass": 25}}
    doc = api_state.build(orch.published(), CFG)
    assert doc["mission"]["state"] == "LOADED" and "start" not in doc["mission"]["allowed_actions"]
    assert [len(d["checklist"]) for d in doc["drones"]] == [9, 8, 8]
    assert not run(orch, "load_mission", filename="bad.csv", data=b"").ok
    assert not run(orch, "update_settings", changes={"min_gps_sats": 200}).ok
    assert orch.published().checklists
    load(orch)
    assert not orch.published().checklists
    assert run(orch).ok
    assert run(orch, "update_settings", changes={"min_gps_sats": 20}).ok
    assert not orch.published().checklists
    assert run(orch).data["diagnostics"]["counts"]["fail"] == 3
    assert orch.session.flush()
    records = [json.loads(line) for line in (Path(orch.session.path) / "events.jsonl").read_text().splitlines()]
    results = [r["data"] for r in records if r["source"] == "diagnostics"]
    assert len(results) == 4 and results[0]["op_id"] != results[1]["op_id"]
    assert results[0]["checklists"]["scout"]["items"] == doc["drones"][0]["checklist"]
    assert results[0]["settings_hash"] != results[-1]["settings_hash"]


def test_preset_and_unchanged_settings(orch):
    load(orch)
    assert run(orch).ok
    assert run(orch, "update_settings", changes={}).ok
    assert orch.published().checklists
    assert run(orch, "load_preset", name="low_ceiling").ok
    assert not orch.published().checklists


def test_live_failures_and_companion(orch):
    load(orch)
    orch.fleet.change("deliveryA", batt_pct=17)
    assert run(orch).data["diagnostics"]["counts"]["fail"] == 1
    orch.fleet.change("scout", companion_age_s=10, gps_fix=1)
    orch.tick()
    doc = api_state.build(orch.published(), CFG)
    failed = {i["id"]: i["detail"] for d in doc["drones"] for i in d["checklist"] if i["status"] == "fail"}
    assert set(failed) == {"gps", "battery", "companion"}
    assert "17%" in failed["battery"] and "70%" in failed["battery"]
    orch.fleet = SnapshotFleet()
    orch.fleet.change("scout", companion_age_s=None)
    assert run(orch, "update_settings", changes={"require_companion": False}).ok
    assert run(orch).data["diagnostics"]["status"] == "warn"


@pytest.mark.parametrize("changes,item", [
    (None, "link"), ({"link_status": LinkStatus.LOST}, "link"),
    ({"link_status": LinkStatus.STALE}, "link"), ({"link_age_s": None}, "link"),
    ({"pos_age_s": 12}, "in_fence"), ({"lon": None}, "in_fence"),
    ({"status_age_s": 12}, "battery"), ({"gps_age_s": 12}, "gps"),
    ({"gps_age_s": None}, "gps"), ({"sats": 255}, "gps"), ({"batt_pct": -1}, "battery"),
])
def test_unavailable_data(orch, changes, item):
    load(orch)
    assert run(orch).ok
    if changes is None:
        del orch.fleet.states["deliveryB"]
    else:
        orch.fleet.change("deliveryB", **changes)
    orch.tick()
    doc = api_state.build(orch.published(), CFG)
    assert doc["diagnostics"]["status"] == "fail"
    assert any(i["status"] == "fail" and i["detail"] and i["id"] == item for i in doc["drones"][2]["checklist"])


def test_api(orch):
    c = create_app(AppContext(CFG, orch)).test_client()
    assert c.post(URL, json={}).status_code == 403
    assert c.post(URL, headers=HEADERS, json={"start": True}).status_code == 400
    orch.start()
    assert c.post(URL, headers=HEADERS, json={}).status_code == 409
    assert orch.load_mission(MISSION.name, MISSION.read_bytes()).ok
    for _ in range(2):
        response = c.post(URL, headers=HEADERS, json={})
        assert response.status_code == 200 and response.json["diagnostics"]["status"] == "pass"
    assert c.get("/api/state").json["drones"][0]["checklist"]


@pytest.mark.integration
def test_udp_fleet(fleet, tmp_path):
    o = Orchestrator(fleet.cfg, fleet, session_factory=lambda: SessionLog(tmp_path))
    scout = fleet.cfg.drones[0]
    comp = UdpMav(int(scout.connection.split(":")[-1]), scout.sysid, scout.companion_compid)
    try:
        load(o)
        assert wait_for(lambda: all(s.home and s.gps_age_s is not None and s.status_age_s is not None
                                    for s in fleet.snapshots().values()))
        comp.mav.heartbeat_send(mavlink2.MAV_TYPE_ONBOARD_CONTROLLER, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0, 4)
        assert wait_for(lambda: fleet.snapshots()[scout.id].companion_status == 4)
        assert run(o).data["diagnostics"]["status"] == "pass", o.published().checklists
        for f in fleet.fakes:
            assert not f.servo_log and not f.modes_commanded()
            assert not any(r["type"] in ("PARAM_SET", "MISSION_COUNT", "MISSION_CLEAR_ALL") for r in f.received)
    finally:
        comp.close()
        if o.session:
            o.session.close()


@pytest.fixture
def dashboard(orch, chromium_browser, tmp_path):
    """Run the real Flask app against in-memory readings and an empty local tile cache."""
    import threading
    from werkzeug.serving import make_server

    ctx = AppContext(CFG, orch, store=orch.store, tiles_dir=tmp_path / "tiles")
    server = make_server("127.0.0.1", 0, create_app(ctx), threaded=True)
    ctx.cfg = replace(CFG, gcs=replace(CFG.gcs, port=server.server_port))
    origin = f"http://127.0.0.1:{server.server_port}/"
    errors = []

    def local_only(route):
        if route.request.url.startswith(origin):
            route.continue_()
        else:
            errors.append(f"External request: {route.request.url}")
            route.abort()

    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        orch.start()
        with chromium_browser.new_page() as page:
            page.set_default_timeout(5000)
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.route("**/*", local_only)
            page.goto(origin)
            yield page
        assert not errors
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


@pytest.mark.e2e
def test_dashboard_browser(orch, dashboard):
    from playwright.sync_api import expect

    page = dashboard
    status = page.locator("#diagnostic-summary strong")
    button = page.locator("#btn-diagnostics")
    expect(status).to_have_text("PENDING")
    expect(button).to_be_disabled()
    page.set_input_files("#file-input", MISSION)
    button.click(timeout=5000)
    expect(status).to_have_text("PASS")
    expect(page.locator(".placement-square")).to_have_count(1)
    page.locator("#placement").check()
    expect(page.locator("#placement-status")).to_have_text("CONFIRMED")
    expect(page.locator(".check-group")).to_have_count(3)
    page.locator(".check-group summary").first.click()
    expect(page.locator(".check-group li")).to_have_count(25)
    expect(page.locator("#btn-start")).to_be_disabled()
    orch.fleet.change("scout", gps_fix=2, sats=5, batt_pct=34, companion_age_s=9)
    orch.fleet.change("deliveryB", foreign_hb_count=1)
    expect(status).to_have_text("FAIL")
    expect(page.locator(".check-group summary").last).to_contain_text("WARNING")
    page.route("**" + URL, lambda r: r.fulfill(status=503, json={"error": "Unavailable"}))
    button.click()
    expect(page.locator("#diagnostic-error")).to_contain_text("503")
    page.unroute("**" + URL)
    button.click()
    expect(page.locator("#diagnostic-error")).to_be_empty()
    page.set_input_files("#file-input", [])
    page.set_input_files("#file-input", MISSION)
    expect(status).to_have_text("PENDING")


@pytest.mark.e2e
def test_dashboard_upload_settings_and_recovery(dashboard):
    from playwright.sync_api import expect

    page = dashboard
    diagnostics = page.locator("#diagnostic-summary strong")
    refresh = page.locator("#btn-diagnostics")
    expect(page.locator("#gcs-link")).to_have_text("GCS connected")
    expect(page.locator("#fleet article")).to_have_count(3)

    def upload(path):
        with page.expect_file_chooser() as picker:
            page.get_by_role("button", name="Load mission").click()
        picker.value.set_files(path)

    upload(MISSION.with_name("bowtie.geojson"))
    expect(page.locator("#op-status")).to_contain_text("SELF_INTERSECTING")
    expect(page.locator("#mission-state")).to_have_text("IDLE")
    expect(refresh).to_be_disabled()

    upload(MISSION)
    expect(page.locator("#mission-state")).to_have_text("LOADED")
    expect(page.locator("#mission-file")).to_have_text(MISSION.name)
    expect(page.locator("#plan-summary")).to_contain_text("0.65 ha")
    refresh.click()
    expect(diagnostics).to_have_text("PASS")

    # A rejected edit must leave the previous readings valid.
    minimum = page.locator("#set-min_gps_sats")
    apply = page.get_by_role("button", name="Apply settings")
    minimum.fill("200")
    apply.click()
    expect(minimum).to_have_attribute("aria-invalid", "true")
    expect(diagnostics).to_have_text("PASS")

    # The simulated fleet reports 18 satellites per vehicle.
    minimum.fill("20")
    apply.click()
    expect(page.locator("#op-status")).to_have_text("Settings applied")
    expect(diagnostics).to_have_text("PENDING")
    expect(page.locator("#placement")).to_be_disabled()
    refresh.click()
    expect(diagnostics).to_have_text("FAIL")
    expect(page.locator("#diagnostic-summary")).to_contain_text("3 failed")

    # Suppress a state poll. Old diagnostics must disappear until polling recovers.
    page.route("**/api/state", lambda route: route.fulfill(status=503, json={}))
    expect(page.locator("#gcs-link")).to_contain_text("NOT RESPONDING")
    expect(refresh).to_be_disabled()
    expect(diagnostics).to_have_text("PENDING")
    expect(page.locator("#checklists")).to_be_empty()
    page.unroute("**/api/state")
    expect(page.locator("#gcs-link")).to_have_text("GCS connected")
    expect(diagnostics).to_have_text("FAIL")
    expect(refresh).to_be_enabled()


def test_square_placement(orch):
    load(orch)
    lat, lon = BASE_HOME
    assert run(orch, "update_settings", changes={"pad_lat": lat, "pad_lon": lon}).ok
    frame = orch.plan.areas.frame
    x, y = frame.to_xy(lat, lon)

    def check(dx, dy):
        a, b = frame.to_ll(x + dx, y + dy)
        orch.fleet.change("scout", lat=a, lon=b)
        assert run(orch).ok
        return next(i for i in orch.published().checklists["scout"].items if i.id == "near_pad")

    assert check(1.8288, 1.8288).status == "pass"
    assert check(1.83, 0).status == "warn"
    pad = orch.published().placement
    assert pad["source"] == "fixed"
    assert frame.to_xy(*pad["corners"][0]) == pytest.approx((x - 1.8288, y - 1.8288))
    assert run(orch, "update_settings", changes={"pad_bearing_deg": 45}).ok
    assert check(2, 0).status == "pass"
    assert check(1.5, 1.5).status == "warn"
    assert run(orch, "update_settings", changes={"pad_side_ft": 16}).ok
    assert check(1.5, 1.5).status == "pass"


def test_placement_bound_to_run(orch):
    load(orch)
    assert run(orch).ok
    pad = orch.published().placement
    assert pad["source"] == "estimated" and not pad["confirmed"]
    assert run(orch, "placement", run_id=pad["run_id"], confirmed=True).ok
    assert orch.published().placement["confirmed"]
    assert run(orch).ok
    assert not orch.published().placement["confirmed"]
    assert run(orch, "placement", run_id=pad["run_id"], confirmed=True).code == 409
    assert run(orch, "update_settings", changes={"pad_lat": BASE_HOME[0]}).ok
    assert not orch.published().placement
    assert run(orch).code == 409
