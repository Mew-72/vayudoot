from unittest.mock import Mock, call

import pytest

from gcs.config import load_config
from gcs.mission_file import parse_mission_file
from gcs.planner import CameraSpec, build_plan
from gcs.preflight import prepare_drone
from gcs.settings import build_schema, defaults
from gcs.vehicle import LinkStatus, VehicleState
from conftest import FAKES_CONFIG, FIXTURES


@pytest.mark.parametrize("drone_index,changes,failed", [
    (0, {"armed": True}, {"disarmed"}),
    (1, {"gps_fix": 1, "batt_pct": 1}, {"gps", "battery"}),
])
def test_failed_state_stops_prepare_before_controller_io(drone_index, changes, failed):
    cfg = load_config(FAKES_CONFIG)
    drone = cfg.drones[drone_index]
    settings = defaults(build_schema(cfg))
    mission = FIXTURES / "missions" / "square.kml"
    plan = build_plan(parse_mission_file(mission.name, mission.read_bytes()), settings,
                      CameraSpec.from_config(cfg.camera), None)
    centre = plan.areas.fence.centroid
    lat, lon = plan.areas.frame.to_ll(centre.x, centre.y)
    telemetry = dict(gps_fix=3, sats=20, hdop=1.0, batt_pct=95)
    telemetry.update(changes)
    link = Mock()
    link.snapshot.return_value = VehicleState(drone.id, drone.role, drone.sysid, LinkStatus.OK,
                                              link_age_s=0., sysid_seen=drone.sysid, lat=lat, lon=lon,
                                              home=(lat, lon, 0.), **telemetry)
    progress = Mock()

    checklist, before = prepare_drone(link, drone, settings, plan, on_progress=progress)

    assert link.method_calls == [call.snapshot()]
    assert before == {}
    assert not checklist.passed
    assert {i.id for i in checklist.items if i.status == "fail"} == failed
    skipped = {"params", "fence"}
    skipped.update({"forwarding", "mission", "companion"} if drone.role == "scout" else {"servo"})
    assert {i.id for i in checklist.items if i.status == "skip"} == skipped
    assert progress.call_args == call(drone.id, checklist)


@pytest.fixture
def connected_fakes(fake_fleet):
    from conftest import wait_for
    from gcs.fleet import Fleet

    opened = []

    def start(**kwargs):
        fakes, cfg = fake_fleet(**kwargs)
        fleet = Fleet(cfg)
        opened.append(fleet)
        fleet.start()
        assert wait_for(lambda: all(s.link_status == LinkStatus.OK and s.home and s.batt_pct >= 0
                                    and s.gps_fix >= 3 and s.lat is not None for s in fleet.snapshots().values()))
        settings = defaults(build_schema(cfg))
        settings["require_companion"] = False
        homes = {k: s.home for k, s in fleet.snapshots().items()}
        mission = FIXTURES / "missions" / "square.kml"
        plan = build_plan(parse_mission_file(mission.name, mission.read_bytes()), settings,
                          CameraSpec.from_config(cfg.camera), homes)
        return fakes, fleet, cfg, settings, plan

    yield start
    for fleet in opened:
        fleet.close()


@pytest.mark.integration
@pytest.mark.parametrize("fw,alt_name,scale,stream", [("4.6", "RTL_ALT", 100, "SR2_POSITION"),
                                                    ("4.7", "RTL_ALT_M", 1, "MAV3_POSITION")])
def test_prepare_fleet_round_trip(connected_fakes, monkeypatch, fw, alt_name, scale, stream):
    from gcs.planner import scout_mission_items
    from gcs.preflight import prepare_fleet

    monkeypatch.setattr("gcs.preflight.COMPANION_WAIT_S", 0)
    fakes, fleet, cfg, settings, plan = connected_fakes(fw=fw)
    progress = {}
    checklists, before = prepare_fleet(fleet, cfg, settings, plan, progress.__setitem__)
    assert progress == checklists
    for drone, fake, alt in zip(cfg.drones, fakes, (20, 25, 30), strict=True):
        assert checklists[drone.id].passed, checklists[drone.id]
        assert before[drone.id][alt_name] == 15 * scale
        assert before[drone.id]["FENCE_ALT_MAX"] == 100
        assert fake.params[alt_name] == alt * scale
        assert fake.params["FENCE_ALT_MAX"] == 40
        assert len(fake.state["mission"][1]) == len(plan.areas.fence_ll)
        if drone.role == "scout":
            assert fake.params[stream] == 10
            assert len(fake.state["mission"][0]) == len(scout_mission_items(plan))
        else:
            assert fake.params[stream] == 0
            assert not fake.state["mission"][0]
            assert [entry[1:] for entry in fake.servo_log] == [(9, 1100)]
        if fw == "4.7":
            assert not any(name.startswith("SR") for name in before[drone.id])


@pytest.mark.integration
@pytest.mark.parametrize("kwargs,failed", [
    ({"params": {"SERIAL2_OPTIONS": 1024}}, "forwarding"),
    ({"rc_failsafe": True}, "rc_failsafe"),
    ({"fw": "4.7", "params": {"MAV_SYSID": 2}}, "params"),
    ({"fw": "4.7"}, "battery"),
])
def test_prepare_failure_before_writes(connected_fakes, kwargs, failed):
    fakes, fleet, cfg, settings, plan = connected_fakes(n=1, **kwargs)
    if failed == "battery":
        settings["batt_min_start_pct"] = 100
    checklist, _ = prepare_drone(fleet.links["scout"], cfg.drones[0], settings, plan)
    assert not checklist.passed
    assert [i.id for i in checklist.items if i.status == "fail"] == [failed]
    assert {"fence", "mission", "companion"} <= {i.id for i in checklist.items if i.status == "skip"}
    assert not any(m["type"] == "PARAM_SET" for m in fakes[0].received)


@pytest.mark.integration
def test_parameter_loss_retries_same_alias_and_fails_closed(connected_fakes, monkeypatch):
    from functools import partial
    from gcs.preflight import resolve_param_names

    fakes, fleet, *_ = connected_fakes(n=1, fw="4.7")
    link = fleet.links["scout"]
    assert link.probe_param_errors()
    monkeypatch.setattr(link, "get_param", partial(link.get_param, timeout=0.15, retries=1))
    fakes[0].drop_param_replies = 2
    resolved = resolve_param_names(link, ["rtl_alt"])["rtl_alt"]
    assert resolved.name == "RTL_ALT_M" and resolved.value == 15
    fakes[0].drop_param_replies = 4
    resolved = resolve_param_names(link, ["rtl_alt"])["rtl_alt"]
    assert resolved.status == "timeout" and resolved.tried == ("RTL_ALT_M",)
