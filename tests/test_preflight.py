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
