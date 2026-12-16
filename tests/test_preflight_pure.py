"""Firmware-independent checks and parameter resolution, without sockets."""
from dataclasses import replace
from unittest.mock import Mock, call

import pytest

from conftest import BASE_HOME, FAKES_CONFIG, FIXTURES
from fake_autopilot import seed_params
from gcs.config import load_config
from gcs.mission_file import parse_mission_file
from gcs.planner import CameraSpec, build_plan
from gcs.preflight import (candidate_order, check_state, compute_params, forwarding_check, logical_names,
                           mavlink_channel_of, prepare_drone, resolve_param_names)
from gcs.settings import build_schema, defaults
from gcs.vehicle import LinkStatus, ParamRead, VehicleState


@pytest.fixture
def setup():
    cfg = load_config(FAKES_CONFIG)
    settings = defaults(build_schema(cfg))
    path = FIXTURES / "missions" / "square.kml"
    plan = build_plan(parse_mission_file(path.name, path.read_bytes()), settings,
                      CameraSpec.from_config(cfg.camera), {"scout": BASE_HOME})
    scout = cfg.drones[0]
    snap = VehicleState(scout.id, scout.role, scout.sysid, LinkStatus.OK, link_age_s=0.5, sysid_seen=scout.sysid,
                        lat=BASE_HOME[0], lon=BASE_HOME[1], home=(*BASE_HOME, 0), batt_pct=92, gps_fix=3, sats=17,
                        hdop=1, rc_present=True, rc_healthy=True, companion_age_s=3.0, companion_status=4)
    return cfg.drones, settings, plan, snap


def firmware(fw, drone):
    store = seed_params(fw, drone.sysid)
    link = Mock(param_error_capable=fw == "4.7")
    link.probe_param_errors.return_value = link.param_error_capable
    link.get_param.side_effect = lambda name: (ParamRead("ok", store[name]) if name in store
                                               else ParamRead("absent" if fw == "4.7" else "timeout", None))
    return link, store


@pytest.mark.parametrize("fw,scale,alt,speed,stream", [
    ("4.6", 100, "RTL_ALT", "WPNAV_SPEED", "SR2_"),
    ("4.7", 1, "RTL_ALT_M", "WP_SPD", "MAV3_"),
])
def test_role_params(setup, fw, scale, alt, speed, stream):
    (scout, delivery, _), settings, _, _ = setup
    assert candidate_order("rtl_alt", fw == "4.7")[0] == (alt, scale)
    settings.update(fs_gcs_action="LAND", scout_speed_mps=4, delivery_speed_mps=6, ceiling_m=44)
    for drone in (scout, delivery):
        link, store = firmware(fw, drone)
        if drone.servo:
            drone = replace(drone, servo=replace(drone.servo, hold_pwm=820, release_pwm=2190, kit_channels=(9, 13)))
        resolved = resolve_param_names(link, logical_names(drone), {"c": 2, "c1": 3})
        writes, issues = compute_params(drone, settings, resolved)
        assert writes.keys() <= store.keys()
        assert writes["FENCE_ALT_MAX"] == 44 and writes["RTL_CONE_SLOPE"] == 0 and writes["FS_GCS_ENABLE"] == 5
        assert writes[alt] == (20 if drone == scout else 25) * scale
        final = "RTL_ALT_FINAL" if fw == "4.6" else "RTL_ALT_FINAL_M"
        assert writes[final] == writes[alt]
        landing, _ = compute_params(drone, dict(settings, rtl_auto_land=True), resolved)
        assert landing[final] == 0
        if drone == scout:
            assert writes[speed] == 4 * scale
            rates = [writes[stream + field] for field in ("POSITION", "EXTRA1", "EXT_STAT", "EXTRA3")]
            assert rates == [10, 10, 2, 2]
            assert "BATT_LOW_VOLT" not in writes
            assert [(i.id, i.status) for i in issues] == [("param:batt_volt", "warn")]
        else:
            assert not issues
            assert writes[speed] == 6 * scale
            assert writes["BATT_LOW_VOLT"] == 14 and writes["BATT_CRT_VOLT"] == 13.2
            assert not any(k.startswith(stream) for k in writes)
            for ch in (9, 13):
                servo = [writes[f"SERVO{ch}_{field}"] for field in ("FUNCTION", "MIN", "MAX", "TRIM")]
                assert servo == [0, 800, 2200, 820]


def test_unresolved_parameters_are_never_written(setup):
    (_, drone, _), settings, _, _ = setup
    link, store = firmware("4.7", drone)
    del store["RTL_ALT_M"], store["FS_GCS_TIMEOUT"], store["MAV_SYSID"]
    writes, issues = compute_params(drone, settings, resolve_param_names(link, logical_names(drone)))
    assert writes.keys() <= store.keys()
    assert {i.id: i.status for i in issues} == {"param:rtl_alt": "fail", "param:fs_gcs_timeout": "warn",
                                               "param:this_sysid": "fail"}
    assert any(i.detail == "param RTL_ALT_M/RTL_ALT not found" for i in issues)


@pytest.mark.parametrize("changes,item,status,detail", [
    ({"link_status": LinkStatus.SYSID_MISMATCH}, "link", "fail", "SYSID MISMATCH"),
    ({"foreign_hb_count": 2}, "link", "warn", "another autopilot"),
    ({"sats": 2}, "gps", "fail", "sats"),
    ({"gps_fix": 2}, "gps", "fail", "fix"),
    ({"hdop": 20}, "gps", "fail", "hdop"),
    ({"batt_pct": -1}, "battery", "fail", "not configured"),
    ({"armed": True}, "disarmed", "fail", "armed"),
    ({"home": None}, "home", "fail", "HOME_POSITION"),
    ({"lon": 150}, "in_fence", "fail", "outside"),
    ({"lon": 150}, "near_pad", "warn", "pad centre"),
    ({"rc_healthy": False}, "rc_failsafe", "fail", "RC failsafe active"),
    ({"rc_present": False}, "rc_failsafe", "pass", "no RC receiver"),
    ({"companion_age_s": 3.1}, "companion", "fail", "no companion heartbeat forwarded"),
    ({"companion_status": 3}, "companion", "fail", "no FC data"),
])
def test_state_checks(setup, changes, item, status, detail):
    (scout, *_), settings, plan, snap = setup
    assert all(i.status == "pass" for i in check_state(snap, scout, settings, plan))
    changed = replace(snap, **changes)
    checks = {i.id: i for i in check_state(changed, scout, settings, plan)}
    assert checks[item].status == status and detail in checks[item].detail
    if status == "fail" and item in ("rc_failsafe", "companion"):
        settings.update(rtl_auto_land=True, require_companion=False)
        assert next(i for i in check_state(changed, scout, settings, plan) if i.id == item).status == "warn"


@pytest.mark.parametrize("fw,options,mask", [("4.6", "SERIAL2_OPTIONS", 1024),
                                             ("4.7", "MAV3_OPTIONS", 2), ("4.7", "MAV3_OPTIONS", 16)])
def test_forwarding(fw, options, mask):
    assert mavlink_channel_of({0: 2, 1: 2, 2: 2}, 2) == 2
    assert mavlink_channel_of({0: 0, 1: 2, 2: 1}, 2) == 1
    assert mavlink_channel_of({0: 2, 1: 2, 2: 0}, 2) is None
    new = fw == "4.7"
    values = {"SERIAL1_PROTOCOL": 1, "SERIAL2_PROTOCOL": 2, "MAV2_OPTIONS" if new else "SERIAL1_OPTIONS": 0,
              options: 0}
    assert forwarding_check(values, new).status == "pass"
    for key, value in [(options, mask), ("SERIAL2_PROTOCOL", 0)]:
        item = forwarding_check({**values, key: value}, new)
        assert item.status == "fail" and key in item.detail
    del values[options]
    assert forwarding_check(values, new).status == "fail"


@pytest.mark.parametrize("name,step", [
    ("SERIAL0_PROTOCOL", "forwarding"), ("MAV3_OPTIONS", "forwarding"),
    ("MAV_SYSID", "params"), ("RTL_ALT_M", "params"),
])
def test_permanent_read_loss_never_falls_through_or_writes(setup, name, step):
    (scout, *_), settings, plan, snap = setup
    link, _ = firmware("4.7", scout)
    link.snapshot.return_value = snap
    read = link.get_param.side_effect
    link.get_param.side_effect = lambda key: ParamRead("timeout", None) if key == name else read(key)
    checklist, _ = prepare_drone(link, scout, settings, plan)
    assert not checklist.passed
    failed, = [i for i in checklist.items if i.status == "fail"]
    assert failed.id == step and f"param read timed out: {name}" in failed.detail
    assert link.get_param.call_args_list.count(call(name)) == 2
    assert call("RTL_ALT") not in link.get_param.call_args_list
    assert call("SERIAL2_OPTIONS") not in link.get_param.call_args_list
    link.set_param.assert_not_called()
    link.upload_items.assert_not_called()
