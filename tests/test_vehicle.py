"""VehicleLink against fake autopilots over UDP (brief task 1 tests + review fix #8)."""
import dataclasses
import time

import os
os.environ.setdefault("MAVLINK20", "1")
import pytest  # noqa: E402
from pymavlink import mavutil  # noqa: E402

from conftest import UdpMav, fakes_config, free_udp_port, wait_for  # noqa: E402
from fake_autopilot import FakeAutopilot  # noqa: E402
from gcs.vehicle import LinkStatus, VehicleLink  # noqa: E402

pytestmark = pytest.mark.integration
mav = mavutil.mavlink


@pytest.fixture
def links():
    made = []

    def make(drone_cfg, **kw):
        link = VehicleLink(drone_cfg, **kw)
        link.start()
        made.append(link)
        return link

    yield make
    for link in made:
        link.close()


@pytest.fixture
def stoppers():
    fakes = []
    yield fakes
    for f in fakes:
        f.stop()


def _scout_on_port(port):
    return fakes_config([port, free_udp_port(), free_udp_port()]).drones[0]


def test_three_fakes_connect_with_correct_sysid_and_role(fleet):
    snaps = fleet.snapshots()
    assert [(i, s.role, s.sysid, s.sysid_seen) for i, s in snaps.items()] == \
        [("scout", "scout", 1, 1), ("deliveryA", "delivery", 2, 2), ("deliveryB", "delivery", 3, 3)]
    assert all(s.link_status == LinkStatus.OK for s in snaps.values())
    assert all(s.link_age_s is not None and s.link_age_s < 2.0 for s in snaps.values())
    assert wait_for(lambda: all(s.lat is not None for s in fleet.snapshots().values()), 3.0)


def test_sysid_mismatch_rejected_and_never_commanded(links, stoppers):
    port = free_udp_port()
    stoppers.append(FakeAutopilot(2, port).start())          # sysid 2 on the port configured for sysid 1
    link = links(_scout_on_port(port))
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.SYSID_MISMATCH, 5.0)
    s = link.snapshot()
    assert s.sysid_seen == 2 and s.sysid == 1
    assert link.set_mode("RTL", timeout=1.0) is False
    assert link.command_long(mav.MAV_CMD_DO_SET_MODE, [1, 6]).accepted is False
    assert link.goto(-35.0, 149.0, 10) is False
    time.sleep(0.5)
    assert stoppers[0].commands == []
    assert not any(r["type"] in ("COMMAND_LONG", "SET_POSITION_TARGET_GLOBAL_INT") for r in stoppers[0].received)
    assert link.wait_connected(0.1) is False


def test_link_age_grows_stale_then_lost_and_recovers(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port), stale_s=1.2, lost_s=2.5)
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.OK, 5.0)
    fake.pause()
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.STALE, 4.0)
    assert link.snapshot().link_age_s > 1.2
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.LOST, 4.0)
    assert link.snapshot().link_age_s > 2.5
    a1 = link.snapshot().link_age_s
    time.sleep(0.3)
    assert link.snapshot().link_age_s > a1                    # age keeps growing while the fake is silent
    fake.resume()
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.OK, 4.0)


def test_link_age_grows_after_fake_stops(fleet):
    fake = fleet.fakes[1]
    fleet.set_lost_threshold(10.0)
    fake.stop()
    time.sleep(0.2)
    a1 = fleet.snapshots()["deliveryA"].link_age_s
    time.sleep(1.0)
    s = fleet.snapshots()["deliveryA"]
    assert s.link_age_s >= a1 + 0.9
    assert wait_for(lambda: fleet.snapshots()["deliveryA"].link_status == LinkStatus.STALE, 4.0)
    assert fleet.snapshots()["scout"].link_status == LinkStatus.OK     # others unaffected


def test_home_position_and_firmware_version(links, stoppers):
    port = free_udp_port()
    stoppers.append(FakeAutopilot(1, port, home=(-35.0, 149.0), fw="4.7").start())
    link = links(_scout_on_port(port))
    assert wait_for(lambda: link.snapshot().home is not None and link.snapshot().fw_version is not None, 6.0)
    s = link.snapshot()
    assert s.home[0] == pytest.approx(-35.0, abs=1e-6) and s.home[1] == pytest.approx(149.0, abs=1e-6)
    assert s.fw_version == "4.7.1"
    assert s.rc_present is True and s.rc_healthy is True
    assert s.landed_state == "on_ground" and s.gps_fix == 3 and s.sats == 14


def test_stream_setup_requests_messages(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port))
    assert wait_for(lambda: len([c for c in fake.commands if c[1] == mav.MAV_CMD_REQUEST_MESSAGE]) >= 2, 6.0)
    intervals = {int(c[2][0]) for c in fake.commands if c[1] == mav.MAV_CMD_SET_MESSAGE_INTERVAL}
    assert {mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, mav.MAVLINK_MSG_ID_HOME_POSITION} <= intervals
    assert mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW not in intervals            # delivery drones only
    assert link.snapshot().link_status == LinkStatus.OK


def test_foreign_heartbeat_after_lock_is_counted_not_fatal(links, stoppers):
    port = free_udp_port()
    good = FakeAutopilot(1, port).start()
    stoppers.append(good)
    link = links(_scout_on_port(port))
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.OK, 5.0)
    intruder = FakeAutopilot(2, port).start()                 # second radio on the same NETID
    stoppers.append(intruder)
    assert wait_for(lambda: link.snapshot().foreign_hb_count >= 2, 5.0)
    s = link.snapshot()
    assert s.link_status == LinkStatus.OK and s.sysid_seen == 1
    assert link.set_mode("RTL", timeout=4.0) is True
    assert good.state["mode"] == 6
    assert intruder.state["mode"] != 6
    assert not any(c[1] == mav.MAV_CMD_DO_SET_MODE for c in intruder.commands)


def test_command_long_accepted(links, stoppers):
    port = free_udp_port()
    stoppers.append(FakeAutopilot(1, port).start())
    link = links(_scout_on_port(port))
    assert link.wait_connected(5.0)
    r = link.command_long(mav.MAV_CMD_SET_MESSAGE_INTERVAL, [mav.MAVLINK_MSG_ID_VFR_HUD, 500000])
    assert r.accepted is True and r.result == mav.MAV_RESULT_ACCEPTED


def test_goto_reaches_fake(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port))
    assert link.wait_connected(5.0)
    assert link.goto(-35.3631234, 149.1654321, 12.5) is True

    def got():
        return [r for r in fake.received if r["type"] == "SET_POSITION_TARGET_GLOBAL_INT"]
    assert wait_for(lambda: got(), 3.0)
    r = got()[-1]
    assert r["lat_int"] == round(-35.3631234 * 1e7) and r["lon_int"] == round(149.1654321 * 1e7)
    assert r["alt"] == pytest.approx(12.5) and r["coordinate_frame"] == mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    assert r["target_system"] == 1


def test_mode_arm_takeoff_round_trip(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port, time_scale=5.0).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port))
    assert link.wait_connected(5.0)
    assert link.set_mode("GUIDED") is True and link.snapshot().mode == "GUIDED"
    assert link.arm() is True and link.snapshot().armed is True
    assert link.takeoff(5.0).accepted
    assert wait_for(lambda: link.snapshot().alt_rel_m > 1.0, 5.0)
    assert link.set_servo(9, 1900).accepted and fake.servo_log[-1][1:] == (9, 1900)


def test_mission_upload_and_count(links, stoppers):
    import mission_io
    port = free_udp_port()
    fake = FakeAutopilot(1, port).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port))
    assert link.wait_connected(5.0)
    fence = [(-35.3635, 149.1646), (-35.3635, 149.1657), (-35.3629, 149.1657), (-35.3629, 149.1646)]
    items = mission_io.fence_items(fence)
    assert link.clear_items(mission_io.MT_FENCE)
    assert link.upload_items(items, mission_io.MT_FENCE)
    assert link.count_items(mission_io.MT_FENCE) == len(items)
    assert len(fake.state["mission"][1]) == 4


def test_param_set_and_get_timeout(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port, fw="4.6", drop_param_replies=1).start()
    stoppers.append(fake)
    link = links(_scout_on_port(port))
    assert link.wait_connected(5.0)
    assert link.set_param("FENCE_ALT_MAX", 40.0) is True
    r = link.get_param("RTL_ALT", timeout=0.3, retries=0)
    assert r.status == "timeout" and r.value is None
    assert fake.drop_param_replies == 0
    recovered = link.get_param("RTL_ALT")
    assert recovered.status == "ok" and recovered.value == fake.params["RTL_ALT"]
    assert link.probe_param_errors() is False and link.param_error_capable is False


def test_companion_heartbeat_not_mistaken_for_autopilot(links):
    port = free_udp_port()
    link = links(_scout_on_port(port))
    comp = UdpMav(port, sysid=1, compid=191)
    try:
        for _ in range(3):
            comp.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
            time.sleep(0.2)
        assert wait_for(lambda: link.snapshot().companion_status == mav.MAV_STATE_ACTIVE, 3.0)
        s = link.snapshot()
        assert s.link_status == LinkStatus.CONNECTING and s.link_age_s is None and s.sysid_seen is None
        assert s.companion_age_s is not None and s.companion_age_s < 2.0
        assert s.mode == "UNKNOWN"
    finally:
        comp.close()


def test_companion_heartbeat_alongside_autopilot(links, stoppers):
    port = free_udp_port()
    fake = FakeAutopilot(1, port).start()
    stoppers.append(fake)
    fake.set_mode_external(5)                                 # LOITER
    link = links(_scout_on_port(port))
    assert wait_for(lambda: link.snapshot().mode == "LOITER", 5.0)
    comp = UdpMav(port, sysid=1, compid=191)
    try:
        comp.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_STANDBY)
        assert wait_for(lambda: link.snapshot().companion_status == mav.MAV_STATE_STANDBY, 3.0)
        s = link.snapshot()
        assert s.mode == "LOITER" and s.link_status == LinkStatus.OK and s.foreign_hb_count == 0
    finally:
        comp.close()


def test_listener_receives_companion_messages(links):
    port = free_udp_port()
    link = links(_scout_on_port(port))
    got = []
    link.add_listener("HEARTBEAT", lambda m, t: got.append((m.get_srcSystem(), m.get_srcComponent())))
    comp = UdpMav(port, sysid=1, compid=191)
    other = UdpMav(port, sysid=7, compid=191)
    try:
        other.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 4)
        comp.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 4)
        assert wait_for(lambda: (1, 191) in got, 3.0)
        assert (7, 191) not in got
    finally:
        comp.close()
        other.close()


def test_port_error_reported_with_hint(links):
    def boom(*a, **kw):
        raise OSError("could not open port 'COM250'")
    d = dataclasses.replace(_scout_on_port(free_udp_port()), connection="COM250")
    link = links(d, connect=boom)
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.PORT_ERROR, 2.0)
    assert "port busy?" in link._port_error
    assert link.command_long(mav.MAV_CMD_DO_SET_MODE, [1, 6]).accepted is False


def test_missing_com_port_is_port_error_with_real_serial_backend(links):
    pytest.importorskip("serial")
    d = dataclasses.replace(_scout_on_port(free_udp_port()), connection="COM250")
    link = links(d)
    assert wait_for(lambda: link.snapshot().link_status == LinkStatus.PORT_ERROR, 5.0)
    assert "SerialException" in link._port_error and "port busy?" in link._port_error


def test_state_at_interpolates(fleet):
    link = fleet.links["scout"]
    assert wait_for(lambda: len(link._pos) >= 3 and len(link._att) >= 3, 3.0)
    t = (link._pos[-2][0] + link._pos[-1][0]) / 2
    if link._att[-1][0] < t:
        time.sleep(0.4)
    st = link.state_at(t)
    assert st is not None and st[0] == pytest.approx(-35.363261, abs=1e-4)
    assert link.state_at(0.0) is None
