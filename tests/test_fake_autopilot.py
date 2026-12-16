import time

import os
os.environ.setdefault("MAVLINK20", "1")
import pytest  # noqa: E402
from pymavlink import mavutil  # noqa: E402

import fake_autopilot  # noqa: E402
from fake_autopilot import FakeAutopilot  # noqa: E402
from conftest import free_udp_port  # noqa: E402

pytestmark = pytest.mark.integration


def test_cli_parses_sysid_and_port():
    a = fake_autopilot.parse_args(["--sysid", "3", "--port", "14553"])
    assert (a.sysid, a.port, a.host, a.fw) == (3, 14553, "127.0.0.1", "4.6")
    d = fake_autopilot.parse_args([])
    assert (d.sysid, d.port) == (1, 14560)          # README rehearsal defaults unchanged
    o = fake_autopilot.parse_args(["--home=-35.1,149.2", "--fw", "4.7", "--override-after", "3",
                                   "--time-scale", "5", "--companion-port", "14561"])
    assert o.home == (-35.1, 149.2) and o.fw == "4.7" and o.override_after == 3.0 and o.time_scale == 5.0
    with pytest.raises(SystemExit):
        fake_autopilot.parse_args(["--sysid", "255"])


@pytest.fixture
def listener_and_fake():
    port = free_udp_port()
    gcs = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=255, source_component=190)
    fake = FakeAutopilot(3, port).start()
    yield gcs, fake
    fake.stop()
    gcs.close()


def _hb(gcs, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        m = gcs.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
        if m is not None and m.get_srcSystem() == 3:
            return m
    return None


def test_heartbeat_from_configured_sysid(listener_and_fake):
    gcs, _ = listener_and_fake
    hb = _hb(gcs)
    assert hb is not None
    assert hb.get_srcSystem() == 3 and hb.get_srcComponent() == 1
    assert hb.type == mavutil.mavlink.MAV_TYPE_QUADROTOR
    assert hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA


def test_command_long_gets_ack_and_is_recorded(listener_and_fake):
    gcs, fake = listener_and_fake
    assert _hb(gcs) is not None                      # the udpin side learns the fake's address
    gcs.mav.command_long_send(3, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 4, 0, 0, 0, 0, 0)
    ack = gcs.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    assert ack is not None and ack.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE
    assert ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
    assert fake.commands and fake.commands[-1][1] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
    assert fake.state["mode"] == 4
    assert any(r["type"] == "COMMAND_LONG" for r in fake.received)


def test_command_for_other_sysid_is_ignored(listener_and_fake):
    gcs, fake = listener_and_fake
    assert _hb(gcs) is not None
    gcs.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0)
    assert gcs.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0) is None
    assert fake.commands == []


def test_request_message_home_and_version(listener_and_fake):
    gcs, _ = listener_and_fake
    assert _hb(gcs) is not None
    gcs.mav.command_long_send(3, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 242, 0, 0, 0, 0, 0, 0)
    home = gcs.recv_match(type="HOME_POSITION", blocking=True, timeout=3)
    assert home is not None and abs(home.latitude / 1e7 - (-35.363261)) < 1e-6
    gcs.mav.command_long_send(3, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
    ver = gcs.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=3)
    assert ver is not None and (ver.flight_sw_version >> 24, (ver.flight_sw_version >> 16) & 0xFF) == (4, 6)


def test_pause_stops_heartbeats_and_resume_restarts(listener_and_fake):
    gcs, fake = listener_and_fake
    assert _hb(gcs) is not None
    fake.pause()
    time.sleep(0.3)
    while gcs.recv_match(blocking=False) is not None:   # drain anything already in flight
        pass
    assert _hb(gcs, timeout=2.5) is None
    fake.resume()
    assert _hb(gcs, timeout=3.0) is not None


def test_streams_include_g1_messages(listener_and_fake):
    gcs, _ = listener_and_fake
    seen = set()
    end = time.monotonic() + 3
    want = {"GLOBAL_POSITION_INT", "ATTITUDE", "GPS_RAW_INT", "SYS_STATUS", "VFR_HUD", "EXTENDED_SYS_STATE"}
    while time.monotonic() < end and not want <= seen:
        m = gcs.recv_match(blocking=True, timeout=0.3)
        if m is not None:
            seen.add(m.get_type())
    assert want <= seen


def test_record_writes_jsonl(tmp_path):
    port = free_udp_port()
    rec = tmp_path / "rec.jsonl"
    gcs = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=255, source_component=190)
    fake = FakeAutopilot(2, port, record=str(rec)).start()
    try:
        assert gcs.recv_match(type="HEARTBEAT", blocking=True, timeout=3) is not None
        gcs.mav.heartbeat_send(6, 8, 0, 0, 4)
        time.sleep(0.5)
    finally:
        fake.stop()
        gcs.close()
    lines = rec.read_text().splitlines()
    assert lines and '"type": "HEARTBEAT"' in lines[0]


def test_fake_companion_is_opt_in_and_scout_only():
    from conftest import FAKES_CONFIG
    from gcs.config import load_config
    from tools.run_fakes import fake_commands

    cfg = load_config(FAKES_CONFIG)
    assert all("--fake-companion-id" not in cmd for cmd in fake_commands(cfg))
    for drone, cmd in zip(cfg.drones, fake_commands(cfg, fake_companion=True)):
        args = fake_autopilot.parse_args(cmd[2:])
        assert args.fake_companion_id == (drone.companion_compid if drone.role == "scout" else None)
    with pytest.raises(ValueError, match="127.0.0.1"):
        FakeAutopilot(host="192.0.2.1", fake_companion_id=191)


def test_fake_companion_repeats_alongside_autopilot():
    port = free_udp_port()
    gcs = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=255, source_component=190)
    fake = FakeAutopilot(3, port, fake_companion_id=192).start()
    try:
        for _ in range(2):
            assert _hb(gcs).get_srcComponent() == 1
            hb = _hb(gcs)
            assert hb.get_srcComponent() == 192
            assert hb.type == mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER
            assert hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID
            assert hb.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
    finally:
        fake.stop()
        gcs.close()
