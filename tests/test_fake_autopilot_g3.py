"""G3 fake contracts exercised over loopback using the same link as the GCS."""
import pytest

import mission_io
from conftest import BASE_HOME, wait_for
from fake_autopilot import parse_args
from gcs.fleet import Fleet

pytestmark = pytest.mark.integration


@pytest.fixture
def scout_link(fake_fleet):
    opened = []

    def start(**kwargs):
        fakes, cfg = fake_fleet(n=1, **kwargs)
        fleet = Fleet(cfg)
        opened.append(fleet)
        fleet.start()
        link = fleet.links["scout"]
        assert link.wait_connected(5)
        return link, fakes[0]

    yield start
    for fleet in opened:
        fleet.close()


@pytest.mark.parametrize("fw,unknown", [("4.6", "timeout"), ("4.7", "absent")])
def test_firmware_param_replies_and_servo_feedback(scout_link, fw, unknown):
    args = parse_args(["--fw", fw, "--param", "SERIAL2_PROTOCOL=0", "--param", "FENCE_ALT_MAX=35"])
    link, fake = scout_link(fw=args.fw, params=dict(args.param))
    assert link.get_param("MISSING", timeout=0.35, retries=0).status == unknown
    assert link.get_param("SERIAL2_PROTOCOL").value == 0
    assert link.get_param("FENCE_ALT_MAX").value == 35
    assert link.set_servo(13, 1100).accepted
    assert wait_for(lambda: link.snapshot().servo_pwm[12] == 1100)
    assert [entry[1:] for entry in fake.servo_log] == [(13, 1100)]


def test_outside_uploaded_fence_cannot_arm(scout_link):
    link, fake = scout_link()
    lat, lon = BASE_HOME
    outside = [(lat + y, lon + x) for x, y in [(0, .001), (.001, .001), (.001, .002), (0, .002)]]
    assert link.upload_items(mission_io.fence_items(outside), mission_io.MT_FENCE)
    assert not link.arm()
    assert not fake.state["armed"]


def test_auto_progress_and_rtl_landing(scout_link):
    link, fake = scout_link(time_scale=20, fw="4.7", params={"RTL_ALT_M": 8, "RTL_ALT_FINAL_M": 0})
    lat, lon = BASE_HOME
    path = [(lat, lon + .0005), (lat + .0003, lon + .0005)]
    items = mission_io.mission_items(BASE_HOME, path, 5, 3)
    assert link.upload_items(items, mission_io.MT_MISSION)
    assert link.set_mode("GUIDED")
    assert link.arm()
    assert link.takeoff(5).accepted
    assert wait_for(lambda: link.snapshot().alt_rel_m == 5)
    assert link.set_mission_current(1)
    current, reached = [], []
    link.add_listener("MISSION_CURRENT", lambda msg, now: current.append(msg.seq))
    link.add_listener("MISSION_ITEM_REACHED", lambda msg, now: reached.append(msg.seq))
    assert link.set_mode("AUTO")
    assert wait_for(lambda: link.snapshot().mode == "RTL" and not link.snapshot().armed)
    assert reached == [2, 3]
    assert {2, 3, 4} <= set(current)
    assert fake.state["alt"] == 0
    assert (fake.state["lat"], fake.state["lon"]) == BASE_HOME
    assert fake.state["batt"] < 95
