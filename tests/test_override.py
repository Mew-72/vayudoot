"""Override latching, return policy and failure recovery without hardware."""
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from conftest import FAKES_CONFIG
from gcs.config import load_config
from gcs.mission_run import MissionRun, recall_mode
from gcs.orchestrator import Orchestrator, classify_mode_change
from gcs.published import MissionCtx, MissionState as S
from gcs.vehicle import LinkStatus, VehicleState


@pytest.mark.parametrize("mode,expected,when,finished,result", [
    ("AUTO", "AUTO", 5, False, "expected"), ("AUTO", "AUTO", 6, False, "override"),
    ("RTL", None, 0, False, "failsafe"), ("RTL", None, 0, True, "mission_end"),
    ("LOITER", None, 0, False, "override"), ("LAND", None, 0, False, "failsafe"),
])
def test_classify(mode, expected, when, finished, result):
    assert classify_mode_change("AUTO", mode, expected, 0, when, "scout", finished) == result


def test_recall_never_reverses_a_landing():
    frame = SimpleNamespace(to_xy=lambda x, y: (x, y))
    settings = {"pad_radius_m": 5, "sep_vertical_m": 4, "drone.deliveryA.rtl_alt_m": 20}
    drone = VehicleState("deliveryA", "delivery", 2, mode="GUIDED", lat=1, lon=1, alt_rel_m=5)
    def mode(s, holder=None):
        return recall_mode(s, (0, 0), frame, settings, holder)
    assert mode(drone) == "LAND"
    high = replace(drone, alt_rel_m=21)
    assert mode(high) == "RTL"
    assert mode(high, drone.drone_id) == mode(replace(high, mode="LAND")) == "LAND"


def test_disarm_override_and_lost_accounting():
    snap = VehicleState("scout", "scout", 1, link_status=LinkStatus.OK, armed=True, alt_rel_m=12)
    run = MissionRun.__new__(MissionRun)
    run.previous = {"scout": snap}
    run.override, run.failsafe, run.lost_since = set(), set(), {}
    run.executor, run.board, run.event = Mock(), Mock(), Mock()
    run.homes = {"scout": (0, 0)}
    health, commandable = {}, {}
    run.observe({"scout": replace(snap, armed=False)}, health, commandable, 1)
    assert not commandable["scout"] and health["scout"] == "override"
    run.executor.set_commandable.assert_called_once_with("scout", False)
    lost = {"scout": replace(snap, link_status=LinkStatus.LOST)}
    for now in (2, 121, 122):
        run.observe(lost, health, commandable, now)
        assert run.all_down(lost) == (now == 122)
    assert run.unaccounted == {"scout"}


def test_three_consecutive_tick_errors_trigger_recall():
    fleet = Mock()
    fleet.snapshots.side_effect = RuntimeError("snapshots unavailable")
    orch = Orchestrator(load_config(FAKES_CONFIG), fleet)
    orch._ctx = MissionCtx(S.RUNNING, start_t=1)
    for n in range(3):
        orch.tick(now=n + 2)
        assert orch._ctx.state == (S.RUNNING if n < 2 else S.RECALLING)
    assert orch._ctx.reason == "gcs_internal_error"
    assert orch._events[-1]["level"] == "CRITICAL"
    orch.stop()
