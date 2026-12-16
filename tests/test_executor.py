"""Queue, preemption and result guarantees for G3."""
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from conftest import FakeClock, wait_for
from gcs.executor import ActionExecutor, make_action
from gcs.vehicle import CommandResult

ACK = CommandResult(True, 0)
NO_ACK = CommandResult(False, None, "no COMMAND_ACK")


@pytest.fixture
def executor():
    link = Mock()
    link.set_servo.return_value = link.change_speed.return_value = link.takeoff.return_value = ACK
    link.set_mode.return_value = link.arm.return_value = link.goto.return_value = True
    link.snapshot.return_value = SimpleNamespace(lat=1, mode="AUTO")
    modes = Mock()
    sleep = Mock()
    ex = ActionExecutor(SimpleNamespace(links={"a": link}), modes, FakeClock(0), threads=False, sleep=sleep)
    yield ex, link, modes, sleep
    ex.close()


def action(kind, **args):
    return make_action("a", kind, **args)


def cycle(drone="a"):
    return make_action(drone, "SERVO_CYCLE", drop_id=f"{drone}-k1", channel=9,
                       release_pwm=1900, hold_pwm=1100, dwell_s=0.01)


def finish(ex, submitted):
    while ex.process_one("a"):
        pass
    results = ex.drain_results()
    assert sorted(r.action_id for r in results) == sorted(a.action_id for a in submitted)
    assert ex.pending("a") == 0 and not ex.drain_results()
    return results


def test_priority_fifo_and_coalescing(executor):
    ex, link, _, _ = executor
    batch = [action("GOTO"), action("HOLD"), action("GOTO", lat=1, lon=2, alt=3),
             action("CHANGE_SPEED", mps=5), action("SET_MODE", mode="GUIDED"), action("MISSION_START")]
    ex.submit(batch)
    results = finish(ex, batch)
    assert [r.detail for r in results[:2]] == ["superseded", "superseded"]
    assert [r.kind for r in results if r.ok] == ["SET_MODE", "MISSION_START", "CHANGE_SPEED", "GOTO"]
    link.goto.assert_called_once_with(1, 2, 3)
    link.hold_position.assert_not_called()


def test_emergency_replaces_recall_and_flushes_queued_actions(executor):
    ex, link, _, _ = executor
    batch = [action("GOTO"), action("LAUNCH", alt=10), cycle(), action("RTL"), action("LAND")]
    ex.submit(batch)
    results = finish(ex, batch)
    details = {r.kind: r.detail for r in results}
    assert details == dict(GOTO="flushed", LAUNCH="flushed", SERVO_CYCLE="flushed", RTL="superseded", LAND="")
    assert link.method_calls == [call.set_mode("LAND", timeout=2)]
    retry = cycle()
    ex.submit([retry])
    assert finish(ex, [retry])[0].ok


def test_override_rejects_queued_and_future_commands_without_poisoning_next_launch(executor):
    ex, link, _, _ = executor
    batch = [action("RTL"), action("LAND")]
    ex.submit(batch[:1])
    ex.set_commandable("a", False)
    ex.submit(batch[1:])
    assert all(r.detail == "not commandable" for r in finish(ex, batch))
    assert not link.method_calls
    ex.set_commandable("a", True)
    launch = action("LAUNCH", alt=10)
    ex.submit([launch])
    assert finish(ex, [launch])[0].ok
    link.takeoff.assert_called_once_with(10)


@pytest.mark.parametrize("stage", ["set_mode", "arm", "set_mission_current"])
@pytest.mark.parametrize("override", [True, False])
def test_preempt_between_steps(executor, stage, override):
    ex, link, _, _ = executor
    batch = [action("MISSION_START") if stage == "set_mission_current" else action("LAUNCH", alt=10)]

    def interrupt(*args, **kwargs):
        getattr(link, stage).side_effect = None
        if override:
            ex.set_commandable("a", False)
        else:
            batch.append(action("LAND"))
            ex.submit(batch[-1:])
        return True

    getattr(link, stage).side_effect = interrupt
    ex.submit(batch)
    results = finish(ex, batch)
    assert not results[0].ok and results[0].detail == "preempted"
    if not override:
        assert results[1].kind == "LAND" and results[1].ok
    if stage == "set_mode":
        link.arm.assert_not_called()
    assert "AUTO" not in [c.args[0] for c in link.set_mode.call_args_list]
    link.takeoff.assert_not_called()


@pytest.mark.parametrize("mode", ["RTL", "LAND"])
def test_mode_retry_notifications_and_override(executor, mode):
    ex, link, modes, _ = executor

    def attempt(*args, **kwargs):
        assert modes.call_count == link.set_mode.call_count
        if modes.call_count == 2:
            ex.set_commandable("a", False)
        return False

    link.set_mode.side_effect = attempt
    batch = [action(mode)]
    ex.submit(batch)
    result, = finish(ex, batch)
    assert result.detail == "preempted" and result.data == {"attempts": 2}
    assert modes.call_args_list == [call("a", mode, 0)] * 2


def test_land_preempts_rtl_between_retries(executor):
    ex, link, _, _ = executor
    batch = [action("RTL"), action("LAND")]

    def attempt(mode, timeout):
        if mode == "RTL":
            ex.submit(batch[1:])
            return False
        return True

    link.set_mode.side_effect = attempt
    ex.submit(batch[:1])
    rtl, land = finish(ex, batch)
    assert rtl.detail == "preempted" and rtl.data["attempts"] == 1 and land.ok


def test_hold_from_auto_announces_guided_before_moving(executor):
    ex, link, modes, _ = executor
    link.attach_mock(modes, "expected")
    batch = [action("HOLD")]
    ex.submit(batch)
    assert finish(ex, batch)[0].ok
    assert link.method_calls == [call.snapshot(), call.expected("a", "GUIDED", 0),
                                 call.set_mode("GUIDED", timeout=5), call.hold_position()]


def test_servo_cycle_restores_hold_before_recall_and_rejects_duplicate(executor):
    ex, link, _, sleep = executor
    batch = [cycle(), action("RTL")]
    sleep.side_effect = lambda dwell: ex.submit(batch[1:])
    ex.submit(batch[:1])
    result, rtl = finish(ex, batch)
    assert result.ok and rtl.ok
    assert result.data == dict(release_sent=True, release_acked=True, hold_acked=True, t_release=0)
    duplicate = cycle()
    ex.submit([duplicate])
    assert finish(ex, [duplicate])[0].detail == "duplicate drop_id"
    assert link.method_calls == [call.set_servo(9, 1900), call.set_servo(9, 1100), call.set_mode("RTL", timeout=2)]


@pytest.mark.parametrize("replies", [[NO_ACK] * 3, [NO_ACK, OSError("offline")]])
def test_uncertain_release_keeps_evidence_and_restores_hold(executor, replies):
    ex, link, _, _ = executor
    link.set_servo.side_effect = replies + [NO_ACK, NO_ACK, ACK]
    batch = [cycle()]
    ex.submit(batch)
    result, = finish(ex, batch)
    assert not result.ok and result.data == dict(release_sent=True, release_acked=False, hold_acked=True, t_release=0)
    assert link.set_servo.call_args_list == [call(9, 1900)] * len(replies) + [call(9, 1100)] * 3


def test_errors_and_shutdown_return_one_result_each(executor):
    ex, link, _, _ = executor
    link.set_mode.side_effect = RuntimeError("offline")
    batch = [action("SET_MODE", mode="AUTO"), action("GOTO"), action("HOLD")]
    ex.submit(batch[:2])
    assert ex.process_one("a")
    ex.close()
    ex.submit(batch[2:])
    assert [r.detail for r in finish(ex, batch)] == ["RuntimeError: offline", "not commandable", "not commandable"]


@pytest.mark.integration
def test_threaded_cycle_over_loopback(fleet):
    ex = ActionExecutor(fleet)
    try:
        ex.submit([cycle("deliveryA"), cycle("deliveryA")])
        assert wait_for(lambda: ex.pending("deliveryA") == 0)
        first, second = ex.drain_results()
        assert first.ok and second.detail == "duplicate drop_id"
        assert [entry[1:] for entry in fleet.fakes[1].servo_log] == [(9, 1900), (9, 1100)]
    finally:
        ex.close()
