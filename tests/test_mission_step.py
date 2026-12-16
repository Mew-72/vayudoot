"""Pure G3 mission transitions. Load and settings rows are in test_mission_step_g2.py."""

import pytest

from conftest import FakeClock
from gcs.orchestrator import MissionInputs, mission_step
from gcs.published import MissionCtx, MissionState as S


@pytest.mark.parametrize("state", [S.LOADED, S.READY])
def test_prepare_requires_valid_settings_and_plan(state):
    before = MissionCtx(state, settings_hash="old" if state == S.READY else None)
    for valid_settings, valid_plan in [(True, False), (False, True)]:
        inp = MissionInputs(1, "prepare", settings_ok=valid_settings, plan_ok=valid_plan)
        ctx, actions, _ = mission_step(before, inp)
        assert ctx == before and not actions
    ctx, actions, _ = mission_step(before, MissionInputs(2, "prepare", settings_ok=True, plan_ok=True))
    assert ctx.state == S.PREPARING and ctx.since == 2 and not actions
    assert mission_step(ctx, MissionInputs(3)) == (ctx, [], [])


@pytest.mark.parametrize("passed", [True, False])
def test_prepare_result(passed):
    inp = MissionInputs(5, prepare_done=True, prepare_ok=passed, settings_hash="current")
    ctx, actions, _ = mission_step(MissionCtx(S.PREPARING), inp)
    assert ctx.state == (S.READY if passed else S.LOADED)
    assert ctx.settings_hash == ("current" if passed else None)
    assert not actions


def test_start_precheck_and_countdown_boundary():
    clock = FakeClock()
    ready = MissionCtx(S.READY, settings_hash="ready")
    ctx, actions, _ = mission_step(ready, MissionInputs(clock(), "start", start_precheck_ok=False))
    assert ctx == ready and not actions
    start = MissionInputs(clock(), "start", start_precheck_ok=True, settings_hash="ready", countdown_s=7)
    ctx, actions, _ = mission_step(ready, start)
    assert ctx.state == S.COUNTDOWN and ctx.countdown_end == clock() + 7 and ctx.start_t is None
    assert actions == ["LOCK"]
    assert mission_step(ctx, MissionInputs(clock.advance(6.75))) == (ctx, [], [])
    running, actions, _ = mission_step(ctx, MissionInputs(clock.advance(0.25)))
    assert running.state == S.RUNNING and running.start_t == clock() and actions == ["LAUNCH_SCOUT"]
    assert mission_step(running, MissionInputs(clock.advance(1))) == (running, [], [])


@pytest.mark.parametrize("command", ["abort", "recall"])
def test_countdown_cancel_takes_priority_at_deadline(command):
    before = MissionCtx(S.COUNTDOWN, countdown_end=12, settings_hash="ready")
    ctx, actions, _ = mission_step(before, MissionInputs(12, command))
    assert ctx.state == S.READY and ctx.countdown_end is None and ctx.start_t is None
    assert actions == ["UNLOCK"]
    assert mission_step(ctx, MissionInputs(13)) == (ctx, [], [])


def test_timer_reserves_exact_recall_interval():
    clock = FakeClock(0)
    running = MissionCtx(S.RUNNING, start_t=clock())
    limits = dict(time_limit_s=100, recall_reserve_s=15)
    assert mission_step(running, MissionInputs(clock.advance(84.75), **limits)) == (running, [], [])
    ctx, actions, _ = mission_step(running, MissionInputs(clock.advance(0.25), **limits))
    assert ctx.state == S.RECALLING and ctx.reason == "time" and actions == ["RTL_ALL"]
    assert mission_step(ctx, MissionInputs(clock.advance(1), **limits)) == (ctx, [], [])


@pytest.mark.parametrize("internal", [False, True])
def test_recall_operator_or_internal_fault(internal):
    inp = MissionInputs(20, command=None if internal else "recall", internal_error=internal)
    ctx, actions, events = mission_step(MissionCtx(S.RUNNING, start_t=5), inp)
    assert ctx.state == S.RECALLING and actions == ["RTL_ALL"]
    if internal:
        assert ctx.reason == "gcs_internal_error" and any(e.level == "CRITICAL" for e in events)


@pytest.mark.parametrize("state", [S.RUNNING, S.RECALLING])
def test_abort(state):
    ctx, actions, _ = mission_step(MissionCtx(state, start_t=2), MissionInputs(10, "abort"))
    assert ctx.state == S.EMERGENCY and actions == ["LAND_ALL"]
    assert mission_step(ctx, MissionInputs(11)) == (ctx, [], [])


def test_normal_completion_requires_landed_finished_and_no_work():
    before = MissionCtx(S.RUNNING, start_t=1)
    for down, done, work in [(False, True, False), (True, False, False), (True, True, True)]:
        inp = MissionInputs(10, all_down=down, scout_finished=done, work_remaining=work)
        assert mission_step(before, inp) == (before, [], [])
    ctx, actions, _ = mission_step(before, MissionInputs(10, all_down=True, scout_finished=True))
    assert ctx.state == S.COMPLETE and not actions


@pytest.mark.parametrize("state", [S.RECALLING, S.EMERGENCY])
def test_recovery_completion_only_requires_all_down(state):
    before = MissionCtx(state, start_t=1)
    assert mission_step(before, MissionInputs(10, work_remaining=True)) == (before, [], [])
    ctx, actions, _ = mission_step(before, MissionInputs(11, all_down=True, work_remaining=True))
    assert ctx.state == S.COMPLETE and not actions
