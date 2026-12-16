"""Scout control and RTL landing sequences using synthetic telemetry and a deterministic clock."""
from dataclasses import replace

import pytest

from conftest import FAKES_CONFIG
from gcs.config import load_config
from gcs.deconfliction import DeconflictionMonitor, DeconflictionResult, Intent
from gcs.executor import ActionResult
from gcs.fleet import to_track
from gcs.scout import (LandingState, Permissions, ScoutPhase as P, ScoutState, landing_step,
                       permissions_for, scout_step)
from gcs.settings import build_schema, defaults
from gcs.vehicle import VehicleState
from geo import LocalFrame

S = defaults(build_schema(load_config(FAKES_CONFIG)))
SCOUT, A, B = "scout", "deliveryA", "deliveryB"
FRAME = LocalFrame(-35., 149.)
HOMES = {SCOUT: (0, 0), A: (1, 0), B: (2, 0)}
READY = Permissions(pad_granted=True, vertical_ok=True)
GROUND = VehicleState(SCOUT, "scout", 1)
FLYING = replace(GROUND, armed=True, alt_rel_m=18, mode="AUTO", batt_pct=85)


def step(state, snap=GROUND, now=0, perm=READY, mission="RUNNING", **kwargs):
    return scout_step(state, snap, perm, mission, kwargs.pop("launch_requested", False),
                      settings=S, now=now, **kwargs)


def test_launch_request_pad_permissions_and_survey_threshold():
    assert permissions_for(None, SCOUT) == Permissions()
    first = ScoutState()
    assert step(first)[:3] == (first, [], Intent())
    assert step(first, launch_requested=True, mission="COUNTDOWN")[:3] == (first, [], Intent())
    waiting, actions, take, _ = step(first, launch_requested=True)
    assert waiting.phase == P.WAIT_TAKEOFF and not actions and take == Intent(18, "takeoff")
    for perm in (Permissions(vertical_ok=True), Permissions(pad_granted=True)):
        assert step(waiting, perm=perm)[:3] == (waiting, [], take)
    launch, actions, intent, _ = step(waiting, now=1)
    assert launch.phase == P.TAKING_OFF and intent == take
    assert [(a.kind, a.args) for a in actions] == [("LAUNCH", {"alt": 18})]
    ack = ActionResult(actions[0].action_id, SCOUT, "LAUNCH", True, "", 2)
    climb = replace(FLYING, mode="GUIDED", alt_rel_m=16.19)
    launch, actions, _, _ = step(launch, climb, 2, results=(ack,))
    assert launch.phase == P.TAKING_OFF and not actions
    survey, actions, intent, _ = step(launch, replace(climb, alt_rel_m=16.2), 3)
    assert survey.phase == P.SURVEY and intent == Intent()
    assert [(a.kind, a.args) for a in actions] == [("MISSION_START", {"seq": 1})]
    assert not step(survey, FLYING, 4)[1]


def test_stale_link_cannot_advance_launch_survey_or_landing():
    waiting = ScoutState(P.WAIT_TAKEOFF)
    take = Intent(18, "takeoff")
    assert step(waiting, health="stale")[:3] == (waiting, [], take)
    launch = ScoutState(P.TAKING_OFF, launch_pending=True)
    ack = ActionResult("1", SCOUT, "LAUNCH", True, "", 2)
    climb = replace(FLYING, mode="GUIDED")
    state, actions, intent, _ = step(launch, climb, 2, health="stale", results=(ack,))
    assert state.phase == P.TAKING_OFF and not state.launch_pending and not actions and intent == take
    survey, actions, _, _ = step(state, climb, 3)
    assert [a.kind for a in actions] == ["MISSION_START"]
    assert step(survey, GROUND, 4, health="stale")[0].phase == P.SURVEY


def test_launch_retry_once_after_five_seconds_then_out():
    launch = ScoutState(phase=P.TAKING_OFF, launch_pending=True)
    fail = ActionResult("1", SCOUT, "LAUNCH", False, "arming failed", 1)
    waiting, actions, intent, _ = step(launch, now=1, results=(fail,))
    assert waiting.phase == P.WAIT_TAKEOFF and waiting.launch_attempts == 1
    assert not actions and intent.pad_request == "takeoff" and not step(waiting, now=5.99)[1]
    retry, actions, _, _ = step(waiting, now=6)
    assert [a.kind for a in actions] == ["LAUNCH"]
    out, actions, intent, _ = step(retry, now=7, results=(replace(fail, action_id="2", t=7),))
    assert out.phase == P.OUT and out.launch_attempts == 2 and "arming failed" in out.out_reason
    assert not actions and intent == Intent()
    assert step(out, now=30, launch_requested=True)[:3] == (out, [], Intent())


def test_preempted_launch_not_counted_and_recall_quiet():
    launch = ScoutState(phase=P.TAKING_OFF, launch_pending=True)
    result = ActionResult("1", SCOUT, "LAUNCH", False, "preempted", 1)
    state, actions, intent, _ = step(launch, FLYING, 1, mission="RECALLING", results=(result,))
    assert state.phase == P.RECALLED and state.launch_attempts == 0 and not state.launch_pending
    assert not actions and intent == Intent()


@pytest.mark.parametrize("health", ["override", "lost"])
def test_scout_out_is_terminal(health):
    out, actions, intent, _ = step(ScoutState(P.SURVEY), FLYING, health=health)
    assert out.phase == P.OUT and not actions and intent == Intent()
    assert step(out, FLYING, 2)[0].phase == P.OUT


@pytest.mark.parametrize("pct", [35, -1, 34])
def test_battery_rtl_only_when_known_and_below_threshold(pct):
    snap = replace(FLYING, batt_pct=pct)
    state, actions, _, _ = step(ScoutState(P.SURVEY), snap)
    if pct == 34:
        assert state.phase == P.RETURNING and state.return_reason == "battery"
        assert [a.kind for a in actions] == ["RTL"]
        assert not step(state, snap, 1)[1]
    else:
        assert state.phase == P.SURVEY and not actions


@pytest.mark.parametrize("phase,mode", [(P.TAKING_OFF, "RTL"), (P.SURVEY, "LAND"), (P.SURVEY, "BRAKE")])
def test_fc_failsafe_precedes_auto_start_or_battery_command(phase, mode):
    snap = replace(FLYING, mode=mode, batt_pct=10)
    state, actions, intent, _ = step(ScoutState(phase), snap, health="failsafe")
    assert state.phase == P.RETURNING and state.return_reason == "FC failsafe"
    assert not actions and intent == Intent()


def test_mission_end_to_landed():
    rtl = replace(FLYING, mode="RTL")
    returning, actions, _, _ = step(ScoutState(P.SURVEY), rtl, mission_done=True)
    assert returning.phase == P.RETURNING and returning.return_reason == "mission end" and not actions
    waiting = step(returning, rtl, 1, landing="hover")[0]
    assert waiting.phase == P.WAIT_LAND
    landing = step(waiting, replace(rtl, mode="LAND"), 2, landing="landing")[0]
    assert landing.phase == P.LANDING
    assert step(landing, GROUND, 3)[0].phase == P.LANDED


def hovering(did, alt):
    lat, lon = FRAME.to_ll(*HOMES[did])
    return VehicleState(did, "scout" if did == SCOUT else "delivery", list(HOMES).index(did) + 1,
                        armed=True, mode="RTL", lat=lat, lon=lon, alt_rel_m=alt, pos_age_s=0.)


def land(ls, snaps, now, deconf=None, settings=S):
    return landing_step(ls, snaps, HOMES, FRAME, deconf, set(snaps), settings, now)


def test_hovering_for_two_seconds_then_land_lowest_first_on_grant():
    snaps = {B: hovering(B, 30), A: hovering(A, 25), SCOUT: hovering(SCOUT, 20)}
    ls, actions, intents = land(LandingState(), snaps, 0)
    assert not actions and not intents
    assert not land(ls, snaps, 1.99)[2]
    ls, actions, intents = land(ls, snaps, 2)
    assert not actions and intents == {d: Intent(0, "land") for d in snaps}
    tracks = {d: to_track(snap, FRAME, True) for d, snap in snaps.items()}
    monitor = DeconflictionMonitor((0, 0), S, order=(A, B))
    result = monitor.evaluate(tracks, intents, set(), 3, hovering=set(snaps))
    assert permissions_for(result, SCOUT) == READY
    assert permissions_for(result, A) == Permissions(vertical_blocker=SCOUT)
    ls, actions, intents = land(ls, snaps, 3, result)
    assert [(a.drone_id, a.kind) for a in actions] == [(SCOUT, "LAND")]
    assert ls.phase_of(SCOUT, 3) == "landing" and ls.phase_of(A, 3) == "hover"
    snaps[SCOUT] = GROUND
    ls, actions, intents = land(ls, snaps, 4)
    assert not actions and SCOUT not in intents and ls.phase_of(SCOUT, 4) is None


@pytest.mark.parametrize("changes", [
    {"groundspeed_mps": 0.7}, {"lat": -35.001}, {"alt_rel_m": 22.1},
    {"mode": "GUIDED"}, {"armed": False}, {"lon": None},
])
def test_hover_interruption_restarts_timer(changes):
    snap = hovering(SCOUT, 20)
    ls = land(LandingState(), {SCOUT: snap}, 0)[0]
    ls, actions, intents = land(ls, {SCOUT: replace(snap, **changes)}, 2)
    assert not actions and not intents
    assert not land(ls, {SCOUT: snap}, 3)[2]


def test_eligibility_gap_resets_hover_and_auto_land_bypasses_manager():
    snaps = {SCOUT: hovering(SCOUT, 20)}
    ls = land(LandingState(), snaps, 0)[0]
    ls, _, _ = landing_step(ls, snaps, HOMES, FRAME, None, set(), S, 1)
    assert not land(ls, snaps, 2)[2]
    grant = DeconflictionResult(pad_grants={SCOUT}, vertical_ok={SCOUT: True})
    assert land(ls, snaps, 5, grant, dict(S, rtl_auto_land=True)) == (ls, [], {})


def test_pad_intrusion_during_landing_holds_once_and_resumes_when_clear():
    m = DeconflictionMonitor((0, 0), S, order=(A, B))
    snaps = {A: hovering(A, 25)}
    ls = land(LandingState(), snaps, 0)[0]
    ls, _, intents = land(ls, snaps, 2)

    def evaluate(now, commanded="GUIDED"):
        tracks = {d: to_track(snap, FRAME, True) for d, snap in snaps.items()}
        return m.evaluate(tracks, intents, set(), now, hovering={A}, gcs_commanded={A: commanded})

    ls, actions, intents = land(ls, snaps, 3, evaluate(3))
    assert [a.kind for a in actions] == ["LAND"]
    snaps[A] = replace(snaps[A], mode="LAND", alt_rel_m=22)
    snaps[SCOUT] = replace(hovering(SCOUT, 20), mode="AUTO")
    res = evaluate(4, "LAND")
    assert res.holds == {A: "pad column: scout"} and res.conflicts[0].yielder == A
    ls, actions, intents = land(ls, snaps, 4, res)
    assert [(a.drone_id, a.kind, a.args) for a in actions] == [(A, "HOLD", {})]
    pending = evaluate(4.5)
    assert pending.holds == {A: "pad column: scout"}
    assert not land(ls, snaps, 4.5, pending)[1]
    snaps[A] = replace(snaps[A], mode="GUIDED")
    assert not land(ls, snaps, 5, evaluate(5))[1]
    snaps[SCOUT] = replace(snaps[SCOUT], lat=-35.001)
    assert not land(ls, snaps, 6, evaluate(6))[1]
    assert not land(ls, snaps, 7.99, evaluate(7.99))[1]
    ls, actions, _ = land(ls, snaps, 8, evaluate(8))
    assert [a.kind for a in actions] == ["LAND"] and not ls.held


def test_held_drone_waits_for_guided_and_renewed_landing_clearance():
    ls = LandingState(landing=frozenset({A}), held=frozenset({A}))
    landing = replace(hovering(A, 25), mode="LAND")
    grant = DeconflictionResult(pad_grants={A}, vertical_ok={A: True})
    assert not land(ls, {A: landing}, 1, grant)[1]
    guided = replace(landing, mode="GUIDED")
    assert not land(ls, {A: guided}, 2, replace(grant, vertical_ok={A: False}))[1]
    assert not land(ls, {A: guided}, 3, replace(grant, pad_grants=frozenset()))[1]
    assert [a.kind for a in land(ls, {A: guided}, 4, grant)[1]] == ["LAND"]
