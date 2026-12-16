"""Pure checks of pad sequencing, vertical permission and the separation watchdog."""
from dataclasses import replace

import pytest

from conftest import FAKES_CONFIG
from gcs.config import load_config
from gcs.deconfliction import (DeconflictionMonitor, Intent, PadState, choose_yielder,
                               find_conflicts, in_pad_zone, pad_step, vertical_move_permitted)
from gcs.fleet import Track
from gcs.settings import build_schema, defaults

S = defaults(build_schema(load_config(FAKES_CONFIG)))
A, B, SCOUT = "deliveryA", "deliveryB", "scout"
PAD = (0., 0.)


def track(did, *, x=0., alt=20., mode="GUIDED", **changes):
    t = Track(did, "scout" if did == SCOUT else "delivery", x, 0., alt, 0., 0., 0.,
              alt > 0.5, 0., True, mode)
    return replace(t, **changes)


def monitor():
    return DeconflictionMonitor(PAD, S, order=(A, B))


def test_pad_fifo_and_release_at_clear_altitude():
    m = monitor()
    tracks = {d: track(d, alt=0) for d in (A, B)}
    intents = {B: Intent(25, "takeoff")}
    assert m.evaluate(tracks, intents, {A, B}, 0).pad_grants == {B}
    intents[A] = Intent(25, "takeoff")
    tracks[B] = track(B, alt=7)
    res = m.evaluate(tracks, intents, {A}, 1)
    assert res.pad.holder == B and res.pad.queue == ((A, "takeoff", 1),)
    # Leaving the zone releases the pad, but the next climb still needs vertical clearance.
    tracks[B] = track(B, alt=S["pad_clear_alt_m"])
    assert not m.evaluate(tracks, intents, {A}, 2).pad_grants
    tracks[B] = track(B, x=20, alt=10)
    res = m.evaluate(tracks, intents, {A}, 3)
    assert res.pad_grants == {A} and not res.pad.queue


def test_pad_step_without_center_still_releases_on_altitude():
    pad = PadState(A, "takeoff")
    result = pad_step(pad, {A: "takeoff"}, {A: track(A)}, set(), 1, S)
    assert result.holder is None and not result.queue


def test_pad_zone_and_queue_precedence_with_low_battery_tiebreak():
    blocker = track(SCOUT, x=S["pad_radius_m"], alt=7)
    assert in_pad_zone(blocker, PAD, S)
    assert not in_pad_zone(replace(blocker, airborne=False), PAD, S)
    assert not in_pad_zone(replace(blocker, alt=S["pad_clear_alt_m"]), PAD, S)
    tracks = {A: track(A, alt=0), B: track(B, alt=30), SCOUT: blocker}
    requests = {A: "takeoff"}
    pad = pad_step(PadState(), requests, tracks, {A}, 0, S, pad_xy=PAD)
    assert pad.holder is None
    tracks[SCOUT] = track(SCOUT, alt=25)
    requests.update({SCOUT: "land", B: "land"})
    pad = pad_step(pad, requests, tracks, {A}, 1, S, pad_xy=PAD, rtl_inbound=True)
    assert [d for d, _, _ in pad.queue] == [SCOUT, B, A]
    tracks[B] = track(B, alt=25, x=20)
    pad = pad_step(pad, requests, tracks, {A}, 2, S, pad_xy=PAD, batt={B: 10, SCOUT: 20})
    assert pad.holder == B and [d for d, _, _ in pad.queue] == [SCOUT, A]
    tracks[B] = track(B, alt=0)
    pad = pad_step(pad, requests, tracks, {A, B}, 3, S, pad_xy=PAD)
    assert pad.holder == SCOUT
    pad = pad_step(pad, requests, tracks, {A, B}, 4, S, pad_xy=PAD, lost={SCOUT})
    assert pad.holder == A


@pytest.mark.parametrize("x,alt,age,allowed", [
    (14, 18, 0, False), (15, 18, 0, True), (5, 29, 0, False), (5, 30, 0, True),
    (5, 5, 0, True), (35, 18, 2, True), (35, 18, 3, False), (65, 18, 10, True),
])
def test_vertical_permission_band_clearance_and_stale_inflation(x, alt, age, allowed):
    other = track(SCOUT, x=x, alt=alt, pos_age_s=age)
    assert vertical_move_permitted(track(A, alt=25), 10, [other], S) == (allowed, None if allowed else SCOUT)


def test_stale_warning_logged_once_per_episode():
    m = monitor()
    tracks = {A: track(A), SCOUT: track(SCOUT, x=35, pos_age_s=3)}
    res = m.evaluate(tracks, {A: Intent(5)}, set(), 1)
    assert res.vertical_blocker == {A: SCOUT} and res.warnings
    assert len(res.events) == 1 and res.events[0].level == "WARNING"
    assert not m.evaluate(tracks, {}, set(), 2).events
    tracks[SCOUT] = replace(tracks[SCOUT], pos_age_s=0)
    assert not m.evaluate(tracks, {}, set(), 3).warnings


def test_watchdog_predicted_conflict_and_continuous_release_hysteresis():
    m = monitor()
    tracks = {A: track(A, vx=3), B: track(B, x=15, vx=-3)}
    assert not find_conflicts(tracks, dict(S, sep_lookahead_s=0))
    res = m.evaluate(tracks, {}, set(), 0)
    assert res.conflicts[0].predicted and res.holds == {B: f"separation with {A}"}
    assert [e.data["kind"] for e in res.events] == ["conflict", "hold_start"]
    tracks.update({A: track(A), B: track(B, x=7)})
    assert not m.evaluate(tracks, {}, set(), 1).events
    tracks[B] = track(B, x=10)
    assert B in m.evaluate(tracks, {}, set(), 2).holds
    tracks[B] = track(B, x=9)  # outside conflict range but inside release margin
    assert B in m.evaluate(tracks, {}, set(), 4).holds
    tracks[B] = track(B, x=9, alt=25)
    assert B in m.evaluate(tracks, {}, set(), 5).holds
    assert B in m.evaluate(tracks, {}, set(), 6.99).holds
    res = m.evaluate(tracks, {}, set(), 7)
    assert not res.holds and [e.data["kind"] for e in res.events] == ["hold_end"]


def test_hold_waits_for_each_pair_to_clear():
    m = monitor()
    tracks = {A: track(A, x=-6), B: track(B), SCOUT: track(SCOUT, x=6)}
    assert set(m.evaluate(tracks, {}, set(), 0).holds) == {B}
    tracks.update({A: track(A, x=-9), SCOUT: track(SCOUT, x=20)})
    m.evaluate(tracks, {}, set(), 1)
    assert m.evaluate(tracks, {}, set(), 3).holds == {B: f"separation with {A}"}
    tracks[A] = track(A, x=-10)
    assert B in m.evaluate(tracks, {}, set(), 4).holds
    assert not m.evaluate(tracks, {}, set(), 6).holds


def test_priority_and_fc_control():
    a, b, scout = track(A), track(B), track(SCOUT)
    assert choose_yielder(a, b, None, order=(A, B)) == B
    assert choose_yielder(a, b, B, order=(A, B)) == A
    assert choose_yielder(a, scout, A) == A
    assert choose_yielder(replace(a, commandable=False), scout, None) is None
    for mode in ("RTL", "SMART_RTL", "LAND", "AUTO"):
        assert choose_yielder(replace(a, mode=mode), scout, None) is None
    assert choose_yielder(replace(a, mode="LAND"), scout, None, gcs_commanded={A: "LAND"}) == A
    m = monitor()
    assert A in m.evaluate({A: a, SCOUT: scout}, {}, set(), 0).holds
    res = m.evaluate({A: replace(a, mode="RTL"), SCOUT: scout}, {}, set(), 1)
    assert res.warnings and not res.holds and res.conflicts[0].yielder is None


@pytest.mark.parametrize("kind,alt,target", [("takeoff", 0, 25), ("land", 25, 0)])
def test_rtl_inbound_blocks_grant_until_hover(kind, alt, target):
    m = monitor()
    tracks = {SCOUT: track(SCOUT, x=45, mode="RTL", alt=30), A: track(A, alt=alt)}
    intents = {A: Intent(target, kind)}
    res = m.evaluate(tracks, intents, set(), 0)
    assert not res.pad_grants and res.warnings
    tracks[SCOUT] = replace(tracks[SCOUT], x=0)
    assert m.evaluate(tracks, intents, set(), 1, hovering={SCOUT}).pad_grants == {A}


def test_mid_climb_predicted_blocker_and_emergency_bypass():
    m = monitor()
    tracks = {A: track(A, alt=0), SCOUT: track(SCOUT, x=25)}
    intents = {A: Intent(25, "takeoff")}
    assert m.evaluate(tracks, intents, {A}, 0).pad_grants == {A}
    tracks.update({A: track(A, alt=4), SCOUT: track(SCOUT, x=25, vx=-6)})
    res = m.evaluate(tracks, intents, set(), 1)
    assert res.holds == {A: "pad column: scout"} and not res.vertical_ok[A]
    res = m.evaluate(tracks, intents, set(), 2, mission_state="EMERGENCY")
    assert not res.pad_grants and not res.holds and res.pad == PadState()


def test_recall_logs_watchdog_conflicts_without_holds():
    res = monitor().evaluate({A: track(A), B: track(B)}, {}, set(), 0, mission_state="RECALLING")
    assert not res.holds and res.conflicts[0].yielder is None
    assert res.events[0].data["kind"] == "conflict"


def test_unknown_position_age_is_conservative_and_loggable():
    tracks = {A: track(A), SCOUT: track(SCOUT, x=60, pos_age_s=float("inf"))}
    res = monitor().evaluate(tracks, {A: Intent(5)}, set(), 0)
    assert res.vertical_blocker == {A: SCOUT}
    assert res.events[0].data["pos_age_s"] is None


def test_default_takeoff_checks_the_entire_pad_zone_before_grant():
    tracks = {A: track(A, alt=0), SCOUT: track(SCOUT, x=10, alt=8)}
    res = monitor().evaluate(tracks, {A: Intent(pad_request="takeoff")}, {A}, 0)
    assert res.vertical_blocker == {A: SCOUT} and not res.pad_grants


def test_watchdog_default_priority_and_config_override():
    tracks = {A: track(A), B: track(B)}
    assert B in DeconflictionMonitor(PAD, S).evaluate(tracks, {}, set(), 0).holds
    assert A in DeconflictionMonitor(PAD, S, order=(B, A)).evaluate(tracks, {}, set(), 0).holds
