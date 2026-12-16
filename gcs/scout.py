"""Scout state machine and the landing manager (design section 14). Pure functions.

Scout: ON_PAD -> WAIT_TAKEOFF (launch requested; asks the pad for "takeoff") -> TAKING_OFF (pad granted and
vertical move permitted: LAUNCH) -> SURVEY (>= 0.9 x cruise alt: MISSION_START = AUTO survey) -> RETURNING
(RTL: mission end, low battery -> GCS sends RTL, or FC failsafe) -> WAIT_LAND (hovering over home) -> LANDING
-> LANDED. OUT(reason) on pilot override, link lost or launch failure (LAUNCH retried once after 5 s; a
"preempted" result is not counted). In RECALLING the phase becomes RECALLED (no scout actions; the landing
manager lands it). The scout is never held by deconfliction (right of way).

Landing manager: drones eligible for a GCS-sequenced landing (RTL mode and commandable, plus the scout when
returning/recalled) that are "RTL-hovering" (within pad_radius_m of their home, |alt - rtl_alt| <= 2 m,
groundspeed < 0.7 m/s for 2 s) request the pad for "land"; on grant + vertical permission they get LAND. A
landing drone that deconfliction holds (pad column / separation) gets HOLD once and LAND again when the hold
is released. With rtl_auto_land the FC lands itself and the manager does nothing.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import Enum

from gcs.deconfliction import Intent
from gcs.events import Event
from gcs.executor import make_action
from gcs.settings import drone_key

LAUNCH_RETRY_S = 5.0
MAX_LAUNCH_ATTEMPTS = 2
MISSION_START_RETRY_S = 2.0
MAX_MISSION_START_ATTEMPTS = 3
TAKEOFF_DONE_FRACTION = 0.9
HOVER_ALT_TOL_M = 2.0
HOVER_SPEED_MPS = 0.7
HOVER_TIME_S = 2.0


class ScoutPhase(str, Enum):
    ON_PAD = "ON_PAD"
    WAIT_TAKEOFF = "WAIT_TAKEOFF"
    TAKING_OFF = "TAKING_OFF"
    SURVEY = "SURVEY"
    RETURNING = "RETURNING"
    WAIT_LAND = "WAIT_LAND"
    LANDING = "LANDING"
    LANDED = "LANDED"
    RECALLED = "RECALLED"
    OUT = "OUT"


P = ScoutPhase
FLYING = frozenset({P.TAKING_OFF, P.SURVEY, P.RETURNING, P.WAIT_LAND, P.LANDING, P.RECALLED})


@dataclass(frozen=True)
class ScoutState:
    phase: ScoutPhase = ScoutPhase.ON_PAD
    since: float = 0.0
    launch_attempts: int = 0
    out_reason: str | None = None
    return_reason: str | None = None
    retry_at: float | None = None             # next LAUNCH / MISSION_START not before this time
    launch_pending: bool = False              # LAUNCH submitted, result not yet seen
    start_attempts: int = 0                   # MISSION_START attempts
    start_pending: bool = False
    airborne_seen: bool = False


@dataclass(frozen=True)
class Permissions:
    pad_granted: bool = False
    vertical_ok: bool = False
    vertical_blocker: str | None = None


def permissions_for(deconf, drone_id: str) -> Permissions:
    """This drone's slice of a DeconflictionResult; None (first tick) -> nothing permitted."""
    if deconf is None:
        return Permissions()
    return Permissions(pad_granted=drone_id in deconf.pad_grants,
                       vertical_ok=bool(deconf.vertical_ok.get(drone_id, False)),
                       vertical_blocker=deconf.vertical_blocker.get(drone_id))


def _go(s: ScoutState, phase: ScoutPhase, now: float, **kw) -> ScoutState:
    return replace(s, phase=phase, since=now, **kw)


def scout_step(s: ScoutState, snap, perm: Permissions, mission_state: str, launch_requested: bool,
               results: tuple = (), settings: dict | None = None, now: float = 0.0, *, health: str = "ok",
               landing: str | None = None, mission_done: bool = False
               ) -> tuple[ScoutState, list, Intent, list[Event]]:
    """landing: the landing manager's view of the scout ("hover" | "landing" | None); mission_done: the scout's
    mission_seq reached the last (RTL) item."""
    settings = settings or {}
    did = snap.drone_id
    alt = float(settings.get(drone_key(did, "cruise_alt_m"), 18.0))
    ms = str(getattr(mission_state, "value", mission_state))
    actions, events = [], []
    none = Intent()
    take = Intent(target_alt=alt, pad_request="takeoff")

    # ---- action results for the scout's own actions
    for r in results:
        if r.kind == "LAUNCH":
            s = replace(s, launch_pending=False)
            if r.ok or s.phase != P.TAKING_OFF:
                continue
            if r.detail == "preempted":
                continue
            n = s.launch_attempts + 1
            if n >= MAX_LAUNCH_ATTEMPTS:
                s = _go(s, P.OUT, now, launch_attempts=n, out_reason=f"launch failed: {r.detail}")
                events.append(Event("ERROR", "scout", f"scout OUT: launch failed twice ({r.detail})"))
            else:
                s = _go(s, P.WAIT_TAKEOFF, now, launch_attempts=n, retry_at=now + LAUNCH_RETRY_S)
                events.append(Event("WARNING", "scout", f"launch failed ({r.detail}); retry in {LAUNCH_RETRY_S:.0f} s"))
        elif r.kind == "MISSION_START":
            s = replace(s, start_pending=False)
            if not r.ok and s.phase == P.SURVEY and r.detail != "preempted":
                s = replace(s, retry_at=now + MISSION_START_RETRY_S)
                events.append(Event("WARNING", "scout", f"survey start failed ({r.detail})"))

    if health != "stale" and snap.armed and (snap.alt_rel_m > 0.5 or snap.landed_state == "in_air"):
        s = replace(s, airborne_seen=True)

    # ---- terminal / global rules
    if s.phase in (P.OUT, P.LANDED):
        return s, [], none, events
    if health in ("override", "lost"):
        why = "pilot override" if health == "override" else "link lost"
        events.append(Event("WARNING", "scout", f"scout OUT: {why}"))
        return _go(s, P.OUT, now, out_reason=why), [], none, events
    if health != "stale" and s.phase in FLYING and s.airborne_seen and not snap.armed and not s.launch_pending:
        events.append(Event("INFO", "scout", "scout landed"))
        return _go(s, P.LANDED, now), [], none, events
    if ms == "EMERGENCY":
        return s, [], none, events
    if ms == "RECALLING":
        if s.phase in (P.ON_PAD, P.WAIT_TAKEOFF) and not s.launch_pending and not snap.armed:
            return _go(s, P.LANDED, now), [], none, events          # never left the pad
        if s.phase != P.RECALLED:
            s = _go(s, P.RECALLED, now)
        return s, [], none, events

    # Consume executor results even on a stale link, but keep the launch request
    # and wait for a fresh snapshot before advancing or issuing another command.
    if health == "stale":
        return s, [], take if s.phase in (P.WAIT_TAKEOFF, P.TAKING_OFF) else none, events

    # The FC may start a return during climb, before the first survey item.
    if s.phase in (P.ON_PAD, P.WAIT_TAKEOFF, P.TAKING_OFF, P.SURVEY):
        rtl = snap.mode in ("RTL", "SMART_RTL")
        if health == "failsafe" or (rtl and s.phase in (P.TAKING_OFF, P.SURVEY)):
            if not snap.armed and s.phase in (P.ON_PAD, P.WAIT_TAKEOFF):
                events.append(Event("WARNING", "scout", "scout OUT: FC failsafe before launch"))
                return _go(s, P.OUT, now, out_reason="FC failsafe"), [], none, events
            ended = rtl and mission_done and s.phase == P.SURVEY
            why = "mission end" if ended else "FC failsafe"
            events.append(Event("INFO" if ended else "WARNING", "scout", f"scout returning ({why})"))
            return _go(s, P.RETURNING, now, return_reason=why), [], none, events

    # ---- normal phases
    if s.phase == P.ON_PAD:
        if launch_requested and ms == "RUNNING":
            events.append(Event("INFO", "scout", "scout waiting for the pad (takeoff)"))
            return _go(s, P.WAIT_TAKEOFF, now), [], take, events
        return s, [], none, events

    if s.phase == P.WAIT_TAKEOFF:
        if (s.retry_at is None or now >= s.retry_at) and perm.pad_granted and perm.vertical_ok:
            actions.append(make_action(did, "LAUNCH", alt=alt))
            events.append(Event("INFO", "scout", f"scout LAUNCH to {alt:g} m"))
            return _go(s, P.TAKING_OFF, now, launch_pending=True, retry_at=None), actions, take, events
        return s, [], take, events

    if s.phase == P.TAKING_OFF:
        if not s.launch_pending and snap.armed and snap.alt_rel_m >= TAKEOFF_DONE_FRACTION * alt:
            actions.append(make_action(did, "MISSION_START", seq=1))
            events.append(Event("INFO", "scout", "scout at survey altitude: AUTO survey"))
            return _go(s, P.SURVEY, now, start_attempts=1, start_pending=True), actions, none, events
        return s, [], take, events

    if s.phase == P.SURVEY:
        low = settings.get("batt_return_pct", 0)
        if 0 <= snap.batt_pct < low:
            actions.append(make_action(did, "RTL"))
            events.append(Event("WARNING", "scout", f"scout battery {snap.batt_pct}% < {low}%: RTL"))
            return _go(s, P.RETURNING, now, return_reason="battery"), actions, none, events
        if snap.mode != "AUTO" and not s.start_pending and s.retry_at is not None and now >= s.retry_at:
            if s.start_attempts >= MAX_MISSION_START_ATTEMPTS:
                actions.append(make_action(did, "RTL"))
                events.append(Event("ERROR", "scout", "survey could not be started: RTL"))
                return _go(s, P.RETURNING, now, return_reason="survey start failed"), actions, none, events
            actions.append(make_action(did, "MISSION_START", seq=1))
            return replace(s, start_attempts=s.start_attempts + 1, start_pending=True, retry_at=None), \
                actions, none, events
        return s, [], none, events

    if s.phase in (P.RETURNING, P.WAIT_LAND, P.LANDING, P.RECALLED):
        if landing == "landing" and s.phase != P.LANDING:
            return _go(s, P.LANDING, now), [], none, events
        if landing == "hover" and s.phase == P.RETURNING:
            return _go(s, P.WAIT_LAND, now), [], none, events
        return s, [], none, events
    return s, [], none, events


# ---------------------------------------------------------------------------------------------- landing manager
@dataclass(frozen=True)
class LandingState:
    hover_since: dict = field(default_factory=dict)      # drone -> time it started RTL-hovering
    landing: frozenset = frozenset()                     # drones the GCS sent LAND (until disarmed)
    held: frozenset = frozenset()                        # landing drones currently holding for deconfliction

    def phase_of(self, drone_id: str, now: float) -> str | None:
        if drone_id in self.landing:
            return "landing"
        t0 = self.hover_since.get(drone_id)
        if t0 is not None and now - t0 >= HOVER_TIME_S:
            return "hover"
        return None


def rtl_hovering_now(snap, home_xy, frame, rtl_alt: float, s) -> bool:
    if (snap.lat is None or snap.lon is None or home_xy is None or frame is None
            or snap.mode != "RTL" or not snap.armed):
        return False
    x, y = frame.to_xy(snap.lat, snap.lon)
    return (math.hypot(x - home_xy[0], y - home_xy[1]) <= s["pad_radius_m"]
            and abs(snap.alt_rel_m - rtl_alt) <= HOVER_ALT_TOL_M and snap.groundspeed_mps < HOVER_SPEED_MPS)


def landing_step(ls: LandingState, snaps: dict, homes_xy: dict, frame, deconf, eligible: set, settings: dict,
                 now: float) -> tuple[LandingState, list, dict]:
    """GCS-sequenced landing of RTL-hovering drones, lowest first via the pad queue."""
    if settings.get("rtl_auto_land"):
        return ls, [], {}
    hover = {d: t for d, t in ls.hover_since.items() if d in eligible and snaps.get(d) is not None}
    landing, held = set(ls.landing), set(ls.held)
    actions, intents = [], {}
    holds = deconf.holds if deconf is not None else {}
    for did in sorted(set(eligible) | landing):
        snap = snaps.get(did)
        if snap is None:
            continue
        perm = permissions_for(deconf, did)
        can_land = perm.pad_granted and perm.vertical_ok and did not in holds
        if did in landing:
            if not snap.armed:
                landing.discard(did)
                held.discard(did)
                hover.pop(did, None)
                continue
            intents[did] = Intent(target_alt=0.0, pad_request="land")
            if did in holds and did not in held:
                held.add(did)
                actions.append(make_action(did, "HOLD"))
            elif did in held and snap.mode == "GUIDED" and can_land:
                held.discard(did)
                actions.append(make_action(did, "LAND"))
            continue
        rtl_alt = float(settings.get(drone_key(did, "rtl_alt_m"), 0.0))
        if rtl_hovering_now(snap, homes_xy.get(did), frame, rtl_alt, settings):
            hover.setdefault(did, now)
        else:
            hover.pop(did, None)
            continue
        if now - hover[did] < HOVER_TIME_S:
            continue
        intents[did] = Intent(target_alt=0.0, pad_request="land")
        if can_land:
            actions.append(make_action(did, "LAND"))
            landing.add(did)
    return LandingState(hover_since=hover, landing=frozenset(landing), held=frozenset(held)), actions, intents
