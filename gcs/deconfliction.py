"""Deconfliction monitor (design section 15 + review fix #1; brief task 9).

THIS IS DECONFLICTION, NOT CERTIFIED COLLISION AVOIDANCE. It keeps the GCS-commanded drones apart by
layering, pad sequencing, vertical-move permission and a separation watchdog that makes one drone hold
position. It relies on telemetry that can be late or wrong, cannot command an FC that is in an FC-initiated
RTL/LAND/AUTO, and cannot stop a drone the pilot has taken over. Staggered altitudes and RTL layers are the
primary barrier; this module is the second layer.

Layers:
- Pad sequencing: one drone at a time in the pad zone (inside pad_radius_m, below pad_clear_alt_m). Queue order:
  every "land" request before any "takeoff"; lands by altitude ascending (lowest hover first) then battery
  ascending; takeoffs FIFO. The head is granted only when no other airborne drone is in the pad zone, its
  vertical move is permitted, and no airborne drone is RTL-inbound (RTL mode, not yet hovering over its home,
  within descent_clearance_m + 30 m of the pad; review fix #1.2).
- Pad column (review fix #1.1): while the holder is in vertical transit its permission is re-checked every
  evaluation (including predicted positions); a denial gives holds[holder] = "pad column: <blocker>".
  The scout has right of way and is never held: a denial for a scout holder is a warning only.
- Vertical-move permission: band [min(alt, target) - sep_v, max(alt, target) + sep_v]; denied if another
  airborne drone in the band is closer than descent_clearance_m horizontally (stale tracks count as closer).
- Separation watchdog: a pair conflicts when both are airborne and horiz < sep_horizontal_m and
  vert < sep_vertical_m, now or after sep_lookahead_s at constant velocity. The yielder is the lower-priority
  drone that can yield (scout > pad holder > delivery drones in config order); a drone in an FC-initiated
  RTL/LAND/AUTO or not commandable cannot yield, a drone in a GCS-commanded LAND or a takeoff can. If neither
  can yield the conflict is a warning only. Holds release after the pair has been clear
  (horiz >= 1.2 sep_h or vert >= sep_v + 1) for hold_release_s. In RECALLING watchdog conflicts are logged only.
All functions except DeconflictionMonitor (which keeps the pad state and hold timers) are pure.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Iterable

from gcs.events import Event

STALE_POS_S = 2.0
STALE_SPEED_MPS = 12.0
STALE_MAX_M = 50.0
RTL_INBOUND_EXTRA_M = 30.0
FC_MODES_NO_YIELD = frozenset({"RTL", "SMART_RTL", "AUTO", "LAND"})


@dataclass(frozen=True)
class Intent:
    target_alt: float | None = None
    pad_request: str | None = None          # "takeoff" | "land" | None


@dataclass(frozen=True)
class PadState:
    holder: str | None = None
    holder_kind: str | None = None
    queue: tuple[tuple[str, str, float], ...] = ()     # (drone, kind, t_requested)
    served: frozenset = frozenset()                    # (drone, kind) done while the request is still standing
    holder_since: float | None = None


@dataclass(frozen=True)
class Conflict:
    a: str
    b: str
    horiz_m: float
    vert_m: float
    predicted: bool
    yielder: str | None


@dataclass(frozen=True)
class DeconflictionResult:
    pad: PadState = field(default_factory=PadState)
    pad_grants: frozenset = frozenset()
    vertical_ok: dict = field(default_factory=dict)
    vertical_blocker: dict = field(default_factory=dict)
    holds: dict = field(default_factory=dict)            # drone -> reason
    conflicts: tuple = ()
    warnings: tuple = ()
    events: tuple = ()                                   # Events for the session log (conflicts.jsonl + events)


# ---------------------------------------------------------------------------------------------- geometry
def horiz(a, b) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def predict(t, dt: float):
    """Track position after dt seconds at constant velocity (alt never below 0)."""
    if dt <= 0:
        return t
    return replace(t, x=t.x + t.vx * dt, y=t.y + t.vy * dt, alt=max(0.0, t.alt + t.vz_up * dt))


def stale_reduction(t) -> float:
    """Metres a stale track's horizontal distance is reduced by (conservative inflation)."""
    age = t.pos_age_s
    if age is None or math.isinf(age):
        return STALE_MAX_M
    if age <= STALE_POS_S:
        return 0.0
    return min(age * STALE_SPEED_MPS, STALE_MAX_M)


def in_pad_zone(t, pad_xy, s) -> bool:
    if t is None or not t.airborne or pad_xy is None:
        return False
    return math.hypot(t.x - pad_xy[0], t.y - pad_xy[1]) <= s["pad_radius_m"] and t.alt < s["pad_clear_alt_m"]


def vertical_move_permitted(mover, target_alt: float, others: Iterable, s, *, lookahead_s: float = 0.0
                            ) -> tuple[bool, str | None]:
    """May `mover` move vertically from its altitude to target_alt now? (ok, blocker id)."""
    lo = min(mover.alt, target_alt) - s["sep_vertical_m"]
    hi = max(mover.alt, target_alt) + s["sep_vertical_m"]
    clear = s["descent_clearance_m"]
    for o in others:
        if o is None or o.drone_id == mover.drone_id or not o.airborne:
            continue
        cands = [o] + ([predict(o, lookahead_s)] if lookahead_s > 0 else [])
        red = stale_reduction(o)
        for p in cands:
            if lo <= p.alt <= hi and horiz(mover, p) - red < clear:
                return False, o.drone_id
    return True, None


def _pair_metrics(a, b, dt: float) -> tuple[float, float]:
    pa, pb = predict(a, dt), predict(b, dt)
    return horiz(pa, pb), abs(pa.alt - pb.alt)


def find_conflicts(tracks: dict, s, now: float = 0.0) -> list[Conflict]:
    """Pairwise separation conflicts among airborne tracks, now or at the look-ahead (yielder not chosen)."""
    ids = sorted(i for i, t in tracks.items() if t is not None and t.airborne)
    out = []
    sh, sv, la = s["sep_horizontal_m"], s["sep_vertical_m"], s["sep_lookahead_s"]
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            ta, tb = tracks[a], tracks[b]
            h, v = horiz(ta, tb), abs(ta.alt - tb.alt)
            if h < sh and v < sv:
                out.append(Conflict(a, b, h, v, False, None))
                continue
            if la > 0:
                ph, pv = _pair_metrics(ta, tb, la)
                if ph < sh and pv < sv:
                    out.append(Conflict(a, b, h, v, True, None))
    return out


def can_yield(t, gcs_commanded: dict | None = None) -> bool:
    """A drone can be told to hold unless it is the pilot's, not commandable, or in an FC-initiated
    RTL/LAND/AUTO. A GCS-commanded LAND (sequenced landing) can yield (review fix #1.1)."""
    if t is None or not t.commandable:
        return False
    if t.mode in FC_MODES_NO_YIELD:
        return t.mode == "LAND" and (gcs_commanded or {}).get(t.drone_id) == "LAND"
    return True


def priority_rank(t, pad_holder: str | None, order: tuple = ()) -> int:
    """0 = highest (scout), 1 = pad holder, then delivery drones in config order."""
    if t.role == "scout":
        return 0
    if t.drone_id == pad_holder:
        return 1
    return 2 + (order.index(t.drone_id) if t.drone_id in order else len(order))


def choose_yielder(a, b, pad_holder: str | None, *, gcs_commanded: dict | None = None, order: tuple = ()
                   ) -> str | None:
    """Lower-priority drone that can yield; the other one if it cannot (never the scout); None if neither."""
    lo, hi = sorted((a, b), key=lambda t: (priority_rank(t, pad_holder, order), t.drone_id), reverse=True)
    for t in (lo, hi):
        if t.role != "scout" and can_yield(t, gcs_commanded):
            return t.drone_id
    return None


# ---------------------------------------------------------------------------------------------- pad queue
def _queue_order(queue, tracks, batt):
    def key(e):
        did, kind, t_req = e
        tr = tracks.get(did)
        if kind == "land":
            return (0, tr.alt if tr is not None else math.inf, (batt or {}).get(did, 100), t_req)
        return (1, 0.0, 0, t_req)
    return tuple(sorted(queue, key=key))


def pad_step(pad: PadState, requests: dict, tracks: dict, landed: set, now: float, s, *,
             targets: dict | None = None, pad_xy=None, lookahead_s: float = 0.0, rtl_inbound: bool = False,
             lost: Iterable = (), batt: dict | None = None) -> PadState:
    """One pad-queue update. requests: drone -> "takeoff"|"land"; landed: disarmed drones; targets: drone ->
    target alt; rtl_inbound: an FC-driven RTL arrival is near the pad (no grant)."""
    targets = targets or {}
    lost = set(lost)
    holder, kind, since = pad.holder, pad.holder_kind, pad.holder_since
    served = {(d, k) for d, k in pad.served if requests.get(d) == k}
    if holder is not None:
        tr = tracks.get(holder)
        release = requests.get(holder) != kind or holder in lost
        if not release and kind == "takeoff" and tr is not None:
            out_r = pad_xy is not None and math.hypot(tr.x - pad_xy[0], tr.y - pad_xy[1]) > s["pad_radius_m"]
            release = tr.alt >= s["pad_clear_alt_m"] or (tr.airborne and out_r)
        if not release and kind == "land":
            release = holder in landed
        if release:
            if requests.get(holder) == kind:
                served.add((holder, kind))
            holder, kind, since = None, None, None
    queue = [e for e in pad.queue if requests.get(e[0]) == e[1] and e[0] not in lost]
    queued = {e[0] for e in queue}
    for did, k in sorted(requests.items()):
        if k is None or did == holder or did in queued or (did, k) in served or did in lost:
            continue
        queue.append((did, k, now))
    queue = list(_queue_order(queue, tracks, batt))
    if holder is None and queue:
        did, k, _ = queue[0]
        tr = tracks.get(did)
        others = [t for i, t in tracks.items() if i != did and t is not None]
        zone_busy = any(in_pad_zone(t, pad_xy, s) for t in others)
        target = targets.get(did, 0.0 if k == "land" else s["pad_clear_alt_m"])
        if tr is not None and not zone_busy and not rtl_inbound:
            ok, _ = vertical_move_permitted(tr, target, others, s, lookahead_s=lookahead_s)
            if ok:
                holder, kind, since = did, k, now
                queue.pop(0)
    return PadState(holder=holder, holder_kind=kind, queue=tuple(queue), served=frozenset(served),
                    holder_since=since)


def rtl_inbound(tracks: dict, pad_xy, s, hovering: set, exclude: str | None = None) -> str | None:
    """An airborne drone in RTL that is not yet RTL-hovering and is within descent_clearance + 30 m of the pad."""
    if pad_xy is None:
        return None
    r = s["descent_clearance_m"] + RTL_INBOUND_EXTRA_M
    for did, t in sorted(tracks.items()):
        if t is None or did == exclude or not t.airborne or t.mode not in ("RTL", "SMART_RTL") or did in hovering:
            continue
        if math.hypot(t.x - pad_xy[0], t.y - pad_xy[1]) <= r:
            return did
    return None


# ---------------------------------------------------------------------------------------------- monitor
@dataclass(frozen=True)
class _Hold:
    drone: str
    kind: str                    # "sep" | "pad"
    other: str

    @property
    def reason(self) -> str:
        return f"pad column: {self.other}" if self.kind == "pad" else f"separation with {self.other}"


class DeconflictionMonitor:
    def __init__(self, pad_xy, settings: dict, clock=None, order: tuple = ()):
        self.pad_xy = pad_xy
        self.s = dict(settings)
        self.order = tuple(order)
        self.pad = PadState()
        self._clear_since: dict[_Hold, float | None] = {}
        self._active: set[tuple[str, str]] = set()
        self._stale_warned: set[str] = set()

    def evaluate(self, tracks: dict, intents: dict, landed: set, now: float, *, mission_state: str | None = None,
                 gcs_commanded: dict | None = None, hovering: set | frozenset = frozenset(),
                 lost: Iterable = (), batt: dict | None = None) -> DeconflictionResult:
        s = self.s
        la = s["sep_lookahead_s"]
        events: list[Event] = []
        warnings: list[str] = []
        tracks = {k: v for k, v in tracks.items() if v is not None}
        intents = {k: v for k, v in intents.items() if v is not None}
        state = str(getattr(mission_state, "value", mission_state)) if mission_state is not None else None

        for did, t in sorted(tracks.items()):
            if t.airborne and stale_reduction(t) > 0:
                age = t.pos_age_s
                if age is not None and not math.isfinite(age):
                    age = None
                age_text = f"{age:.1f} s old" if age is not None else "age unknown"
                warnings.append(f"{did}: position {age_text}, treated as closer")
                if did not in self._stale_warned:
                    self._stale_warned.add(did)
                    events.append(Event("WARNING", "deconfliction", f"{did}: stale position, clearance inflated",
                                        {"drone": did, "pos_age_s": age}))
            else:
                self._stale_warned.discard(did)

        # ---------------------------------------------------------------- pad queue
        requests = {d: i.pad_request for d, i in intents.items() if i.pad_request}
        targets = {d: i.target_alt for d, i in intents.items() if i.target_alt is not None}
        for d, kind in requests.items():
            if kind == "land":
                targets[d] = 0.0
            elif kind == "takeoff":
                targets.setdefault(d, s["pad_clear_alt_m"])
        if state == "EMERGENCY":                     # LAND in place, pad bypassed
            self.pad = PadState()
        else:
            prev_holder = self.pad.holder
            inbound = rtl_inbound(tracks, self.pad_xy, s, set(hovering))
            self.pad = pad_step(self.pad, requests, tracks, set(landed), now, s, targets=targets,
                                pad_xy=self.pad_xy, lookahead_s=la, rtl_inbound=inbound is not None,
                                lost=lost, batt=batt)
            if inbound is not None and self.pad.queue and self.pad.holder is None:
                warnings.append(f"pad grant waits: {inbound} returning (RTL) near the pad")
            if self.pad.holder != prev_holder:
                if prev_holder is not None:
                    events.append(Event("INFO", "pad", f"pad released by {prev_holder}", {"drone": prev_holder}))
                if self.pad.holder is not None:
                    events.append(Event("INFO", "pad", f"pad granted to {self.pad.holder} ({self.pad.holder_kind})",
                                        {"drone": self.pad.holder, "kind": self.pad.holder_kind}))
        holder = self.pad.holder
        grants = frozenset({holder}) if holder else frozenset()

        # ---------------------------------------------------------------- vertical permission per intent
        vok: dict[str, bool] = {}
        vblock: dict[str, str] = {}
        for did, target in targets.items():
            t = tracks.get(did)
            if t is None:
                continue
            ok, blk = vertical_move_permitted(t, target, tracks.values(), s, lookahead_s=la)
            vok[did] = ok
            if blk:
                vblock[did] = blk

        # ---------------------------------------------------------------- pad column (holder in vertical transit)
        pad_denied: dict[str, str] = {}
        if holder in vblock:
            t, blk = tracks[holder], vblock[holder]
            transit = ((self.pad.holder_kind == "land" and holder not in landed)
                       or (self.pad.holder_kind == "takeoff" and t.alt < targets[holder] - 1.0))
            if transit:
                if t.role == "scout":
                    warnings.append(f"pad column: {blk} near the scout's vertical path (scout has right of way)")
                elif not can_yield(t, gcs_commanded):
                    warnings.append(f"pad column: {blk} near {holder}, cannot yield")
                else:
                    pad_denied[holder] = blk

        # ---------------------------------------------------------------- separation watchdog
        raw = find_conflicts(tracks, s, now)
        conflicts = []
        recalling = state == "RECALLING"
        for c in raw:
            y = None if recalling or state == "EMERGENCY" else choose_yielder(
                tracks[c.a], tracks[c.b], holder, gcs_commanded=gcs_commanded, order=self.order)
            conflicts.append(replace(c, yielder=y))
            if y is None:
                warnings.append(f"separation {c.a}/{c.b}: {c.horiz_m:.1f} m / {c.vert_m:.1f} m, no drone can yield"
                                + (" (recall: logged only)" if recalling else ""))
        keys = {(c.a, c.b) for c in conflicts}
        for c in conflicts:
            if (c.a, c.b) not in self._active:
                events.append(Event("WARNING", "deconfliction",
                                    f"conflict {c.a}/{c.b}: {c.horiz_m:.1f} m horizontal, {c.vert_m:.1f} m vertical"
                                    + (" (predicted)" if c.predicted else "") + (f", {c.yielder} holds" if c.yielder else ""),
                                    {"kind": "conflict", "a": c.a, "b": c.b, "horiz_m": round(c.horiz_m, 2),
                                     "vert_m": round(c.vert_m, 2), "predicted": c.predicted, "yielder": c.yielder}))
        for k in self._active - keys:
            events.append(Event("INFO", "deconfliction", f"conflict {k[0]}/{k[1]} cleared",
                                {"kind": "conflict_end", "a": k[0], "b": k[1]}))
        self._active = keys

        # ---------------------------------------------------------------- holds with hysteresis
        # Track clearance independently for every pair. A pad intrusion and a watchdog conflict
        # can affect the same drone, with different release thresholds.
        before = self._hold_reasons()
        active = {_Hold(d, "pad", other) for d, other in pad_denied.items()}
        active.update(_Hold(c.yielder, "sep", c.b if c.yielder == c.a else c.a)
                      for c in conflicts if c.yielder)
        for h in active:
            self._clear_since[h] = None
        for h in list(self._clear_since):
            if h in active:
                continue
            t, o = tracks.get(h.drone), tracks.get(h.other)
            # The executor announces GUIDED before the FC confirms it. Keep an existing
            # landing hold through this interval, without initiating a hold on FC-driven LAND.
            hold_pending = (t is not None and t.commandable and t.mode == "LAND"
                            and h.drone == holder and (gcs_commanded or {}).get(h.drone) == "GUIDED")
            if state == "EMERGENCY" or (recalling and h.kind == "sep") or (
                    not hold_pending and not can_yield(t, gcs_commanded)):
                del self._clear_since[h]
                continue
            if hold_pending:
                self._clear_since[h] = None
                continue
            clear = (h.kind == "pad" or o is None or not o.airborne or not t.airborne
                     or horiz(t, o) >= 1.2 * s["sep_horizontal_m"]
                     or abs(t.alt - o.alt) >= s["sep_vertical_m"] + 1.0)
            if not clear:
                self._clear_since[h] = None
            elif self._clear_since[h] is None:
                self._clear_since[h] = now
            elif now - self._clear_since[h] >= s["hold_release_s"]:
                del self._clear_since[h]
        holds = self._hold_reasons()
        for did in sorted(holds.keys() - before.keys()):
            events.append(self._hold_event(did, "start", holds[did]))
        for did in sorted(before.keys() - holds.keys()):
            events.append(self._hold_event(did, "end", before[did]))
        return DeconflictionResult(pad=self.pad, pad_grants=grants, vertical_ok=vok, vertical_blocker=vblock,
                                   holds=holds, conflicts=tuple(conflicts), warnings=tuple(warnings),
                                   events=tuple(events))

    def _hold_reasons(self) -> dict[str, str]:
        # Show the active pad blocker first, then active conflicts, then holds awaiting release.
        reasons = {}
        for h in sorted(self._clear_since, key=lambda h: (self._clear_since[h] is not None, h.kind, h.other)):
            reasons.setdefault(h.drone, h.reason)
        return reasons

    @staticmethod
    def _hold_event(did: str, which: str, reason: str) -> Event:
        lvl = "WARNING" if which == "start" else "INFO"
        msg = f"{did} HOLD: {reason}" if which == "start" else f"{did} hold released ({reason})"
        return Event(lvl, "deconfliction", msg, {"kind": f"hold_{which}", "drone": did, "reason": reason})
