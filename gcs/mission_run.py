"""Per-mission state for the control thread, from countdown expiry to completion."""
from __future__ import annotations

import math
from dataclasses import replace

from gcs.deconfliction import DeconflictionMonitor
from gcs.events import Event
from gcs.executor import make_action
from gcs.fleet import is_airborne, to_track
from gcs.planner import scout_mission_items
from gcs.published import MissionState as S
from gcs.scout import LandingState, ScoutPhase, ScoutState, landing_step, permissions_for, rtl_hovering_now, scout_step
from gcs.settings import drone_key
from gcs.vehicle import LinkStatus


def classify_mode_change(prev, new, expected, expected_t, now, role, mission_done):
    """Classify transitions only. Identical successive heartbeats are not transitions."""
    if new == expected and expected_t is not None and 0 <= now - expected_t <= 5:
        return "expected"
    if role == "scout" and prev == "AUTO" and new == "RTL" and mission_done:
        return "mission_end"
    if new in ("RTL", "SMART_RTL", "LAND", "BRAKE"):
        return "failsafe"
    return "override"


def recall_mode(snap, home, frame, settings, holder):
    """A recall must not reverse an existing landing or climb through the pad column."""
    if snap.mode == "LAND" or snap.drone_id == holder:
        return "LAND"
    if home is not None and snap.lat is not None and snap.lon is not None:
        distance = math.dist(frame.to_xy(snap.lat, snap.lon), home)
        rtl = settings[drone_key(snap.drone_id, "rtl_alt_m")]
        if distance <= settings["pad_radius_m"] and snap.alt_rel_m < rtl - settings["sep_vertical_m"]:
            return "LAND"
    return "RTL"


class MissionRun:
    def __init__(self, plan, snaps, executor, board, delivery, event, session):
        self.settings = plan.settings
        self.frame = plan.areas.frame
        self.homes = {k: self.frame.to_xy(*v) for k, v in plan.homes_ll.items()}
        self.monitor = DeconflictionMonitor(plan.pad_xy, self.settings, order=tuple(snaps))
        self.scout_id = plan.scout_id
        self.last_seq = len(scout_mission_items(plan)) - 1
        self.executor, self.board, self.delivery = executor, board, delivery
        self.event, self.session = event, session
        self.previous = snaps
        self.scout = ScoutState()
        self.landing = LandingState()
        self.deconf = None
        self.intents = {}
        self.override, self.failsafe = set(), set()
        self.expected = {}
        self.lost_since = {}
        self.unaccounted = set()
        self.last_track = -math.inf
        self.session.touch("conflicts.jsonl")

    def mission_done(self, snap):
        return snap.mission_seq is not None and snap.mission_seq >= self.last_seq

    def observe(self, snaps, health, commandable, now):
        for did, snap in snaps.items():
            prev = self.previous.get(did)
            if snap.link_status == LinkStatus.LOST:
                self.lost_since.setdefault(did, now)
            else:
                self.lost_since.pop(did, None)
            if prev and did not in self.override and snap.link_status == LinkStatus.OK:
                change = None
                if is_airborne(prev) and not snap.armed and snap.alt_rel_m > 0.5:
                    change = "override"
                elif prev.mode != snap.mode:
                    mode, t = self.expected.get(did, (None, None))
                    change = classify_mode_change(prev.mode, snap.mode, mode, t, now, snap.role,
                                                  self.mission_done(snap))
                if change == "override":
                    self.override.add(did)
                    self.executor.set_commandable(did, False)
                    self.board.release(did, change, now)
                    self.event(Event("WARNING", did, f"{snap.mode}: pilot has control"))
                elif change == "failsafe" and did not in self.failsafe:
                    self.failsafe.add(did)
                    self.board.release(did, change, now)
                    self.event(Event("WARNING", did, f"Uncommanded {snap.mode}: failsafe"))
            if did in self.override:
                health[did], commandable[did] = "override", False
            elif did in self.failsafe and health[did] == "ok":
                health[did] = "failsafe"
        self.previous = snaps
        self.unaccounted = {k for k, t in self.lost_since.items() if now - t >= 120}

    def all_down(self, snaps):
        return all(k in self.unaccounted or
                   (k in snaps and snaps[k].link_status == LinkStatus.OK and not snaps[k].armed
                    and not self.executor.pending(k)) for k in self.homes)

    def fleet_action(self, ctx, snaps, commandable):
        """Preempt an in-flight launch even before the next armed heartbeat."""
        emergency = ctx.state == S.EMERGENCY
        sent = set(ctx.land_sent if emergency else ctx.recall_sent)
        holder = self.deconf.pad.holder if self.deconf else None
        actions = []
        for did, snap in snaps.items():
            if did in sent or not (snap.armed or (did == self.scout_id and self.scout.launch_pending)):
                continue
            if did in self.override:
                self.event(Event("WARNING", did, "Skipping command: pilot has control"))
                sent.add(did)
                continue
            if not commandable.get(did) or snap.link_status != LinkStatus.OK:
                continue
            mode = "LAND" if emergency else recall_mode(snap, self.homes.get(did), self.frame, self.settings, holder)
            actions.append(make_action(did, mode))
            sent.add(did)
        self.executor.submit(actions)
        if emergency:
            return replace(ctx, land_sent=frozenset(sent))
        return replace(ctx, recall_sent=frozenset(sent))

    def advance(self, ctx, snaps, results, health, commandable, now):
        s = self.settings
        sid = self.scout_id
        tracks = {k: to_track(v, self.frame, commandable[k]) for k, v in snaps.items()}
        lost = self.override | {k for k in snaps if health[k] == "lost"}
        eligible = {k for k, snap in snaps.items() if commandable[k] and snap.link_status == LinkStatus.OK}
        hovering = {k for k in eligible if self.landing.phase_of(k, now) == "hover"
                    and rtl_hovering_now(snaps[k], self.homes.get(k), self.frame,
                                         s[drone_key(k, "rtl_alt_m")], s)}
        self.deconf = self.monitor.evaluate(
            tracks, self.intents, {k for k, v in snaps.items() if not v.armed}, now,
            mission_state=ctx.state, gcs_commanded={k: v[0] for k, v in self.expected.items()},
            hovering=hovering, lost=lost, batt={k: v.batt_pct for k, v in snaps.items()})
        for event in self.deconf.events:
            self.event(event)
            self.session.conflict({"message": event.message, **event.data})

        self.scout, actions, intent, events = scout_step(
            self.scout, snaps[sid], permissions_for(self.deconf, sid), ctx.state,
            self.scout.phase == ScoutPhase.ON_PAD, results.get(sid, ()), s, now,
            health=health[sid], landing=self.landing.phase_of(sid, now),
            mission_done=self.mission_done(snaps[sid]))
        for event in events:
            self.event(event)
        self.intents = {sid: intent}
        if ctx.state == S.RUNNING:
            more, intents = self.delivery.step(now, snaps, tracks, self.deconf, results, ctx, health, commandable)
            actions.extend(more)
            self.intents.update(intents)
        if ctx.state != S.EMERGENCY:
            self.landing, land_actions, requests = landing_step(
                self.landing, snaps, self.homes, self.frame, self.deconf, eligible, s, now)
            self.intents.update({k: v for k, v in requests.items() if k not in self.override})
            landing_ids = {a.drone_id for a in land_actions}
            actions = [a for a in actions if a.drone_id not in landing_ids] + land_actions
            self.executor.submit(a for a in actions if a.drone_id in eligible and
                                 (a.drone_id not in self.failsafe or a.kind == "LAND"))
        if now - self.last_track >= 0.5:
            self.last_track = now
            for k, snap in snaps.items():
                self.session.track(k, snap, self.scout.phase.value if k == sid else ctx.state.value)
