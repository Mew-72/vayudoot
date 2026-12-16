"""Actions and the ActionExecutor (design section 8 + review fix #1).

Pure decision code returns Actions; the executor is the only code that turns them into MAVLink commands.
One priority queue and (with threads=True) one worker thread per drone:

- Lowest priority value first, FIFO within a priority. GOTO/HOLD coalesce: a newer one replaces the queued one
  (the replaced one gets ActionResult(ok=False, detail="superseded")).
- A priority-0 action (RTL/LAND) flushes every queued action of priority >= 1 for that drone ("flushed") and
  replaces a queued priority-0 action ("superseded"). It sets the drone's `preempt` flag: an in-flight LAUNCH
  stops between its steps and an in-flight RTL between its retries ("preempted"). SERVO_CYCLE is never
  preempted: a released kit is always followed by the hold PWM and the result is always reported.
- set_commandable(id, False) clears the queue ("not commandable"), stops further launch/mission steps and
  mode retries, and rejects later submits with a result.
- Every submitted action yields exactly one ActionResult (drain_results on the control thread).
- SERVO_CYCLE drop_ids are remembered; a second cycle with the same drop_id is rejected ("duplicate drop_id"),
  the second layer of the once-per-kit guarantee.
- HOLD sets GUIDED first when the drone is not in GUIDED (review fix #1), telling on_commanded_mode, so the
  override detector sees an expected mode change.
on_commanded_mode(drone_id, mode, t) is called before every mode command.
"""
from __future__ import annotations

import itertools
import logging
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Callable, Iterable

log = logging.getLogger("gcs.executor")

# Lower runs first; a priority-0 action flushes the drone's queue.
PRIORITY = {"LAND": 0, "RTL": 0, "LAUNCH": 1, "SET_MODE": 1, "SERVO_CYCLE": 1, "MISSION_START": 1,
            "CHANGE_SPEED": 2, "GOTO": 3, "HOLD": 3}
COALESCE = frozenset({"GOTO", "HOLD"})
MODE_ATTEMPTS = 5
MODE_ATTEMPT_S = 2.0
SERVO_TRIES = 3


@dataclass(frozen=True)
class Action:
    drone_id: str
    kind: str
    args: dict
    action_id: str
    priority: int


@dataclass(frozen=True)
class ActionResult:
    action_id: str
    drone_id: str
    kind: str
    ok: bool
    detail: str
    t: float
    data: dict = field(default_factory=dict)


def make_action(drone_id: str, kind: str, **args) -> Action:
    if kind not in PRIORITY:
        raise ValueError(f"unknown action kind {kind!r}")
    return Action(drone_id=drone_id, kind=kind, args=dict(args), action_id=uuid.uuid4().hex,
                  priority=PRIORITY[kind])


def _sent(r) -> bool:
    """A CommandResult whose COMMAND_LONG was written to the link (acked or not)."""
    return r.result is not None or r.detail == "no COMMAND_ACK"


class _DroneQ:
    def __init__(self):
        self.items: list[tuple[int, int, Action]] = []      # (priority, seq, action)
        self.cond = threading.Condition()
        self.preempt = threading.Event()
        self.commandable = True
        self.busy = False
        self.thread: threading.Thread | None = None


class ActionExecutor:
    def __init__(self, fleet, on_commanded_mode: Callable[[str, str, float], None] | None = None,
                 clock: Callable[[], float] = time.monotonic, threads: bool = True,
                 sleep: Callable[[float], None] = time.sleep):
        self.fleet = fleet
        self.on_commanded_mode = on_commanded_mode or (lambda d, m, t: None)
        self._clock = clock
        self._threads = threads
        self._sleep = sleep
        self._seq = itertools.count()
        self._qs: dict[str, _DroneQ] = {}
        self._qs_lock = threading.Lock()
        self._results: list[ActionResult] = []
        self._res_lock = threading.Lock()
        self._drop_ids: set[str] = set()
        self._drop_lock = threading.Lock()
        self._stop = threading.Event()

    # ------------------------------------------------------------------ queue plumbing
    def _q(self, drone_id: str) -> _DroneQ:
        with self._qs_lock:
            q = self._qs.get(drone_id)
            if q is None:
                q = self._qs[drone_id] = _DroneQ()
                if self._threads and not self._stop.is_set():
                    q.thread = threading.Thread(target=self._worker, args=(drone_id, q), daemon=True,
                                                name=f"exec-{drone_id}")
                    q.thread.start()
            return q

    def _result(self, a: Action, ok: bool, detail: str, data: dict | None = None) -> ActionResult:
        r = ActionResult(a.action_id, a.drone_id, a.kind, ok, detail, self._clock(), dict(data or {}))
        with self._res_lock:
            self._results.append(r)
        if not ok and detail not in ("superseded", "flushed", "preempted"):
            log.error("%s %s failed: %s", a.drone_id, a.kind, detail)
        return r

    def submit(self, actions: Iterable[Action]) -> None:
        for a in actions:
            q = self._q(a.drone_id)
            with q.cond:
                if not q.commandable or self._stop.is_set():
                    self._result(a, False, "not commandable")
                    log.warning("%s: %s dropped, drone not commandable", a.drone_id, a.kind)
                    continue
                keep = []
                for item in q.items:
                    old = item[2]
                    if a.kind in COALESCE and old.kind in COALESCE:
                        self._result(old, False, "superseded")
                    elif a.priority == 0 and old.priority == 0:
                        self._result(old, False, "superseded")
                    elif a.priority == 0 and old.priority >= 1:
                        self._result(old, False, "flushed")
                    else:
                        keep.append(item)
                keep.append((a.priority, next(self._seq), a))
                keep.sort(key=lambda it: (it[0], it[1]))
                q.items = keep
                if a.priority == 0:
                    q.preempt.set()
                q.cond.notify_all()

    def drain_results(self) -> list[ActionResult]:
        with self._res_lock:
            out, self._results = self._results, []
        return out

    def set_commandable(self, drone_id: str, allowed: bool) -> None:
        q = self._q(drone_id)
        with q.cond:
            q.commandable = bool(allowed)
            if not allowed:
                q.preempt.set()
                for _, _, a in q.items:
                    self._result(a, False, "not commandable")
                q.items = []
                q.cond.notify_all()

    def commandable(self, drone_id: str) -> bool:
        return self._q(drone_id).commandable

    def pending(self, drone_id: str) -> int:
        """Queued + in-flight actions for a drone (tests, completion checks)."""
        q = self._q(drone_id)
        with q.cond:
            return len(q.items) + (1 if q.busy else 0)

    def _pop(self, q: _DroneQ) -> Action | None:
        with q.cond:
            if not q.items or self._stop.is_set():
                return None
            _, _, a = q.items.pop(0)
            # An override can clear a queued RTL. Its cancellation should
            # affect only the old action, never a subsequent mission.
            q.preempt.clear()
            q.busy = True
            return a

    def process_one(self, drone_id: str) -> bool:
        """threads=False (tests): run the next queued action synchronously; False if the queue is empty."""
        q = self._q(drone_id)
        a = self._pop(q)
        if a is None:
            return False
        self._run(a, q)
        return True

    def _worker(self, drone_id: str, q: _DroneQ) -> None:
        while not self._stop.is_set():
            with q.cond:
                while not q.items and not self._stop.is_set():
                    q.cond.wait(0.5)
            if self._stop.is_set():
                return
            a = self._pop(q)
            if a is not None:
                self._run(a, q)

    def close(self) -> None:
        self._stop.set()
        with self._qs_lock:
            qs = list(self._qs.items())
        for drone_id, _ in qs:
            self.set_commandable(drone_id, False)
        for _, q in qs:
            if q.thread is not None and q.thread is not threading.current_thread():
                # The owner closes the links next. Allow bounded in-flight
                # calls to finish, including restoration of the servo hold.
                q.thread.join()

    # ------------------------------------------------------------------ execution
    def _run(self, a: Action, q: _DroneQ) -> None:
        try:
            link = self.fleet.links[a.drone_id]
            fn = getattr(self, "_do_" + a.kind.lower())
            ok, detail, data = fn(link, a, q)
        except Exception as e:                       # every action yields one result, even on bugs
            log.exception("%s %s raised", a.drone_id, a.kind)
            ok, detail, data = False, f"{type(e).__name__}: {e}", {}
        with q.cond:
            self._result(a, ok, detail, data)
            q.busy = False

    def _mode(self, link, drone_id: str, mode: str, timeout: float = 5.0) -> bool:
        self.on_commanded_mode(drone_id, mode, self._clock())
        return link.set_mode(mode, timeout=timeout)

    def _mode_retry(self, link, a: Action, q: _DroneQ, mode: str, preemptible: bool):
        for i in range(MODE_ATTEMPTS):
            if not q.commandable or (preemptible and q.preempt.is_set()):
                return False, "preempted", {"attempts": i}
            if self._mode(link, a.drone_id, mode, timeout=MODE_ATTEMPT_S):
                return True, "", {"attempts": i + 1}
        return False, f"{mode} not confirmed after {MODE_ATTEMPTS} attempts", {"attempts": MODE_ATTEMPTS}

    def _do_rtl(self, link, a, q):
        return self._mode_retry(link, a, q, "RTL", preemptible=True)

    def _do_land(self, link, a, q):
        return self._mode_retry(link, a, q, "LAND", preemptible=False)

    def _do_set_mode(self, link, a, q):
        mode = a.args["mode"]
        if self._mode(link, a.drone_id, mode):
            return True, "", {}
        return False, f"mode {mode} not confirmed", {}

    def _do_launch(self, link, a, q):
        alt = float(a.args["alt"])
        if not self._mode(link, a.drone_id, "GUIDED"):
            return False, "GUIDED not confirmed", {"step": "mode"}
        if q.preempt.is_set():
            return False, "preempted", {"step": "mode"}
        if not link.arm():
            return False, "arming failed", {"step": "arm"}
        if q.preempt.is_set():
            return False, "preempted", {"step": "arm"}
        r = link.takeoff(alt)
        if not r.accepted:
            return False, f"takeoff rejected: {r.detail}", {"step": "takeoff"}
        return True, "", {"step": "takeoff", "alt": alt}

    def _do_mission_start(self, link, a, q):
        if not link.set_mission_current(int(a.args.get("seq", 1))):
            return False, "MISSION_SET_CURRENT not confirmed", {}
        if q.preempt.is_set():
            return False, "preempted", {}
        if not self._mode(link, a.drone_id, "AUTO"):
            return False, "AUTO not confirmed", {}
        return True, "", {}

    def _do_change_speed(self, link, a, q):
        r = link.change_speed(float(a.args["mps"]))
        return r.accepted, r.detail, {}

    def _do_goto(self, link, a, q):
        ok = link.goto(float(a.args["lat"]), float(a.args["lon"]), float(a.args["alt"]))
        return bool(ok), "" if ok else "not sent", {}

    def _do_hold(self, link, a, q):
        snap = link.snapshot()
        if snap.lat is None:
            return False, "no position", {}
        if snap.mode != "GUIDED" and not self._mode(link, a.drone_id, "GUIDED"):
            return False, "GUIDED not confirmed", {}
        if q.preempt.is_set():
            return False, "preempted", {}
        ok = link.hold_position()
        return bool(ok), "" if ok else "not sent", {}

    def _do_servo_cycle(self, link, a, q):
        drop_id = str(a.args["drop_id"])
        with self._drop_lock:
            if drop_id in self._drop_ids:
                return False, "duplicate drop_id", {"release_sent": False, "release_acked": False,
                                                    "hold_acked": False, "t_release": None}
            self._drop_ids.add(drop_id)
        ch = int(a.args["channel"])
        release_pwm, hold_pwm = int(a.args["release_pwm"]), int(a.args["hold_pwm"])
        dwell = float(a.args.get("dwell_s", 1.0))
        release_sent = release_acked = hold_acked = False
        t_release = None
        error = None
        try:
            for _ in range(SERVO_TRIES):
                started = self._clock()
                r = link.set_servo(ch, release_pwm)
                if _sent(r) and not release_sent:
                    release_sent = True
                    t_release = started
                if r.accepted:
                    release_acked = True
                    break
            if release_sent:
                self._sleep(dwell)
        except Exception as exc:
            # Recover hold even if a release retry or the dwell failed.
            error = f"{type(exc).__name__}: {exc}"
        for _ in range(SERVO_TRIES):
            try:
                if link.set_servo(ch, hold_pwm).accepted:
                    hold_acked = True
                    break
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
        data = {"release_sent": release_sent, "release_acked": release_acked, "hold_acked": hold_acked,
                "t_release": t_release}
        if error:
            return False, error, data
        if not release_sent:
            return False, "release not sent (link down)", data
        if not release_acked:
            return False, "release not acknowledged", data
        if not hold_acked:
            return False, "hold not acknowledged", data
        return True, "", data
