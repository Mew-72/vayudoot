"""Mission lifecycle, operator inbox and publication of immutable dashboard snapshots.

Only the control thread changes mission state. Preparation workers return snapshots
through a queue and an executor handles per-vehicle requests outside the tick.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
import uuid
from collections import defaultdict, deque
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass, field, replace
from datetime import datetime
from typing import Callable

from gcs import diagnostics, preflight
from gcs.delivery_api import NullDeliveryManager, PassThroughConfirm
from gcs.executor import ActionExecutor
from gcs.mission_run import MissionRun, classify_mode_change
from gcs.scout import ScoutPhase
from gcs.board_view import EmptyBoard
from gcs.events import Event
from gcs.mission_file import MissionFileError, parse_mission_file
from gcs.planner import CameraSpec, PlanError, build_plan, plan_to_dict
from gcs.published import MissionCtx, MissionState, PublishedState  # noqa: F401  (re-exported for §13 imports)
from gcs.session_log import SessionLog
from gcs.settings import SettingsLocked, SettingsStore
from gcs.vehicle import LinkStatus

log = logging.getLogger("gcs.orchestrator")

TRAIL_LEN = 120
TRAIL_PERIOD_S = 1.0
OP_TIMEOUT_S = 3.0
RECENT = 50
HEALTH_BY_LINK = {LinkStatus.OK: "ok", LinkStatus.STALE: "stale"}   # anything else -> "lost"

S = MissionState
ALLOWED_ACTIONS: dict[MissionState, frozenset] = {
    S.IDLE: frozenset({"load", "settings"}),
    S.LOADED: frozenset({"load", "settings", "prepare"}),
    S.PREPARING: frozenset(),
    S.READY: frozenset({"load", "settings", "prepare", "start"}),
    S.COUNTDOWN: frozenset({"abort", "recall"}),
    S.RUNNING: frozenset({"abort", "recall"}),
    S.RECALLING: frozenset({"abort"}),
    S.EMERGENCY: frozenset(),
    S.COMPLETE: frozenset({"load"}),
}
# operator API name -> mission_step command (update_settings, load/save preset are all "settings")
COMMAND_OF = {"load_mission": "load", "update_settings": "settings", "load_preset": "settings",
              "save_preset": "settings", "prepare": "prepare", "start": "start", "abort": "abort", "recall": "recall"}


@dataclass(frozen=True)
class OpResult:
    ok: bool
    code: int
    message: str
    data: dict = field(default_factory=dict)


@dataclass(frozen=True)
class MissionInputs:
    now: float
    command: str | None = None          # "load"|"settings"|"prepare"|"start"|"abort"|"recall"|None
    load_ok: bool = False
    settings_changed: bool = False      # settings command: True for update/preset load, False for preset save
    prepare_done: bool | None = None
    prepare_ok: bool = False
    settings_ok: bool = False
    plan_ok: bool = False
    start_precheck_ok: bool = False
    all_down: bool = False
    scout_finished: bool = False
    work_remaining: bool = False
    internal_error: bool = False
    countdown_s: float = 5.0
    settings_hash: str | None = None
    time_limit_s: float = 1800.0
    recall_reserve_s: float = 180.0


def mission_step(ctx: MissionCtx, inp: MissionInputs) -> tuple[MissionCtx, list[str], list[Event]]:
    """Pure mission state machine. A tick without an operator command advances automatic transitions.
    Commands not allowed in the current state leave it unchanged (the operator API rejects them first)."""
    st, cmd = ctx.state, inp.command
    if cmd is not None and cmd not in ALLOWED_ACTIONS[st]:
        return ctx, [], []
    if cmd == "load":
        if not inp.load_ok:
            return ctx, [], [Event("WARNING", "mission", "mission file rejected; state unchanged")]
        intents = ["UNLOCK"] if st == S.COMPLETE else []
        new = MissionCtx(state=S.LOADED, since=inp.now)
        return new, intents, [Event("INFO", "mission", f"{st.value} -> LOADED (mission file loaded)")]
    if cmd == "settings":
        if st in (S.LOADED, S.READY) and inp.settings_changed:
            new = replace(ctx, state=S.LOADED, since=inp.now if st != S.LOADED else ctx.since, settings_hash=None)
            ev = [Event("INFO", "mission", "READY -> LOADED (settings changed, re-planned)")] if st == S.READY else []
            return new, [], ev
        return ctx, [], []

    def transition(target, *actions, reason=None, level="INFO", **changes):
        new = replace(ctx, state=target, since=inp.now, reason=reason, **changes)
        message = f"{st.value} -> {target.value}" + (f" ({reason})" if reason else "")
        return new, list(actions), [Event(level, "mission", message, {"state": target.value})]

    if cmd == "prepare" and inp.settings_ok and inp.plan_ok:
        return transition(S.PREPARING, settings_hash=None)
    if st == S.PREPARING and inp.prepare_done:
        if inp.prepare_ok:
            return transition(S.READY, settings_hash=inp.settings_hash)
        return transition(S.LOADED, reason="preparation failed", level="WARNING")
    if cmd == "start" and inp.start_precheck_ok:
        return transition(S.COUNTDOWN, "LOCK", countdown_end=inp.now + inp.countdown_s)
    if st == S.COUNTDOWN:
        if cmd in ("abort", "recall") or inp.internal_error:
            return transition(S.READY, "UNLOCK", reason=cmd or "countdown cancelled", countdown_end=None)
        if ctx.countdown_end is not None and inp.now >= ctx.countdown_end:
            return transition(S.RUNNING, "LAUNCH_SCOUT", start_t=inp.now, countdown_end=None)
    if cmd == "abort":
        return transition(S.EMERGENCY, "LAND_ALL", reason="abort", level="CRITICAL")
    if st == S.RUNNING:
        if inp.internal_error:
            return transition(S.RECALLING, "RTL_ALL", reason="gcs_internal_error", level="CRITICAL")
        if cmd == "recall":
            return transition(S.RECALLING, "RTL_ALL", reason="recall")
        if ctx.start_t is not None and inp.now - ctx.start_t >= inp.time_limit_s - inp.recall_reserve_s:
            return transition(S.RECALLING, "RTL_ALL", reason="time")
        if inp.all_down and inp.scout_finished and not inp.work_remaining:
            return transition(S.COMPLETE)
    if st in (S.RECALLING, S.EMERGENCY) and inp.all_down:
        return transition(S.COMPLETE, reason=ctx.reason)
    return ctx, [], []


def link_health(status: LinkStatus) -> str:
    return HEALTH_BY_LINK.get(status, "lost")


def _wall() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


class Orchestrator:
    def __init__(self, cfg, fleet, store: SettingsStore | None = None, board=None, session: SessionLog | None = None,
                 *, executor=None, confirm_hook=None, delivery_factory=NullDeliveryManager.factory,
                 clock: Callable[[], float] = time.monotonic, tick_hz: float = 5.0,
                 session_factory: Callable[[], SessionLog] | None = None):
        self.cfg, self.fleet = cfg, fleet
        self.store = store if store is not None else SettingsStore(cfg)
        self.board = board if board is not None else EmptyBoard()
        self.session = session
        self._session_factory = session_factory or (lambda: SessionLog(cfg.resolve(cfg.gcs.session_root)))
        self._expected = queue.SimpleQueue()
        self.executor = executor or ActionExecutor(fleet, self._commanded, clock)
        if isinstance(executor, ActionExecutor):
            previous_callback = executor.on_commanded_mode

            def notify(did, mode, when):
                self._commanded(did, mode, when)
                previous_callback(did, mode, when)

            executor.on_commanded_mode = notify
        self.confirm_hook = confirm_hook or PassThroughConfirm()
        self.delivery_factory = delivery_factory
        self.run: MissionRun | None = None
        self._prepare_progress = queue.SimpleQueue()
        self._preparing = None
        self._prepare_thread = None
        self._clock = clock
        self._period = 1.0 / tick_hz
        self._inbox: queue.Queue = queue.Queue()
        self._handlers: dict[str, Callable[..., OpResult]] = {
            "prepare": self._op_prepare, "start": self._op_start,
            "abort": lambda: self._interrupt("abort"), "recall": lambda: self._interrupt("recall"),
            "diagnostics": self._op_diagnostics, "placement": self._op_placement,
            "load_mission": self._op_load, "update_settings": self._op_update_settings,
            "load_preset": self._op_load_preset, "save_preset": self._op_save_preset}
        self._ctx = MissionCtx(state=MissionState.IDLE, since=clock())
        self._trails: dict[str, list] = {d.id: [] for d in cfg.drones}
        self._trail_t: dict[str, float] = {}
        self.cam = CameraSpec.from_config(cfg.camera)
        self.scout_id = next(d.id for d in cfg.drones if d.role == "scout")
        self._checklists, self._placement = {}, {}
        self.mission_file = None
        self.plan = None
        self.plan_error: dict | None = None
        self._op_log: deque = deque(maxlen=RECENT)
        self._events: deque = deque(maxlen=RECENT)
        self._unsaved_ops: list[dict] = []          # operator entries before the first session exists
        self._current_op_id: str | None = None
        self._pub = PublishedState(t=self._ctx.since, wall=_wall(), mission=self._ctx,
                                   allowed_actions=self._allowed(), settings=self.store.current())
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._errors = 0

    # ------------------------------------------------------------------ thread
    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="control")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._prepare_thread:
            self._prepare_thread.join()
        self.executor.close()

    def _run(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            self.tick()
            self._stop.wait(max(0.0, self._period - (time.monotonic() - t0)))

    # ------------------------------------------------------------------ operator inbox
    def submit(self, op: str, args: dict | None = None, op_id: str | None = None) -> Future:
        """Queue an operator command for the control thread; the Future resolves to an OpResult."""
        fut: Future = Future()
        self._inbox.put((op, dict(args or {}), fut, op_id or uuid.uuid4().hex[:12]))
        return fut

    def call(self, op: str, args: dict | None = None, timeout: float = OP_TIMEOUT_S) -> OpResult:
        op_id = uuid.uuid4().hex[:12]
        fut = self.submit(op, args, op_id)
        try:
            return fut.result(timeout=timeout)
        except FutureTimeout:
            return OpResult(True, 202, "pending", {"pending": True, "op_id": op_id})

    def _drain_inbox(self) -> None:
        while True:
            try:
                op, args, fut, op_id = self._inbox.get_nowait()
            except queue.Empty:
                return
            handler = self._handlers.get(op)
            self._current_op_id = op_id
            try:
                res = handler(**args) if handler else OpResult(False, 400, f"unknown operation {op!r}")
            except Exception as e:                     # never let an operator command kill the loop
                log.exception("operator command %s failed", op)
                res = OpResult(False, 500, f"{type(e).__name__}: {e}")
                if handler:
                    self._log_op(op, res, {})
            finally:
                self._current_op_id = None
            fut.set_result(res)

    # operator API (any thread)
    def load_mission(self, filename: str, data: bytes) -> OpResult:
        return self.call("load_mission", {"filename": filename, "data": data})

    def update_settings(self, changes: dict) -> OpResult:
        return self.call("update_settings", {"changes": changes})

    def load_preset(self, name: str) -> OpResult:
        return self.call("load_preset", {"name": name})

    def save_preset(self, name: str) -> OpResult:
        return self.call("save_preset", {"name": name})

    # ------------------------------------------------------------------ operator handlers (control thread)
    def _allowed(self) -> tuple[str, ...]:
        return tuple(sorted(ALLOWED_ACTIONS[self._ctx.state]))

    def _gate(self, op: str, args_summary: dict) -> OpResult | None:
        cmd = COMMAND_OF[op]
        if cmd in ALLOWED_ACTIONS[self._ctx.state]:
            return None
        res = OpResult(False, 409, f"{cmd} not allowed in {self._ctx.state.value}",
                       {"error": "WRONG_STATE", "detail": f"{cmd} not allowed in {self._ctx.state.value}"})
        self._log_op(op, res, args_summary)
        return res

    def _event(self, ev: Event) -> None:
        rec = ev.to_dict(_wall())
        self._events.append(rec)
        getattr(log, ev.level.lower() if ev.level != "CRITICAL" else "critical")("%s: %s", ev.source, ev.message)
        if self.session is not None:
            self.session.event(ev.level, ev.source, ev.message, **ev.data)

    def _log_op(self, action: str, res: OpResult, args_summary: dict) -> None:
        rec = {"t_wall": _wall(), "action": action, "ok": res.ok, "code": res.code, "message": res.message,
               "args": args_summary, "op_id": self._current_op_id}
        self._op_log.append(rec)
        log.info("operator %s -> %d %s", action, res.code, res.message)
        if self.session is not None:
            self.session.operator(action, res.ok, res.code, res.message, args_summary, op_id=rec["op_id"],
                                  t_wall=rec["t_wall"])
        else:
            self._unsaved_ops.append(rec)

    def _step(self, inp: MissionInputs) -> None:
        prev = self._ctx.state
        ctx, intents, events = mission_step(self._ctx, inp)
        self._ctx = ctx
        for it in intents:
            if it == "UNLOCK":
                self.store.unlock()
            elif it == "LOCK":
                self.store.lock()
        for ev in events:
            self._event(ev)
        if ctx.state != prev:
            log.info("mission %s -> %s", prev.value, ctx.state.value)

    def _replan(self, homes=None) -> None:
        if self.mission_file is None:
            self.plan, self.plan_error = None, None
            return
        try:
            self.plan = build_plan(self.mission_file, self.store.current(), self.cam, homes, scout_id=self.scout_id)
            self.plan_error = None
        except PlanError as e:
            self.plan = None
            self.plan_error = {"code": e.code, "message": e.detail}
            self._event(Event("WARNING", "planner", f"plan failed: {e.code}: {e.detail}"))

    def _mission_doc(self) -> dict:
        mf = self.mission_file
        return {"name": mf.name, "format": mf.source_format, "area_m2": mf.area_m2, "warnings": list(mf.warnings),
                "boundary": [list(p) for p in mf.boundary_ll], "home": list(mf.home_ll) if mf.home_ll else None}

    def _plan_doc(self) -> dict:
        doc = plan_to_dict(self.plan)
        if doc is None:
            doc = {"boundary": [list(p) for p in self.mission_file.boundary_ll], "error": self.plan_error}
        return doc

    def _write_mission_json(self) -> None:
        if self.session is not None and self.mission_file is not None:
            self.session.write_json("mission.json", {"file": self._mission_doc(), "plan": self._plan_doc(),
                                                     "settings": self.store.current()})

    def _update_diagnostics(self, snaps, *, requested=False):
        checks, pad = diagnostics.evaluate(self.cfg, snaps, self.plan, self.store.current())
        pad["run_id"] = self._current_op_id if requested else self._placement["run_id"]
        pad["confirmed"] = False if requested else self._placement["confirmed"]
        self._placement = pad
        if requested or diagnostics.statuses(checks) != diagnostics.statuses(self._checklists):
            report = diagnostics.summary(checks)
            self.session.event("INFO" if report["status"] == "pass" else "WARNING", "diagnostics",
                               f"Preflight {report['status']}", op_id=self._current_op_id,
                               mission=self.mission_file.name, settings_hash=self.plan.settings_hash,
                               placement=pad, summary=report, checklists={k: v.to_dict() for k, v in checks.items()})
        self._checklists = checks

    def _op_placement(self, run_id: str, confirmed: bool) -> OpResult:
        if not self._placement or run_id != self._placement["run_id"] or self._ctx.state not in (S.LOADED, S.READY):
            res = OpResult(False, 409, "Diagnostics changed. Review the current placement.")
        else:
            self._placement = dict(self._placement, confirmed=confirmed)
            res = OpResult(True, 200, "Physical placement confirmed" if confirmed else "Placement confirmation cleared")
        self._log_op("placement", res, {"run_id": run_id, "confirmed": confirmed})
        return res

    def _op_diagnostics(self) -> OpResult:
        if self._ctx.state not in (S.LOADED, S.READY):
            res = OpResult(False, 409, "Load a mission before running diagnostics", {"error": "WRONG_STATE"})
        elif self.plan is None or not self.plan.validation.ok or not self.store.report().ok:
            res = OpResult(False, 409, "Resolve mission plan and settings errors first", {"error": "INVALID_PLAN"})
        else:
            self._checklists, self._placement = {}, {}
            self._update_diagnostics(self.fleet.snapshots(), requested=True)
            report = diagnostics.summary(self._checklists)
            res = OpResult(True, 200, f"Preflight diagnostics {report['status']}", {"diagnostics": report})
        self._log_op("diagnostics", res, {})
        return res

    def _op_load(self, filename: str, data: bytes) -> OpResult:
        args = {"filename": filename, "bytes": len(data)}
        gated = self._gate("load_mission", args)
        if gated:
            return gated
        now = self._clock()
        prev = self._ctx.state
        try:
            mf = parse_mission_file(filename, data)
        except MissionFileError as e:
            self._step(MissionInputs(now=now, command="load", load_ok=False))
            res = OpResult(False, 400, f"{e.code}: {e.detail}", {"error": e.code, "detail": e.detail})
            self._log_op("load_mission", res, args)
            return res
        # Route the load event to the new session, including after COMPLETE.
        if prev in (S.IDLE, S.COMPLETE):
            self._new_session(now)
        self._step(MissionInputs(now=now, command="load", load_ok=True))
        self._checklists, self._placement = {}, {}
        if self.run:
            for did in self.run.override:
                self.executor.set_commandable(did, True)
            self.run = None
        self.mission_file = mf
        self._replan()
        self._write_mission_json()
        for w in mf.warnings:
            self._event(Event("WARNING", "mission_file", w))
        res = OpResult(True, 200, f"loaded {mf.name} ({mf.area_m2 / 10_000:.2f} ha)",
                       {"mission": self._mission_doc(), "plan": self._plan_doc()})
        self._log_op("load_mission", res, args)
        return res

    def _new_session(self, now: float) -> None:
        if self.session is not None:
            self.session.close()
        self.session = self._session_factory()
        for rec in self._unsaved_ops:
            self.session.operator(rec["action"], rec["ok"], rec["code"], rec["message"], rec["args"],
                                  op_id=rec["op_id"], t_wall=rec["t_wall"])
        self._unsaved_ops.clear()
        self.board.reset(now)
        self._event(Event("INFO", "session", f"session folder {self.session.path}"))

    def _settings_result(self, op: str, args: dict, fn, changed: bool, ok_code: int = 200) -> OpResult:
        gated = self._gate(op, args)
        if gated:
            return gated
        before = self.store.current()
        try:
            rep = fn()
        except SettingsLocked as e:
            res = OpResult(False, 409, str(e), {"error": "SETTINGS_LOCKED", "detail": str(e)})
        except KeyError as e:
            res = OpResult(False, 404, f"unknown preset {e.args[0]!r}", {"error": "NOT_FOUND",
                                                                        "detail": f"unknown preset {e.args[0]!r}"})
        except ValueError as e:
            res = OpResult(False, 400, str(e), {"error": "BAD_REQUEST", "detail": str(e)})
        else:
            if rep is not None and rep.field_errors:
                res = OpResult(False, 400, "invalid settings", {"error": "INVALID_SETTINGS",
                                                                "detail": "; ".join(e.message for e in rep.field_errors),
                                                                "validation": rep.to_dict()})
            else:
                if changed and before != self.store.current():
                    self._checklists, self._placement = {}, {}
                if changed:
                    self._step(MissionInputs(now=self._clock(), command="settings", settings_changed=True))
                    self._replan()
                    self._write_mission_json()
                else:
                    self._step(MissionInputs(now=self._clock(), command="settings", settings_changed=False))
                report = rep if rep is not None else self.store.report()
                data = {"values": self.store.current(), "validation": report.to_dict()}
                if self.plan is not None or self.plan_error is not None:
                    data["plan"] = self._plan_doc()
                res = OpResult(True, ok_code, "settings applied" if changed else "preset saved", data)
        self._log_op(op, res, args)
        return res

    def _op_update_settings(self, changes: dict) -> OpResult:
        return self._settings_result("update_settings", {"changes": changes}, lambda: self.store.update(changes), True)

    def _op_load_preset(self, name: str) -> OpResult:
        return self._settings_result("load_preset", {"name": name}, lambda: self.store.load_preset(name), True)

    def _op_save_preset(self, name: str) -> OpResult:
        def save():
            self.store.save_preset(name)
            return None
        return self._settings_result("save_preset", {"name": name}, save, False, ok_code=201)

    def prepare(self):
        return self.call("prepare")

    def start_mission(self):
        return self.call("start", {"confirm": True})

    def abort(self):
        return self.call("abort")

    def recall(self):
        return self.call("recall")

    def _reply(self, op, message, code=202, **data):
        data["state"] = self._ctx.state.value
        if code >= 400:
            data["detail"] = message
        res = OpResult(code < 400, code, message, data)
        self._log_op(op, res, {})
        return res

    def _op_prepare(self):
        if gated := self._gate("prepare", {}):
            return gated
        snaps = self.fleet.snapshots()
        self._checklists, self._placement = {}, {}
        self._replan({k: v.home for k, v in snaps.items()})
        self._write_mission_json()
        settings = self.store.current()
        errors = [{"code": e.rule, "message": e.message} for e in self.store.report().errors]
        if self.plan_error:
            errors.append(self.plan_error)
        else:
            errors.extend(self._plan_doc()["validation"]["errors"])
        if not errors:
            # Do not start writes on any link if another drone has missing or stale
            # telemetry. The companion check follows stream configuration in Prepare.
            checks, _ = diagnostics.evaluate(self.cfg, snaps, self.plan, settings)
            errors = [{"code": "TELEMETRY", "message": f"{did}: {i.label} ({i.detail})"}
                      for did, c in checks.items() for i in c.items
                      if i.status == "fail" and i.id != "companion"]
        if errors:
            self._step(MissionInputs(self._clock(), command="settings", settings_changed=True))
            return self._reply("prepare", "; ".join(e["message"] for e in errors), 409,
                               error=errors[0]["code"], errors=errors)

        # Capture a single plan. Progress crosses to the control thread via the queue.
        plan = self.plan
        done = Future()

        def prepare_worker():
            try:
                done.set_result(preflight.prepare_fleet(
                    self.fleet, self.cfg, settings, plan,
                    on_progress=lambda k, c: self._prepare_progress.put((k, c))))
            except Exception as exc:
                done.set_exception(exc)

        self._prepare_progress = queue.SimpleQueue()
        self._prepare_thread = threading.Thread(target=prepare_worker, name="fleet-prepare", daemon=True)
        self._prepare_thread.start()
        self._preparing = done
        self._step(MissionInputs(self._clock(), command="prepare", settings_ok=True, plan_ok=True))
        return self._reply("prepare", "Preparation started")

    def _poll_prepare(self, now):
        if self._preparing is None:
            return
        checks = self._checklists.copy()
        while not self._prepare_progress.empty():
            did, checklist = self._prepare_progress.get_nowait()
            checks[did] = checklist
        self._checklists = checks
        if not self._preparing.done():
            return
        try:
            self._checklists, before = self._preparing.result()
        except Exception as exc:
            self._event(Event("ERROR", "prepare", str(exc)))
            self._checklists, before = {}, {}
        self._preparing = None
        self.session.write_json("checklist.json", {k: c.to_dict() for k, c in self._checklists.items()})
        self.session.write_json("params_before.json", before)
        ok = all(d.id in self._checklists and self._checklists[d.id].passed
                 and d.id in self.plan.homes_ll for d in self.cfg.drones)
        self._step(MissionInputs(now, prepare_done=True, prepare_ok=ok, settings_hash=self.plan.settings_hash))

    def _start_errors(self, snaps):
        if not self.plan or self._ctx.settings_hash != self.store.snapshot_hash():
            return ["Plan or settings changed. Prepare again."]
        checks, _ = diagnostics.evaluate(self.cfg, snaps, self.plan, self.store.current())
        errors = [f"{k}: {i.label} ({i.detail})" for k, c in checks.items() for i in c.items if i.status == "fail"]
        for did, home in self.plan.homes_ll.items():
            if did in snaps and snaps[did].home and tuple(snaps[did].home[:2]) != home:
                errors.append(f"{did}: home changed. Prepare again.")
        return errors

    def _op_start(self, confirm=False):
        if gated := self._gate("start", {}):
            return gated
        if confirm is not True:
            return self._reply("start", "Confirm start first", 400, error="CONFIRM_REQUIRED")
        errors = self._start_errors(self.fleet.snapshots())
        if errors:
            return self._reply("start", "; ".join(errors), 409, error="PRECHECK_FAILED", errors=errors)
        settings = self.store.current()
        self._step(MissionInputs(self._clock(), command="start", start_precheck_ok=True,
                                 countdown_s=settings["start_countdown_s"]))
        self.session.write_json("settings_locked.json", settings)
        return self._reply("start", "Countdown started")

    def _interrupt(self, cmd):
        if gated := self._gate(cmd, {}):
            return gated
        self._step(MissionInputs(self._clock(), command=cmd))
        return self._reply(cmd, f"{cmd} accepted")

    def _commanded(self, did, mode, when):
        self._expected.put((did, mode, when))

    def _advance(self, now, snaps, health, commandable):
        if self._ctx.state == S.PREPARING:
            self._poll_prepare(now)
            return
        if self._ctx.state == S.COUNTDOWN:
            errors = self._start_errors(snaps)
            if errors:
                self._event(Event("WARNING", "start", "; ".join(errors)))
                self._step(MissionInputs(now, command="abort"))
                return
            if now < self._ctx.countdown_end:
                return
            delivery = self.delivery_factory(self.cfg, self.board, self.plan, self.store.current(),
                                             self.confirm_hook, self.session, self._clock)
            self.run = MissionRun(self.plan, snaps, self.executor, self.board, delivery, self._event, self.session)
            self._step(MissionInputs(now))
        run = self.run
        if run is None:
            return
        if self._ctx.state == S.COMPLETE:
            for did in run.override:
                health[did], commandable[did] = "override", False
            return
        results = defaultdict(list)
        for r in self.executor.drain_results():
            results[r.drone_id].append(r)
            if not r.ok:
                self._event(Event("WARNING" if r.detail in ("preempted", "flushed", "superseded") else "ERROR",
                                  r.drone_id, f"{r.kind}: {r.detail}"))
        while not self._expected.empty():
            did, mode, when = self._expected.get_nowait()
            run.expected[did] = (mode, when)
        run.observe(snaps, health, commandable, now)
        self._step(MissionInputs(
            now, all_down=run.all_down(snaps), scout_finished=run.scout.phase in (ScoutPhase.OUT, ScoutPhase.LANDED),
            work_remaining=(self._ctx.state == S.RUNNING and
                            self.board.work_remaining(run.delivery.capable_ids())),
            time_limit_s=run.settings["time_limit_s"], recall_reserve_s=run.settings["recall_reserve_s"]))
        if self._ctx.state == S.COMPLETE:
            self.board.finalize("mission ended", now)
            for did, snap in snaps.items():
                self.session.track(did, snap, "COMPLETE")
            self.session.write_json("summary.json", {"status": "COMPLETE", "reason": self._ctx.reason,
                                                     "duration_s": now - self._ctx.start_t,
                                                     "unaccounted": sorted(run.unaccounted), "board": self.board.stats()})
            return
        if self._ctx.state in (S.RECALLING, S.EMERGENCY):
            self._ctx = run.fleet_action(self._ctx, snaps, commandable)
        run.advance(self._ctx, snaps, results, health, commandable, now)

    # ------------------------------------------------------------------ tick
    def tick(self, now: float | None = None) -> None:
        now = self._clock() if now is None else now
        try:
            self._drain_inbox()
            snaps = self.fleet.snapshots()
            if self._placement and self._ctx.state in (S.LOADED, S.READY):
                try:
                    self._update_diagnostics(snaps)
                except Exception:
                    log.exception("diagnostics unavailable")
                    self._checklists, self._placement = {}, {}
            for did, s in snaps.items():
                if s.lat is None:
                    continue
                if now - self._trail_t.get(did, -1e9) >= TRAIL_PERIOD_S:
                    trail = self._trails.setdefault(did, [])
                    trail.append((s.lat, s.lon))
                    del trail[:-TRAIL_LEN]
                    self._trail_t[did] = now
            health = {did: link_health(s.link_status) for did, s in snaps.items()}
            commandable = {did: s.link_status != LinkStatus.SYSID_MISMATCH for did, s in snaps.items()}
            self._advance(now, snaps, health, commandable)
            run = self.run
            self._pub = PublishedState(
                scout=run.scout if run else None, deconf=run.deconf if run else None,
                delivery=run.delivery.states() if run else {}, deliveries=run.delivery.deliveries() if run else (),
                progress={"unaccounted": sorted(run.unaccounted)} if run else {},
                t=now, wall=_wall(), mission=self._ctx, mission_file=self.mission_file, snaps=snaps,
                plan=self.plan, plan_error=self.plan_error, health=health, commandable=commandable,
                trails={did: tuple(tr) for did, tr in self._trails.items()},
                operator_log=tuple(self._op_log), events=tuple(self._events),
                settings_locked=self.store.locked, allowed_actions=self._allowed(),
                settings=self.store.current(), session_dir=self.session.path if self.session else None,
                checklists=self._checklists, placement=self._placement, board_stats=self.board.stats())
            self._errors = 0
        except Exception:
            self._errors += 1
            log.exception("control tick failed (%d in a row)", self._errors)
            if self._errors == 3 and self._ctx.state in (S.RUNNING, S.COUNTDOWN):
                self._step(MissionInputs(now, internal_error=True))
            if self.run and self._ctx.state in (S.RECALLING, S.EMERGENCY):
                try:
                    self._ctx = self.run.fleet_action(self._ctx, self.run.previous, self._pub.commandable)
                except Exception:
                    log.exception("Could not dispatch emergency requests")

    def published(self) -> PublishedState:
        return self._pub


__all__ = ["Orchestrator", "OpResult", "MissionCtx", "MissionState", "PublishedState", "MissionInputs",
           "mission_step", "classify_mode_change", "ALLOWED_ACTIONS", "link_health"]
