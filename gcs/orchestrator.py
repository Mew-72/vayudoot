"""Orchestrator control loop (design section 13).

G1 is the minimal loop from review fix #6: control thread, operator inbox, and a tick() that refreshes
snapshots, keeps 1 Hz trails, classifies link health and publishes an immutable PublishedState. The mission
state machine, operator commands, deconfliction and delivery arrive in G2-G5 through the same tick.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable

from gcs.published import MissionCtx, MissionState, PublishedState  # noqa: F401  (re-exported for §13 imports)
from gcs.vehicle import LinkStatus

log = logging.getLogger("gcs.orchestrator")

TRAIL_LEN = 120
TRAIL_PERIOD_S = 1.0
OP_TIMEOUT_S = 3.0
HEALTH_BY_LINK = {LinkStatus.OK: "ok", LinkStatus.STALE: "stale"}   # anything else -> "lost"


@dataclass(frozen=True)
class OpResult:
    ok: bool
    code: int
    message: str
    data: dict = field(default_factory=dict)


def link_health(status: LinkStatus) -> str:
    return HEALTH_BY_LINK.get(status, "lost")


class Orchestrator:
    def __init__(self, cfg, fleet, store=None, board=None, session=None, *, executor=None,
                 clock: Callable[[], float] = time.monotonic, tick_hz: float = 5.0):
        self.cfg, self.fleet, self.store, self.board, self.session = cfg, fleet, store, board, session
        self.executor = executor
        self._clock = clock
        self._period = 1.0 / tick_hz
        self._inbox: queue.Queue = queue.Queue()
        self._handlers: dict[str, Callable[..., OpResult]] = {}
        self._ctx = MissionCtx(state=MissionState.IDLE, since=clock())
        self._trails: dict[str, list] = {d.id: [] for d in cfg.drones}
        self._trail_t: dict[str, float] = {}
        self._pub = PublishedState(t=self._ctx.since, wall=_wall(), mission=self._ctx)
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

    def _run(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            self.tick()
            self._stop.wait(max(0.0, self._period - (time.monotonic() - t0)))

    # ------------------------------------------------------------------ operator inbox
    def submit(self, op: str, args: dict | None = None) -> Future:
        """Queue an operator command for the control thread; the Future resolves to an OpResult."""
        fut: Future = Future()
        self._inbox.put((op, dict(args or {}), fut))
        return fut

    def call(self, op: str, args: dict | None = None, timeout: float = OP_TIMEOUT_S) -> OpResult:
        fut = self.submit(op, args)
        try:
            return fut.result(timeout=timeout)
        except TimeoutError:
            return OpResult(True, 202, "pending", {"pending": True})

    def _drain_inbox(self) -> None:
        while True:
            try:
                op, args, fut = self._inbox.get_nowait()
            except queue.Empty:
                return
            handler = self._handlers.get(op)
            try:
                res = handler(**args) if handler else OpResult(False, 400, f"unknown operation {op!r}")
            except Exception as e:                     # never let an operator command kill the loop
                log.exception("operator command %s failed", op)
                res = OpResult(False, 500, f"{type(e).__name__}: {e}")
            fut.set_result(res)

    # ------------------------------------------------------------------ tick
    def tick(self, now: float | None = None) -> None:
        now = self._clock() if now is None else now
        try:
            self._drain_inbox()
            snaps = self.fleet.snapshots()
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
            self._pub = PublishedState(
                t=now, wall=_wall(), mission=self._ctx, snaps=snaps, health=health, commandable=commandable,
                trails={did: tuple(tr) for did, tr in self._trails.items()},
                settings_locked=False, allowed_actions=())
            self._errors = 0
        except Exception:
            self._errors += 1
            log.exception("control tick failed (%d in a row)", self._errors)

    def published(self) -> PublishedState:
        return self._pub


def _wall() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


__all__ = ["Orchestrator", "OpResult", "MissionCtx", "MissionState", "PublishedState", "link_health"]
