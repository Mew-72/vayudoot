"""GCS session folder writer (events, operator log, telemetry, conflicts and JSON documents).

One folder per mission: <root>/session_gcs_YYYYmmdd_HHMMSS/ (matches the session_*/ gitignore). A writer
thread drains a queue and flushes every second. A write failure (disk full, folder removed, unwritable root)
increments write_errors and logs ERROR once per file; it never raises into the control loop.
"""
from __future__ import annotations

import json
import logging
import math
import os
import queue
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

log = logging.getLogger("gcs.session_log")

FLUSH_S = 1.0
RECENT = 50


def _wall() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def _jsonable(o):
    if isinstance(o, (set, frozenset, tuple)):
        return list(o)
    if hasattr(o, "value"):
        return o.value
    return str(o)


class SessionLog:
    def __init__(self, root: str | os.PathLike, name: str | None = None):
        root = Path(root)
        base = name or datetime.now().strftime("session_gcs_%Y%m%d_%H%M%S")
        path = root / base
        n = 2
        while path.exists():
            path = root / f"{base}_{n}"
            n += 1
        self.path = str(path)
        self.write_errors = 0
        self._failed_files: set[str] = set()
        self._events: deque = deque(maxlen=RECENT)
        self._operator: deque = deque(maxlen=RECENT)
        self._q: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        try:
            path.mkdir(parents=True, exist_ok=False)
        except OSError as e:
            self._fail("<folder>", e)
        self._closed = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="session-writer")
        self._thread.start()

    # ------------------------------------------------------------------ public API (any thread, never raises)
    def event(self, level: str, source: str, message: str, **data) -> dict:
        rec = {"t_wall": _wall(), "level": level, "source": source, "message": message, "data": data}
        self._events.append(rec)
        self._q.put(("jsonl", "events.jsonl", rec))
        return rec

    def operator(self, action: str, ok: bool, code: int, message: str, args=None, op_id: str | None = None,
                 t_wall: str | None = None) -> dict:
        rec = {"t_wall": t_wall or _wall(), "action": action, "ok": bool(ok), "code": int(code), "message": message,
               "args": args or {}, "op_id": op_id}
        self._operator.append(rec)
        self._q.put(("jsonl", "operator_log.jsonl", rec))
        return rec

    def write_json(self, name: str, obj) -> None:
        self._q.put(("json", name, obj))

    def recent_events(self, n: int = RECENT) -> list:
        return list(self._events)[-n:]

    def recent_operator(self, n: int = RECENT) -> list:
        return list(self._operator)[-n:]

    def flush(self, timeout: float = 5.0) -> bool:
        """Block until everything queued so far is written (tests, shutdown)."""
        done = threading.Event()
        self._q.put(("barrier", None, done))
        return done.wait(timeout)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._q.put(("stop", None, None))
        self._thread.join(timeout=5.0)

    def conflict(self, c) -> dict:
        """One deconfliction record (new conflict, hold start/end, pad grant) -> conflicts.jsonl."""
        rec = {"t_wall": _wall(), **(dict(c) if isinstance(c, dict) else {"record": c})}
        self._q.put(("jsonl", "conflicts.jsonl", rec))
        return rec

    def touch(self, name: str) -> None:
        """Create an (empty) file now, so the session shows it even if nothing is ever logged there."""
        self._q.put(("touch", name, None))

    def track(self, drone_id: str, snap, phase) -> dict:
        """Queue one vehicle snapshot for the offline report, keeping wall and monotonic time separate."""
        rec = {"t_wall": _wall(), "t_mono": snap.t, "drone": drone_id, "lat": snap.lat, "lon": snap.lon,
               "alt_rel_m": snap.alt_rel_m, "mode": snap.mode, "armed": snap.armed, "batt_pct": snap.batt_pct,
               "sats": snap.sats, "phase": phase}
        # A non-finite sensor value must not invalidate the entire JSON line.
        for key, value in rec.items():
            if isinstance(value, float) and not math.isfinite(value):
                rec[key] = None
        self._q.put(("jsonl", "telemetry.jsonl", rec))
        return rec

    # later groups: board_history.jsonl, deliveries.jsonl, drop_accuracy.csv
    def board(self, entry):
        raise NotImplementedError("board history arrives in G5")

    def delivery(self, rec):
        raise NotImplementedError("delivery log arrives in G5")

    def drop_accuracy(self, row):
        raise NotImplementedError("drop accuracy log arrives in G5")

    # ------------------------------------------------------------------ writer thread
    def _fail(self, fname: str, e: Exception) -> None:
        with self._lock:
            self.write_errors += 1
            first = fname not in self._failed_files
            self._failed_files.add(fname)
        if first:
            log.error("session log: cannot write %s in %s: %s", fname, self.path, e)

    def _run(self) -> None:
        handles: dict[str, object] = {}
        last_flush = time.monotonic()
        stop = False
        while not stop:
            try:
                kind, name, obj = self._q.get(timeout=FLUSH_S)
            except queue.Empty:
                kind = None
            try:
                if kind == "jsonl":
                    self._write_line(handles, name, obj)
                elif kind == "json":
                    self._write_doc(name, obj)
                elif kind == "touch":
                    self._write_line(handles, name, None)
                elif kind == "barrier":
                    self._flush(handles)
                    obj.set()
                elif kind == "stop":
                    stop = True
            except Exception as e:                 # never let the writer die
                self._fail(name or "?", e)
            if stop or time.monotonic() - last_flush >= FLUSH_S:
                self._flush(handles)
                last_flush = time.monotonic()
        for name, fh in handles.items():
            try:
                fh.close()
            except OSError as e:
                self._fail(name, e)

    def _write_line(self, handles: dict, name: str, rec: dict) -> None:
        fh = handles.get(name)
        try:
            if fh is None:
                fh = open(Path(self.path) / name, "a", encoding="utf-8", newline="\n")
                handles[name] = fh
            if rec is not None:
                fh.write(json.dumps(rec, default=_jsonable) + "\n")
        except OSError as e:
            handles.pop(name, None)
            self._fail(name, e)

    def _write_doc(self, name: str, obj) -> None:
        p = Path(self.path) / name
        tmp = p.with_name(p.name + ".part")
        try:
            tmp.write_text(json.dumps(obj, indent=2, default=_jsonable), encoding="utf-8")
            os.replace(tmp, p)
        except OSError as e:
            self._fail(name, e)

    def _flush(self, handles: dict) -> None:
        for name, fh in list(handles.items()):
            try:
                fh.flush()
            except OSError as e:
                handles.pop(name, None)
                self._fail(name, e)
