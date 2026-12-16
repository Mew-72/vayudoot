"""Adapters for SessionLog, legacy survey folders and optional future records."""

from __future__ import annotations

import csv
import json
import math
import re
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

LOGS = (
    "events.jsonl",
    "operator_log.jsonl",
    "diagnostics.jsonl",
    "diagnostics.json",
    "diagnostics.csv",
    "conflicts.jsonl",
    "board_history.jsonl",
)
TRACKS = ("tracks.csv", "track.csv", "telemetry.jsonl", "telemetry.csv", "telemetry.json")
FILES = {
    *LOGS,
    *TRACKS,
    "mission.json",
    "summary.json",
    "survivors.json",
    "survivors.jsonl",
    "deliveries.jsonl",
    "deliveries.json",
    "detections.geojson",
    "drop_accuracy.csv",
    "photos",
    "annotated",
    "checklist.json",
    "settings_locked.json",
}


def discover(root):
    for path in sorted(root.iterdir()):
        if path.is_symlink() or not path.is_dir():
            continue
        try:
            names = {p.name for p in path.iterdir()}
            if {"report.html", "mission.geojson", "events.csv", "summary.json"} <= names:
                continue
            if path.name.startswith("session_") or names & FILES:
                yield path
        except OSError:
            continue


def obj(x):
    return x if isinstance(x, dict) else {}


def items(x):
    return x if isinstance(x, list) else []


def first(row, *keys):
    return next((row[k] for k in keys if row.get(k) not in (None, "")), None)


def number(value, low=0, high=math.inf):
    try:
        n = float(value)
        if not isinstance(value, bool) and math.isfinite(n) and low <= n <= high:
            return n
    except (ValueError, TypeError, OverflowError):
        pass


def timestamp(value):
    try:
        epoch = number(value)
        if epoch is not None:
            dt = datetime.fromtimestamp(epoch, timezone.utc)
        else:
            dt = datetime.fromisoformat(str(value).replace("Z", "+00:00"))
            if dt.tzinfo is None:
                dt = dt.replace(tzinfo=timezone.utc)
        return dt.astimezone(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")
    except (ValueError, OverflowError, OSError):
        return None


def when(row):
    return timestamp(first(row, "t_wall", "timestamp", "time", "wall"))


def decode(raw):
    value = json.loads(raw)
    # Reject non-finite numbers and lone surrogate escapes before exporting.
    json.dumps(value, allow_nan=False, ensure_ascii=False).encode()
    return value


class Reader:
    def __init__(self, path: Path):
        self.path = path
        self.issues = []

    def read(self, name):
        path = self.path / name
        if path.is_symlink() or not path.is_file():
            return None
        rows = []
        errors = len(self.issues)
        try:
            with path.open("rb") as f:
                if name.endswith(".jsonl"):
                    for line, raw in enumerate(f, 1):
                        if not raw.strip():
                            continue
                        try:
                            row = decode(raw)
                            if not obj(row):
                                raise ValueError
                            rows.append(row)
                        except (ValueError, RecursionError):
                            self.issues.append(f"{name} line {line} skipped")
                elif name.endswith(".csv"):
                    reader = csv.DictReader((line.decode("utf-8-sig", errors="replace") for line in f))
                    for row in reader:
                        if None in row or None in row.values():
                            self.issues.append(f"{name} line {reader.line_num} skipped")
                        else:
                            rows.append(row)
                else:
                    doc = decode(f.read())
                    if name not in (
                        "survivors.json",
                        "deliveries.json",
                        "telemetry.json",
                        "diagnostics.json",
                    ):
                        if isinstance(doc, dict):
                            return doc
                        raise ValueError
                    if isinstance(doc, dict):
                        doc = doc.get(path.stem)
                    if not isinstance(doc, list):
                        raise ValueError
                    for row in doc:
                        if obj(row):
                            rows.append(row)
                        else:
                            self.issues.append(f"{name} invalid record skipped")
        except (OSError, ValueError, RecursionError, csv.Error):
            self.issues.append(f"Could not read all of {name}")
        return rows if rows or len(self.issues) == errors else None

    def preferred(self, *names):
        for name in names:
            rows = self.read(name)
            if rows is not None:
                return rows


def statistics(rows, aggregate):
    if rows is None:
        counts = obj(aggregate).get("by_status", aggregate)
        if obj(counts) and all(type(n) is int and n >= 0 for n in counts.values()):
            return {"count": sum(counts.values()), "by_status": counts}
        if type(aggregate) is int and aggregate >= 0:
            return {"count": aggregate, "by_status": {}}
        return None
    return {
        "count": len(rows),
        "by_status": dict(Counter(str(first(r, "status", "outcome", "state") or "Unknown") for r in rows)),
    }


def drone(row):
    value = first(row, "drone", "drone_id", "vehicle_id")
    return str(value) if value is not None else "Unidentified"


def fleet(metadata, tracks, deliveries):
    batteries = {}
    for entry in items(metadata.get("drones")):
        key = first(entry, "id", "drone_id") if isinstance(entry, dict) else entry
        if key is not None:
            batteries[str(key)] = []
    for row in deliveries or []:
        if drone(row) != "Unidentified":
            batteries.setdefault(drone(row), [])
    for row in tracks:
        series = batteries.setdefault(drone(row), [])
        pct = number(first(row, "batt_pct", "battery_pct", "battery_percent"), 0, 100)
        if pct is not None:
            series.append(pct)
    return {
        key: {"start": v[0], "minimum": min(v), "end": v[-1]} if v else None for key, v in batteries.items()
    }


def timing(meta, events, times):
    state = start = end = None
    for row in events:
        # Older GCS versions opened the session after logging IDLE -> LOADED.
        # A successful load is evidence of LOADED, never of a flight start.
        if (
            state is None
            and row.get("log") == "operator_log.jsonl"
            and row.get("action") == "load_mission"
            and row.get("ok") is True
        ):
            state = "LOADED"
        if row.get("source") != "mission":
            continue
        match = re.search(r"->\s*([A-Z_]+)", str(row.get("message")))
        transition = first(obj(row.get("data")), "state", "to") or (match and match[1])
        if transition:
            # The same versions logged the next mission's load before rotating
            # the completed session. Keep the event in the audit trail.
            if state == "COMPLETE" and str(transition).upper() == "LOADED":
                continue
            state = str(transition).upper()
            if state == "RUNNING":
                start = when(row)
            if state in ("COMPLETE", "ABORTED", "INTERRUPTED", "FAILED"):
                end = when(row)
    start = timestamp(first(meta, "start", "start_time", "started_at", "start_ts")) or start
    end = timestamp(first(meta, "end", "end_time", "ended_at", "end_ts")) or end
    elapsed = number(first(meta, "elapsed_s", "elapsed", "duration_s"))
    if elapsed is None and start and end:
        elapsed = number(
            (datetime.fromisoformat(end[:-1]) - datetime.fromisoformat(start[:-1])).total_seconds()
        )
    return dict(
        status=first(meta, "status", "state") or state,
        start=start,
        end=end,
        duration_s=elapsed,
        first_record=min(times, default=None),
        last_record=max(times, default=None),
    )


@dataclass
class Session:
    summary: dict
    mission: dict
    events: list
    alerts: list
    tracks: list
    survivors: list | None
    deliveries: list | None
    accuracy: list
    detections: list


def board_snapshot(events):
    latest = {}
    for event in events:
        if event["log"] != "board_history.jsonl":
            continue
        row = {**event, **obj(event.get("data"))}
        sid = first(row, "sid", "survivor_id", "id")
        if sid is not None:
            prior = latest.setdefault(str(sid), {"id": sid})
            prior.update(row)
            prior["status"] = first(row, "status", "to", "state") or prior.get("status")
    return list(latest.values()) or None


def checklist_items(document):
    """Accept one DroneChecklist.to_dict() or a mapping keyed by drone ID."""
    if isinstance(document.get("items"), list):
        document = {drone(document): document}
    for name, entry in document.items():
        for item in items(obj(entry).get("items")):
            if obj(item):
                yield name, item


def checklist_events(document):
    for name, item in checklist_items(document):
        status = str(item.get("status", "")).lower()
        level = {"fail": "ERROR", "warn": "WARNING"}.get(status, "INFO")
        label = first(item, "label", "id") or "Check"
        yield dict(
            log="checklist.json",
            source=name,
            utc=when(item),
            level=level,
            message=f"{label} ({status}) {item.get('detail','')}".strip(),
            data=item,
        )


def diagnostic_checks(event):
    """Read a diagnostic snapshot without duplicating its event or alert in exports."""
    if event.get("source") == "diagnostics":
        data = obj(event.get("data"))
        yield from checklist_items(obj(data.get("checklists")))


def load(path):
    reader = Reader(path)
    mission = reader.read("mission.json") or {}
    plan = obj(mission.get("plan"))
    meta = {**obj(mission.get("file")), **mission, **(reader.read("summary.json") or {})}
    events = list(checklist_events(reader.read("checklist.json") or {}))
    has_log = False
    for name in LOGS:
        rows = reader.read(name)
        if (name == "events.jsonl" or name.startswith("diagnostics.")) and rows is not None:
            has_log = True
        for record in rows or []:
            level = record.get("level") or record.get("severity")
            if record.get("ok") is False:
                level = "ERROR"
            events.append(
                {
                    **record,
                    "log": name,
                    "utc": when(record),
                    "level": str(level or "INFO").upper(),
                    "source": record.get("source") or Path(name).stem,
                }
            )
    events.sort(key=lambda e: e["utc"] or "~")
    tracks = [r for name in TRACKS for r in reader.read(name) or []]
    tracks.sort(key=lambda r: when(r) or "~")
    survivors = reader.preferred("survivors.json", "survivors.jsonl")
    if survivors is None:
        survivors = board_snapshot(events)
    deliveries = reader.preferred("deliveries.jsonl", "deliveries.json")
    accuracy = reader.read("drop_accuracy.csv") or []
    detections = items(obj(reader.read("detections.geojson")).get("features"))
    alerts = [e for e in events if e["level"] in ("WARN", "WARNING", "ERROR", "CRITICAL", "FATAL")]
    validation = obj(plan.get("validation"))
    for group, level in (("warnings", "WARNING"), ("errors", "ERROR")):
        for issue in items(meta.get(group)) + items(validation.get(group)):
            alerts.append(dict(level=level, message=obj(issue).get("message", issue), source="mission"))
    if plan.get("error"):
        alerts.append(dict(level="ERROR", source="planner", message=plan["error"]))
    times = [
        t
        for rows in (events, tracks, survivors or [], deliveries or [], accuracy)
        for row in rows
        if (t := when(row))
    ]
    drones = fleet(meta, tracks, deliveries)
    for event in events:
        for drone_id, _ in diagnostic_checks(event):
            drones.setdefault(drone_id, None)
        name = first(event, "drone", "drone_id")
        if name is None:
            name = first(obj(event.get("data")), "drone", "drone_id")
        if event["log"] == "checklist.json":
            name = event["source"]
        if name is not None:
            drones.setdefault(str(name), None)
    summary = dict(
        session=path.name,
        name=meta.get("name") or path.name,
        format=meta.get("format"),
        area_m2=number(meta.get("area_m2", plan.get("area_m2"))),
        coverage_pct=number(first(meta, "coverage_pct", "coverage", "survey_coverage_pct"), 0, 100),
        **timing(meta, events, times),
        drones=drones,
        survivors=statistics(survivors, first(meta, "survivors_by_status", "survivors")),
        deliveries=statistics(deliveries, meta.get("deliveries")),
        alerts=len(alerts) if has_log or alerts else None,
        issues=reader.issues,
    )
    return Session(summary, mission, events, alerts, tracks, survivors, deliveries, accuracy, detections)
