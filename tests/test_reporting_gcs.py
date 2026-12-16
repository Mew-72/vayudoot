"""Offline reports from real GCS log producers, without starting vehicle links."""

import csv
import json
from pathlib import Path
from types import SimpleNamespace

from conftest import FAKES_CONFIG, FIXTURES
from gcs.config import load_config
from gcs.orchestrator import Orchestrator
from gcs.reporting.__main__ import generate
from gcs.session_log import SessionLog


def test_preflight_session_report(tmp_path):
    cfg = load_config(FAKES_CONFIG)
    mission = FIXTURES / "missions" / "square.kml"
    # An empty snapshot is a real diagnostics failure for every configured drone.
    orch = Orchestrator(cfg, SimpleNamespace(snapshots=dict), session_factory=lambda: SessionLog(tmp_path))
    try:
        load = orch.submit("load_mission", {"filename": mission.name, "data": mission.read_bytes()})
        orch.tick()
        assert load.result(timeout=1).ok
        diagnostics = orch.submit("diagnostics", {})
        orch.tick()
        assert diagnostics.result(timeout=1).data["diagnostics"]["status"] == "fail"
        session = Path(orch.session.path)
    finally:
        orch.stop()
        if orch.session:
            orch.session.close()

    out = tmp_path / "report"
    out.mkdir()
    summary = generate(session, out)
    assert summary["name"] == mission.name
    assert summary["status"] == "LOADED"
    assert summary["start"] is summary["end"] is summary["duration_s"] is None
    assert summary["drones"] == {d.id: None for d in cfg.drones}
    assert summary["alerts"] == 1
    assert not summary["issues"]
    html = (out / "report.html").read_text(encoding="utf-8")
    assert "Preflight diagnostics" in html
    assert html.count("No vehicle telemetry") == len(cfg.drones)
    with (out / "events.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    # The HTML expands the checks, but the CSV keeps the original snapshot and operation ID.
    (snapshot,) = [r for r in rows if r["source"] == "diagnostics"]
    (operation,) = [r for r in rows if r["action"] == "diagnostics"]
    data = json.loads(snapshot["data"])
    assert data["op_id"] == operation["op_id"]
    assert set(data["checklists"]) == set(summary["drones"])
    geo = json.loads((out / "mission.geojson").read_text(encoding="utf-8"))
    assert {"boundary", "safe", "fence", "scout_path"} <= {f["properties"]["kind"] for f in geo["features"]}


def test_historical_session_boundaries(tmp_path):
    writer = SessionLog(tmp_path)
    try:
        session = Path(writer.path)
        writer.operator("load_mission", False, 400, "rejected")
        assert writer.flush()
        assert generate(session, tmp_path)["status"] is None
        writer.operator("load_mission", True, 200, "loaded")
        assert writer.flush()
        assert generate(session, tmp_path)["status"] == "LOADED"
        writer.event("INFO", "mission", "COUNTDOWN -> RUNNING")
        writer.event("INFO", "mission", "RUNNING -> COMPLETE")
        writer.event("INFO", "mission", "COMPLETE -> LOADED (mission file loaded)")
    finally:
        writer.close()
    summary = generate(session, tmp_path)
    assert summary["status"] == "COMPLETE"
    assert summary["duration_s"] is not None


def test_diagnostic_snapshots_escape_text_and_keep_changes(tmp_path):
    writer = SessionLog(tmp_path)
    try:
        writer.event("INFO", "diagnostics", "Missing checks", checklists=[None])
        for status in ("fail", "pass"):
            writer.event(
                "WARNING" if status == "fail" else "INFO", "diagnostics", "Updated",
                mission="<field>", checklists={"<drone>": {"items": [
                    None, {"id": "gps", "status": status, "detail": f"<{status}>"},
                ]}},
            )
    finally:
        writer.close()
    summary = generate(Path(writer.path), tmp_path)
    assert summary["alerts"] == 1
    html = (tmp_path / "report.html").read_text(encoding="utf-8")
    assert "&lt;field&gt;" in html and "&lt;drone&gt;" in html
    assert html.index("&lt;fail&gt;") < html.index("&lt;pass&gt;")
