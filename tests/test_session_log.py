import json
import re
from dataclasses import replace
from pathlib import Path

import pytest

from gcs.board_view import BoardView, EmptyBoard
from gcs.events import Event
from gcs.reporting.__main__ import generate
from gcs.scout import ScoutPhase
from gcs.session_log import SessionLog
from gcs.vehicle import VehicleState


def _lines(p: Path):
    return [json.loads(x) for x in p.read_text(encoding="utf-8").splitlines() if x.strip()]


def test_folder_events_operator_and_json(tmp_path):
    s = SessionLog(tmp_path)
    try:
        assert re.fullmatch(r"session_gcs_\d{8}_\d{6}", Path(s.path).name)
        s.event("WARNING", "planner", "plan failed", code="SAFE_EMPTY")
        s.operator("load_mission", True, 200, "loaded", {"filename": "a.kml"}, op_id="abc")
        s.write_json("mission.json", {"boundary": [[1.0, 2.0]], "t": (1, 2)})
        assert s.flush()
        ev = _lines(Path(s.path) / "events.jsonl")
        assert ev[0]["level"] == "WARNING" and ev[0]["data"] == {"code": "SAFE_EMPTY"} and ev[0]["t_wall"]
        op = _lines(Path(s.path) / "operator_log.jsonl")
        assert op[0]["action"] == "load_mission" and op[0]["op_id"] == "abc" and op[0]["code"] == 200
        assert json.loads((Path(s.path) / "mission.json").read_text())["t"] == [1, 2]
        assert s.recent_events()[0]["message"] == "plan failed" and s.recent_operator()[0]["ok"] is True
        assert s.write_errors == 0
    finally:
        s.close()


def test_second_session_same_second_gets_suffix(tmp_path):
    a = SessionLog(tmp_path, name="session_gcs_x")
    b = SessionLog(tmp_path, name="session_gcs_x")
    try:
        assert a.path != b.path and Path(b.path).name == "session_gcs_x_2"
    finally:
        a.close()
        b.close()


def test_unwritable_root_counts_errors_never_raises(tmp_path, caplog):
    blocker = tmp_path / "not_a_dir"
    blocker.write_text("x")
    s = SessionLog(blocker)                          # cannot create a folder inside a file
    try:
        s.event("INFO", "x", "y")
        s.event("INFO", "x", "z")
        s.write_json("mission.json", {})
        assert s.flush()
        assert s.write_errors >= 3
        errors = [r for r in caplog.records if r.levelname == "ERROR" and "events.jsonl" in r.getMessage()]
        assert len(errors) == 1                      # logged once per file
    finally:
        s.close()


def test_queued_telemetry_round_trip(tmp_path):
    s = SessionLog(tmp_path)
    folder = Path(s.path)
    scout = VehicleState("scout", "scout", 1, lat=12.5, lon=78.4, t=30.0, mode="AUTO",
                         armed=True, alt_rel_m=18.0, batt_pct=87, sats=12)
    try:
        s.track("scout", scout, ScoutPhase.SURVEY)
        s.track("deliveryA", VehicleState("deliveryA", "delivery", 2), None)
        assert s.flush()
        assert len(_lines(folder / "telemetry.jsonl")) == 2
        s.track("scout", replace(scout, lat=12.6, t=30.5, alt_rel_m=float("nan"), batt_pct=74), "RETURNING")
    finally:
        s.close()
    first, missing, last = _lines(folder / "telemetry.jsonl")
    assert first["t_wall"] and first["t_mono"] == 30.0 and first["phase"] == "SURVEY"
    assert first["armed"] and first["mode"] == "AUTO" and first["alt_rel_m"] == 18 and first["sats"] == 12
    assert missing["lat"] is missing["lon"] is last["alt_rel_m"] is None
    assert s.write_errors == 0
    summary = generate(folder, tmp_path)
    assert summary["issues"] == []
    assert summary["drones"] == {"scout": {"start": 87, "minimum": 74, "end": 74}, "deliveryA": None}
    track, = json.loads((tmp_path / "mission.geojson").read_text())["features"]
    assert track["properties"] == {"kind": "track", "drone": "scout"}
    assert track["geometry"]["coordinates"] == [[78.4, 12.5], [78.4, 12.6]]


def test_later_group_stubs():
    s = SessionLog.__new__(SessionLog)
    for fn in (s.board, s.delivery, s.drop_accuracy):
        with pytest.raises(NotImplementedError):
            fn({})


def test_event_and_empty_board():
    e = Event("INFO", "mission", "m", {"a": 1})
    assert e.to_dict("w") == {"t_wall": "w", "level": "INFO", "source": "mission", "message": "m", "data": {"a": 1}}
    b = EmptyBoard()
    assert isinstance(b, BoardView)
    assert b.work_remaining({"deliveryA"}) is False and b.release("deliveryA", "x", 0.0) == []
    assert b.finalize("x", 0.0) is None and b.reset(0.0) is None
    assert b.stats()["found"] == 0 and b.stats()["reports"]["ignored"] == 0
