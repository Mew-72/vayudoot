import json
import re
from pathlib import Path

import pytest

from gcs.board_view import BoardView, EmptyBoard
from gcs.events import Event
from gcs.session_log import SessionLog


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


def test_later_group_stubs():
    s = SessionLog.__new__(SessionLog)
    for fn, args in ((s.track, ("scout", None, None)), (s.board, ({},)), (s.delivery, ({},)), (s.conflict, ({},)),
                     (s.drop_accuracy, ({},))):
        with pytest.raises(NotImplementedError):
            fn(*args)


def test_event_and_empty_board():
    e = Event("INFO", "mission", "m", {"a": 1})
    assert e.to_dict("w") == {"t_wall": "w", "level": "INFO", "source": "mission", "message": "m", "data": {"a": 1}}
    b = EmptyBoard()
    assert isinstance(b, BoardView)
    assert b.work_remaining({"deliveryA"}) is False and b.release("deliveryA", "x", 0.0) == []
    assert b.finalize("x", 0.0) is None and b.reset(0.0) is None
    assert b.stats()["found"] == 0 and b.stats()["reports"]["ignored"] == 0
