"""mission_step IDLE/LOADED rows, ALLOWED_ACTIONS gating, and the load/settings operator commands."""
import json
import threading
import time
from pathlib import Path

import pytest

from conftest import wait_for
from gcs.board_view import EmptyBoard
from gcs.config import load_config
from gcs.orchestrator import ALLOWED_ACTIONS, MissionInputs, Orchestrator, mission_step
from gcs.published import MissionCtx, MissionState
from gcs.session_log import SessionLog
from gcs.settings import BUILTIN_PRESET_DIR, SettingsStore

ROOT = Path(__file__).resolve().parent.parent
FIX = Path(__file__).resolve().parent / "fixtures" / "missions"
CFG = load_config(ROOT / "gcs_config.json")
S = MissionState


class NoFleet:
    def snapshots(self):
        return {}


class SpyBoard(EmptyBoard):
    def __init__(self):
        self.resets = []

    def reset(self, now):
        self.resets.append(now)


@pytest.fixture
def orch(tmp_path):
    store = SettingsStore(CFG, preset_dirs=(BUILTIN_PRESET_DIR, tmp_path / "presets_user"))
    board = SpyBoard()
    o = Orchestrator(CFG, NoFleet(), store, board, session_factory=lambda: SessionLog(tmp_path / "sessions"))
    o.start()
    yield o
    o.stop()
    if o.session:
        o.session.close()


def data(name):
    return (FIX / name).read_bytes()


# ------------------------------------------------------------------------------------------------ pure step
def test_idle_load_ok_to_loaded():
    ctx, intents, events = mission_step(MissionCtx(S.IDLE, 0.0), MissionInputs(now=5.0, command="load", load_ok=True))
    assert ctx.state == S.LOADED and ctx.since == 5.0 and intents == [] and events[0].level == "INFO"


def test_load_failure_keeps_state():
    c0 = MissionCtx(S.LOADED, 1.0)
    ctx, intents, events = mission_step(c0, MissionInputs(now=5.0, command="load", load_ok=False))
    assert ctx is c0 and intents == [] and events[0].level == "WARNING"


def test_complete_load_unlocks():
    ctx, intents, _ = mission_step(MissionCtx(S.COMPLETE, 0.0), MissionInputs(now=1.0, command="load", load_ok=True))
    assert ctx.state == S.LOADED and intents == ["UNLOCK"]


def test_settings_rows():
    idle = MissionCtx(S.IDLE, 0.0)
    assert mission_step(idle, MissionInputs(now=1.0, command="settings", settings_changed=True))[0] is idle
    loaded = MissionCtx(S.LOADED, 0.0)
    ctx, _, _ = mission_step(loaded, MissionInputs(now=1.0, command="settings", settings_changed=True))
    assert ctx.state == S.LOADED
    ready = MissionCtx(S.READY, 0.0, settings_hash="h")
    ctx, _, ev = mission_step(ready, MissionInputs(now=2.0, command="settings", settings_changed=True))
    assert ctx.state == S.LOADED and ctx.settings_hash is None and ev     # READY invalidated
    ctx, _, _ = mission_step(ready, MissionInputs(now=2.0, command="settings", settings_changed=False))
    assert ctx is ready                                                    # preset save


@pytest.mark.parametrize("state", list(S))
def test_disallowed_commands_inert(state):
    c0 = MissionCtx(state, 0.0)
    for cmd in ("load", "settings", "prepare", "start", "abort", "recall"):
        if cmd not in ALLOWED_ACTIONS[state]:
            assert mission_step(c0, MissionInputs(now=1.0, command=cmd, load_ok=True, settings_changed=True))[0] is c0


def test_allowed_actions_table():
    assert ALLOWED_ACTIONS[S.IDLE] == {"load", "settings"}
    assert ALLOWED_ACTIONS[S.LOADED] == {"load", "settings", "prepare"}
    assert ALLOWED_ACTIONS[S.READY] == {"load", "settings", "prepare", "start"}
    assert ALLOWED_ACTIONS[S.RUNNING] == {"abort", "recall"} and ALLOWED_ACTIONS[S.PREPARING] == set()
    assert ALLOWED_ACTIONS[S.COMPLETE] == {"load"}


# ------------------------------------------------------------------------------------------------ operator commands
def test_idle_load_builds_plan_and_session(orch, tmp_path):
    assert orch.published().allowed_actions == ("load", "settings")
    res = orch.load_mission("square.kml", data("square.kml"))
    assert res.ok and res.code == 200 and res.data["plan"]["scout_path"]
    assert res.data["mission"]["area_m2"] == pytest.approx(6504, abs=5)
    assert wait_for(lambda: orch.published().mission.state == S.LOADED, 2.0)
    pub = orch.published()
    assert pub.plan is not None and pub.plan.validation.ok and pub.mission_file.name == "square.kml"
    assert pub.allowed_actions == ("load", "prepare", "settings")
    assert orch.board.resets and Path(pub.session_dir).parent == tmp_path / "sessions"
    orch.session.flush()
    doc = json.loads((Path(pub.session_dir) / "mission.json").read_text())
    assert doc["plan"]["fence"] and doc["file"]["name"] == "square.kml"
    ops = [json.loads(x) for x in (Path(pub.session_dir) / "operator_log.jsonl").read_text().splitlines()]
    assert ops[-1]["action"] == "load_mission" and ops[-1]["ok"] is True and ops[-1]["op_id"]


def test_reload_in_loaded_keeps_session_and_board(orch):
    orch.load_mission("square.kml", data("square.kml"))
    path = orch.session.path
    orch.load_mission("L_shape.geojson", data("L_shape.geojson"))
    assert orch.session.path == path and len(orch.board.resets) == 1
    assert orch.mission_file.name == "L_shape.geojson"


def test_load_failure_keeps_state_and_plan(orch):
    orch.load_mission("square.kml", data("square.kml"))
    plan = orch.plan
    res = orch.load_mission("bowtie.geojson", data("bowtie.geojson"))
    assert not res.ok and res.code == 400 and res.data["error"] == "SELF_INTERSECTING"
    assert orch.plan is plan and orch.mission_file.name == "square.kml"
    assert wait_for(lambda: orch.published().mission.state == S.LOADED, 2.0)
    assert orch.published().operator_log[-1]["ok"] is False


def test_idle_load_failure_stays_idle_logged_in_memory(orch):
    res = orch.load_mission("too_big.kml", data("too_big.kml"))
    assert res.code == 400 and res.data["error"] == "AREA_TOO_LARGE"
    assert orch.session is None and orch.published().mission.state == S.IDLE
    assert wait_for(lambda: orch.published().operator_log and orch.published().operator_log[-1]["code"] == 400, 2.0)
    orch.load_mission("square.kml", data("square.kml"))                     # flushed into the first session
    orch.session.flush()
    ops = (Path(orch.session.path) / "operator_log.jsonl").read_text().splitlines()
    assert [json.loads(x)["code"] for x in ops] == [400, 200]


def test_settings_in_idle_no_plan(orch):
    res = orch.update_settings({"ceiling_m": 50.0})
    assert res.ok and res.code == 200 and res.data["values"]["ceiling_m"] == 50.0 and "plan" not in res.data
    assert orch.store.current()["ceiling_m"] == 50.0 and orch.plan is None and orch.session is None
    assert wait_for(lambda: orch.published().settings["ceiling_m"] == 50.0, 2.0)
    assert orch.published().mission.state == S.IDLE


def test_settings_change_replans(orch):
    orch.load_mission("square.kml", data("square.kml"))
    e15 = orch.plan.scout
    res = orch.update_settings({"drone.scout.cruise_alt_m": 30.0})
    assert res.ok and res.data["plan"]["estimates"]["spacing_m"] == pytest.approx(e15.spacing_m * 30.0 / 18.0)
    e30 = orch.plan.scout
    assert e30.spacing_m == pytest.approx(e15.spacing_m * 30.0 / 18.0)
    assert e30.est_photos != e15.est_photos and e30.trigger_m > e15.trigger_m    # 2 strips either way on 45 m
    assert orch.update_settings({"scout_speed_mps": 3.0}).ok
    assert orch.plan.scout.est_time_s > e30.est_time_s
    assert orch.published().mission.state == S.LOADED


def test_settings_field_error_400_nothing_applied(orch):
    res = orch.update_settings({"ceiling_m": 50.0, "scout_speed_mps": 99})
    assert res.code == 400 and res.data["error"] == "INVALID_SETTINGS"
    assert orch.store.current()["ceiling_m"] == 40.0


def test_settings_cross_check_error_applied_200(orch):
    res = orch.update_settings({"ceiling_m": 30.0})
    assert res.code == 200 and res.data["validation"]["ok"] is False
    assert "ceiling" in {e["rule"] for e in res.data["validation"]["errors"]}


def test_plan_error_published(orch):
    orch.load_mission("square.kml", data("square.kml"))
    res = orch.update_settings({"path_margin_m": 35.0})                       # 65 m wide field -> empty
    assert res.ok and orch.plan is None and orch.plan_error["code"] == "SAFE_EMPTY"
    assert wait_for(lambda: orch.published().plan_error is not None, 2.0)


def test_presets(orch):
    assert orch.load_preset("high_ceiling").code == 200 and orch.store.current()["ceiling_m"] == 60.0
    assert orch.load_preset("nope").code == 404
    assert orch.save_preset("bad name").code == 400
    assert orch.save_preset("field_A").code == 201
    assert "field_A" in orch.store.list_presets()["user"]


def test_gating_in_disallowed_states(orch):
    for state in (S.PREPARING, S.RUNNING, S.COMPLETE):
        orch._ctx = MissionCtx(state, 0.0)
        for call in (lambda: orch.update_settings({"ceiling_m": 50.0}), lambda: orch.load_preset("default"),
                     lambda: orch.save_preset("x1")):
            r = call()
            assert r.code == 409 and r.data["error"] == "WRONG_STATE", state
    orch._ctx = MissionCtx(S.RUNNING, 0.0)
    assert orch.load_mission("square.kml", data("square.kml")).code == 409
    assert orch.store.current()["ceiling_m"] == 40.0
    assert all(e["code"] == 409 for e in list(orch._op_log)[-10:])


def test_locked_store_409(orch):
    orch.store.lock()
    r = orch.update_settings({"ceiling_m": 50.0})
    assert r.code == 409 and r.data["error"] == "SETTINGS_LOCKED"
    assert wait_for(lambda: orch.published().settings_locked is True, 2.0)


def test_pending_202_and_op_id_in_operator_log(orch, monkeypatch):
    gate = threading.Event()
    real = orch._op_update_settings

    def slow(changes):
        gate.wait(5.0)
        return real(changes)

    orch._handlers["update_settings"] = slow
    t0 = time.monotonic()
    res = orch.update_settings({"ceiling_m": 45.0})
    assert res.code == 202 and res.data["pending"] is True and res.data["op_id"]
    assert time.monotonic() - t0 < 4.0
    gate.set()
    assert wait_for(lambda: any(e["op_id"] == res.data["op_id"] for e in orch.published().operator_log), 3.0)
    entry = next(e for e in orch.published().operator_log if e["op_id"] == res.data["op_id"])
    assert entry["action"] == "update_settings" and entry["ok"] is True
    assert orch.store.current()["ceiling_m"] == 45.0


def test_next_load_does_not_reopen_completed_session(orch):
    assert orch.load_mission("square.kml", data("square.kml")).ok
    old = orch.session
    orch._ctx = MissionCtx(S.COMPLETE, 0.0)
    assert orch.load_mission("square.csv", data("square.csv")).ok
    assert orch.session is not old
    transition = "COMPLETE -> LOADED"
    assert not any(e["message"].startswith(transition) for e in old.recent_events())
    assert any(e["message"].startswith(transition) for e in orch.session.recent_events())
