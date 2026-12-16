"""Mission rehearsal over three independent loopback links."""
import json
from dataclasses import replace
from pathlib import Path

import pytest

from conftest import FIXTURES, wait_for
from fake_autopilot import MODE_LOITER
from gcs.fleet import Fleet
from gcs.orchestrator import Orchestrator
from gcs.published import MissionState as S
from gcs.scout import ScoutPhase
from gcs.session_log import SessionLog

MISSION = FIXTURES / "missions" / "square.kml"
pytestmark = pytest.mark.integration


@pytest.fixture
def rehearsal(fake_fleet, tmp_path):
    fakes, cfg = fake_fleet(time_scale=10, fw="4.6")
    fleet = Fleet(cfg)
    orch = Orchestrator(cfg, fleet, tick_hz=15, session_factory=lambda: SessionLog(tmp_path))
    fleet.start()
    orch.start()
    try:
        assert wait_for(lambda: all(v.home and v.gps_age_s is not None and v.status_age_s is not None
                                    and v.sysid_seen for v in fleet.snapshots().values()), 10)
        assert orch.load_mission(MISSION.name, MISSION.read_bytes()).ok
        assert orch.update_settings({"require_companion": False, "start_countdown_s": 3}).ok
        yield orch, fakes
    finally:
        orch.stop()
        if orch.session:
            orch.session.close()
        fleet.close()


@pytest.mark.parametrize("ending", ["recall", "abort", "survey", "override"])
def test_mission(rehearsal, ending):
    orch, fakes = rehearsal
    result = orch.prepare()
    assert result.code == 202, result
    assert wait_for(lambda: orch.published().mission.state == S.READY, 35), orch.published().checklists
    if ending == "recall":
        assert orch.start_mission().code == 202
        assert orch.store.locked
        assert orch.abort().code == 202
        assert not orch.store.locked
    assert orch.start_mission().code == 202
    assert orch.update_settings({"start_countdown_s": 4}).code == 409
    assert wait_for(lambda: orch.published().snaps["scout"].mode == "AUTO", 22), orch.published().events
    assert orch.published().scout.phase == ScoutPhase.SURVEY
    assert all(not s.armed for k, s in orch.published().snaps.items() if k != "scout")
    if ending == "override":
        fakes[0].set_mode_external(MODE_LOITER)
        assert wait_for(lambda: orch.published().health["scout"] == "override")
        count = len(fakes[0].commands)
        assert orch.recall().code == 202
        assert orch.abort().code == 202
        assert wait_for(lambda: orch.published().mission.state == S.EMERGENCY)
        assert len(fakes[0].commands) == count
        assert not orch.published().commandable["scout"]
        return
    if ending in ("recall", "abort"):
        assert orch.call(ending).code == 202
    assert wait_for(lambda: orch.published().mission.state == S.COMPLETE, 35), orch.published().events
    pub = orch.published()
    assert not any(s.armed for s in pub.snaps.values())
    assert pub.health["scout"] == "ok"
    assert pub.mission.reason == (None if ending == "survey" else ending)
    assert pub.settings_locked
    assert orch.session.flush()
    path = Path(pub.session_dir)
    assert {"settings_locked.json", "checklist.json", "params_before.json", "conflicts.jsonl",
            "summary.json", "operator_log.jsonl", "events.jsonl", "telemetry.jsonl"} <= {p.name for p in path.iterdir()}
    assert json.loads((path / "summary.json").read_text())["unaccounted"] == []
    assert orch.load_mission(MISSION.name, MISSION.read_bytes()).ok
    assert not orch.store.locked


def test_outside_home_rejects_before_prepare(rehearsal, monkeypatch):
    orch, fakes = rehearsal
    original = orch.fleet.snapshots

    def outside():
        snaps = original()
        snaps["scout"] = replace(snaps["scout"], home=(0, 0, 0))
        return snaps

    monkeypatch.setattr(orch.fleet, "snapshots", outside)
    res = orch.prepare()
    assert res.code == 409 and any(e["code"] == "HOME_OUTSIDE_FENCE" for e in res.data["errors"])
    assert orch.published().mission.state == S.LOADED
    assert orch._preparing is None
    assert not any(m["type"] in ("PARAM_SET", "MISSION_COUNT", "MISSION_CLEAR_ALL")
                   for f in fakes for m in f.received)


def test_stale_fleet_data_blocks_prepare(rehearsal, monkeypatch):
    orch, fakes = rehearsal
    original = orch.fleet.snapshots

    def stale():
        snaps = original()
        snaps["deliveryB"] = replace(snaps["deliveryB"], pos_age_s=60)
        return snaps

    monkeypatch.setattr(orch.fleet, "snapshots", stale)
    result = orch.prepare()
    assert result.code == 409 and "deliveryB" in result.message
    assert not any(f.servo_log for f in fakes)
