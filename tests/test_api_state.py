"""/api/state schema 1 (design section 23) on hand-built PublishedState values."""
import dataclasses
import json
from pathlib import Path

import pytest

from gcs import api_state
from gcs.config import load_config
from gcs.published import MissionCtx, MissionState, PublishedState
from gcs.vehicle import LinkStatus, VehicleState

CFG = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")

TOP_KEYS = {"diagnostics", "schema", "t", "wall", "mission", "plan", "drones", "survivors", "deliveries", "pad", "conflicts",
            "progress", "reports", "operator_log", "events", "warnings"}
MISSION_KEYS = {"state", "since_s", "reason", "elapsed_s", "time_limit_s", "recall_at_s", "countdown_s",
                "settings_locked", "session_dir", "allowed_actions", "file"}
FILE_KEYS = {"name", "format", "area_m2", "warnings"}
PLAN_KEYS = {"boundary", "fence", "safe", "scout_path", "pad", "estimates", "validation"}
ESTIMATE_KEYS = {"scout_time_s", "path_m", "swath_m", "spacing_m", "trigger_m", "photos"}
DRONE_KEYS = {"id", "name", "role", "sysid", "color", "link", "rc", "pos", "home", "mode", "armed", "landed_state",
              "fw", "battery", "gps", "phase", "health", "commandable", "hold", "kits", "job", "queue", "warnings",
              "trail", "checklist", "video"}
LINK_KEYS = {"status", "age_s", "connection", "sysid_seen", "stale", "companion_age_s", "companion_status",
             "foreign_hb_count"}
POS_KEYS = {"lat", "lon", "alt_rel_m", "heading_deg", "groundspeed_mps", "age_s"}
PROGRESS_KEYS = {"coverage_pct", "survey_progress_pct", "found", "confirmed", "delivered", "kits_left", "complete",
                 "unaccounted"}
REPORT_KEYS = {"accepted", "duplicate", "stale", "rejected", "ignored", "known_count_remote"}


def _snap(did, role, sysid, **kw):
    return dataclasses.replace(VehicleState(did, role, sysid), **kw)


def _pub(**kw):
    snaps = {
        "scout": _snap("scout", "scout", 1, link_status=LinkStatus.OK, link_age_s=0.4, sysid_seen=1,
                       lat=-35.3632611, lon=149.1652301, alt_rel_m=15.234, heading_deg=91.0, groundspeed_mps=3.0,
                       pos_age_s=0.1, mode="AUTO", custom_mode=3, armed=True, landed_state="in_air", batt_pct=82,
                       batt_v=15.8, gps_fix=3, sats=14, hdop=0.8, home=(-35.363261, 149.16523, 584.0),
                       fw_version="4.6.2", companion_age_s=0.8, companion_status=4, rc_present=True, rc_healthy=True),
        "deliveryA": _snap("deliveryA", "delivery", 2, link_status=LinkStatus.STALE, link_age_s=4.2, sysid_seen=2),
        "deliveryB": _snap("deliveryB", "delivery", 3, link_status=LinkStatus.SYSID_MISMATCH, sysid_seen=7),
    }
    base = dict(t=100.0, wall="2026-10-24T12:00:00+05:30", mission=MissionCtx(MissionState.IDLE, since=90.0),
                snaps=snaps, health={"scout": "ok", "deliveryA": "stale", "deliveryB": "lost"},
                commandable={"scout": True, "deliveryA": True, "deliveryB": False},
                trails={"scout": ((-35.3632, 149.1652), (-35.36321, 149.16521))},
                operator_log=({"t_wall": "x", "action": "load", "ok": True, "message": "m"},))
    base.update(kw)
    return PublishedState(**base)


def test_schema_top_level_and_sections():
    doc = api_state.build(_pub(), CFG)
    json.dumps(doc)                                  # JSON serialisable
    assert set(doc) == TOP_KEYS
    assert doc["schema"] == 1 and doc["t"] == 100.0 and isinstance(doc["wall"], str)
    assert set(doc["mission"]) == MISSION_KEYS and set(doc["mission"]["file"]) == FILE_KEYS
    assert doc["mission"]["state"] == "IDLE" and doc["mission"]["since_s"] == 10.0
    assert isinstance(doc["mission"]["allowed_actions"], list)
    assert set(doc["plan"]) == PLAN_KEYS and set(doc["plan"]["estimates"]) == ESTIMATE_KEYS
    assert set(doc["plan"]["validation"]) == {"errors", "warnings"}
    assert doc["survivors"] == [] and doc["deliveries"] == []
    assert set(doc["pad"]) == {"holder", "holder_kind", "queue"}
    assert set(doc["conflicts"]) == {"active", "recent"}
    assert set(doc["progress"]) == PROGRESS_KEYS and doc["progress"]["kits_left"] == 10
    assert set(doc["reports"]) == REPORT_KEYS and all(v == 0 for v in doc["reports"].values())
    assert set(doc["operator_log"][0]) == {"t_wall", "action", "ok", "message", "op_id"}
    assert doc["operator_log"][0]["op_id"] is None
    assert isinstance(doc["events"], list) and isinstance(doc["warnings"], list)


def test_schema_per_drone():
    doc = api_state.build(_pub(), CFG)
    assert [d["id"] for d in doc["drones"]] == ["scout", "deliveryA", "deliveryB"]
    for d in doc["drones"]:
        assert set(d) == DRONE_KEYS
        assert set(d["link"]) == LINK_KEYS
        assert set(d["rc"]) == {"present", "healthy"}
        assert set(d["pos"]) == POS_KEYS
        assert set(d["battery"]) == {"pct", "volt"}
        assert set(d["gps"]) == {"fix", "sats", "hdop"}
        assert set(d["kits"]) == {"total", "left"}
        assert set(d["video"]) == {"configured", "status", "last_frame_age_s", "has_detection"}
        assert isinstance(d["warnings"], list) and isinstance(d["trail"], list) and isinstance(d["queue"], list)
        assert isinstance(d["link"]["stale"], bool) and isinstance(d["armed"], bool)
        assert isinstance(d["link"]["foreign_hb_count"], int)
    s = doc["drones"][0]
    assert s["link"] == {"status": "ok", "age_s": 0.4, "connection": "COM5", "sysid_seen": 1, "stale": False,
                         "companion_age_s": 0.8, "companion_status": "active", "foreign_hb_count": 0}
    assert s["pos"]["lat"] == -35.3632611 and s["pos"]["alt_rel_m"] == 15.23
    assert s["home"] == [-35.363261, 149.16523]
    assert s["mode"] == "AUTO" and s["armed"] is True and s["fw"] == "4.6.2"
    assert s["battery"] == {"pct": 82, "volt": 15.8} and s["gps"] == {"fix": 3, "sats": 14, "hdop": 0.8}
    assert s["trail"] == [[-35.3632, 149.1652], [-35.36321, 149.16521]]
    assert s["kits"] == {"total": 0, "left": 0} and doc["drones"][1]["kits"] == {"total": 5, "left": 5}
    assert s["video"]["configured"] is True and doc["drones"][1]["video"]["configured"] is False
    assert s["health"] == "ok" and doc["drones"][2]["commandable"] is False
    assert doc["drones"][1]["link"]["companion_status"] is None         # never for delivery drones
    assert doc["drones"][1]["battery"] == {"pct": None, "volt": None}   # unknown -> null


@pytest.mark.parametrize("status,stale", [(LinkStatus.OK, False), (LinkStatus.STALE, True), (LinkStatus.LOST, True),
                                          (LinkStatus.PORT_ERROR, True), (LinkStatus.SYSID_MISMATCH, True),
                                          (LinkStatus.CONNECTING, True)])
def test_stale_link_flag(status, stale):
    pub = _pub()
    snaps = dict(pub.snaps)
    snaps["scout"] = dataclasses.replace(snaps["scout"], link_status=status, link_age_s=12.0)
    doc = api_state.build(dataclasses.replace(pub, snaps=snaps), CFG)
    d = doc["drones"][0]
    assert d["link"]["status"] == status.value and d["link"]["stale"] is stale
    assert any(w.startswith("Scout: link") for w in doc["warnings"]) is stale


def test_missing_snapshot_is_connecting_and_stale():
    doc = api_state.build(PublishedState(), CFG)
    for d in doc["drones"]:
        assert d["link"]["status"] == "connecting" and d["link"]["stale"] is True
        assert d["pos"]["lat"] is None and d["warnings"] == ["no data yet"]


def test_drone_warnings():
    doc = api_state.build(_pub(), CFG)
    assert doc["drones"][0]["warnings"] == []
    assert doc["drones"][1]["warnings"][0].startswith("link stale")
    assert "SYSID MISMATCH" in doc["drones"][2]["warnings"][0] and "7" in doc["drones"][2]["warnings"][0]
    pub = _pub()
    snaps = dict(pub.snaps)
    snaps["scout"] = dataclasses.replace(snaps["scout"], batt_pct=20, gps_fix=1, rc_healthy=False,
                                         companion_status=3, foreign_hb_count=4)
    w = api_state.build(dataclasses.replace(pub, snaps=snaps), CFG)["drones"][0]["warnings"]
    assert any("battery low" in x for x in w) and any("GPS" in x for x in w) and any("RC failsafe" in x for x in w)
    assert any("companion standby" in x for x in w) and any("4 heartbeats" in x for x in w)


def test_companion_label():
    assert api_state.companion_label(None) is None
    assert api_state.companion_label(4) == "active"
    assert api_state.companion_label(3) == "standby"


def test_mission_timers():
    ctx = MissionCtx(MissionState.RUNNING, since=50.0, start_t=40.0, countdown_end=None)
    m = api_state.build(_pub(mission=ctx, settings_locked=True, allowed_actions=("abort", "recall")), CFG)["mission"]
    assert m["state"] == "RUNNING" and m["elapsed_s"] == 60.0 and m["countdown_s"] is None
    assert m["settings_locked"] is True and m["allowed_actions"] == ["abort", "recall"]
