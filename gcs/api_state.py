"""Builds the /api/state document (schema 1, design section 23) from a PublishedState. Pure functions.

G1 emits the FULL skeleton: sections that later groups fill (plan, survivors, deliveries, pad, conflicts,
progress, reports ...) are present with empty values so the shape never changes.
"""
from __future__ import annotations

from typing import Any

from gcs.diagnostics import summary
from gcs.published import MissionState, PublishedState
from gcs.vehicle import LinkStatus, VehicleState

SCHEMA = 1
MAV_STATE_ACTIVE = 4
BATT_WARN_PCT = 30
MIN_FIX = 3


def _r(v, nd: int):
    return None if v is None else round(float(v), nd)


def companion_label(status: int | None) -> str | None:
    if status is None:
        return None
    return "active" if status == MAV_STATE_ACTIVE else "standby"


def drone_warnings(d, s: VehicleState | None, batt_return_pct: int = BATT_WARN_PCT) -> list[str]:
    if s is None:
        return ["no data yet"]
    w = []
    st = s.link_status
    if st == LinkStatus.SYSID_MISMATCH:
        w.append(f"SYSID MISMATCH: radio shows sysid {s.sysid_seen}, expected {d.sysid}; drone will not be commanded")
    elif st == LinkStatus.PORT_ERROR:
        w.append(f"port error on {d.connection} (unplugged or busy?)")
    elif st == LinkStatus.CONNECTING:
        w.append("waiting for heartbeat")
    elif st == LinkStatus.LOST:
        w.append("LINK LOST" if s.link_age_s is None else f"LINK LOST ({s.link_age_s:.0f} s)")
    elif st == LinkStatus.STALE:
        w.append("link stale" if s.link_age_s is None else f"link stale ({s.link_age_s:.1f} s)")
    if st in (LinkStatus.OK, LinkStatus.STALE):
        if s.gps_fix < MIN_FIX:
            w.append(f"no 3D GPS fix (fix {s.gps_fix})")
        if 0 <= s.batt_pct < batt_return_pct:
            w.append(f"battery low ({s.batt_pct}%)")
        if s.rc_present and s.rc_healthy is False:
            w.append("RC failsafe (transmitter off?)")
        if d.role == "scout" and s.companion_status is not None and s.companion_status != MAV_STATE_ACTIVE:
            w.append("companion standby (no FC data)")
    if s.foreign_hb_count:
        w.append(f"{s.foreign_hb_count} heartbeats from another autopilot on this radio")
    return w


def drone_section(d, pub: PublishedState, videos: dict | None) -> dict:
    s: VehicleState | None = pub.snaps.get(d.id)
    checklist = pub.checklists.get(d.id)
    status = s.link_status.value if s else LinkStatus.CONNECTING.value
    trail = [[_r(a, 7), _r(b, 7)] for a, b in pub.trails.get(d.id, ())]
    video = (videos or {}).get(d.id)
    if video is not None and hasattr(video, "status_dict"):
        vid = video.status_dict()
    else:
        vid = {"configured": d.video_url is not None, "status": None, "last_frame_age_s": None,
               "has_detection": False}
    return {
        "id": d.id, "name": d.name, "role": d.role, "sysid": d.sysid, "color": d.color,
        "link": {"status": status, "age_s": _r(s.link_age_s, 2) if s else None, "connection": d.connection,
                 "sysid_seen": s.sysid_seen if s else None, "stale": status != LinkStatus.OK.value,
                 "companion_age_s": _r(s.companion_age_s, 2) if s else None,
                 "companion_status": companion_label(s.companion_status) if s and d.role == "scout" else None,
                 "foreign_hb_count": s.foreign_hb_count if s else 0},
        "rc": {"present": s.rc_present if s else None, "healthy": s.rc_healthy if s else None},
        "pos": {"lat": _r(s.lat, 7) if s else None, "lon": _r(s.lon, 7) if s else None,
                "alt_rel_m": _r(s.alt_rel_m, 2) if s and s.lat is not None else None,
                "heading_deg": _r(s.heading_deg, 1) if s else None,
                "groundspeed_mps": _r(s.groundspeed_mps, 2) if s else None,
                "age_s": _r(s.pos_age_s, 2) if s else None},
        "home": [_r(s.home[0], 7), _r(s.home[1], 7)] if s and s.home else None,
        "mode": s.mode if s else None, "armed": bool(s.armed) if s else False,
        "landed_state": s.landed_state if s else None, "fw": s.fw_version if s else None,
        "battery": {"pct": s.batt_pct if s and s.batt_pct >= 0 else None,
                    "volt": _r(s.batt_v, 2) if s and s.batt_v >= 0 else None},
        "gps": {"fix": s.gps_fix if s else None, "sats": s.sats if s else None, "hdop": _r(s.hdop, 2) if s else None},
        "phase": pub.scout.phase.value if d.role == "scout" and pub.scout else None,
        "health": pub.health.get(d.id, "lost"), "commandable": bool(pub.commandable.get(d.id, False)),
        "hold": pub.deconf.holds.get(d.id) if pub.deconf else None,
        "kits": {"total": d.kit_capacity, "left": d.kit_capacity},
        "job": None, "queue": [],
        "warnings": drone_warnings(d, s, pub.settings.get("batt_return_pct", BATT_WARN_PCT)), "trail": trail,
        "checklist": [i.to_dict() for i in checklist.items] if checklist else [],
        "video": vid,
    }


def mission_section(pub: PublishedState) -> dict:
    m = pub.mission
    mf = pub.mission_file
    limit = pub.settings.get("time_limit_s")
    reserve = pub.settings.get("recall_reserve_s")
    end = m.since if m.state == MissionState.COMPLETE else pub.t
    return {"state": m.state.value, "since_s": _r(pub.t - m.since, 1), "reason": m.reason,
            "elapsed_s": _r(end - m.start_t, 1) if m.start_t is not None else None,
            "time_limit_s": limit, "recall_at_s": limit - reserve if limit is not None and reserve is not None else None,
            "countdown_s": _r(max(0.0, m.countdown_end - pub.t), 1) if m.countdown_end is not None else None,
            "settings_locked": pub.settings_locked, "session_dir": pub.session_dir,
            "allowed_actions": list(pub.allowed_actions),
            "file": {"name": getattr(mf, "name", None), "format": getattr(mf, "source_format", None),
                     "area_m2": _r(getattr(mf, "area_m2", None), 1), "warnings": list(getattr(mf, "warnings", ()))}}


def _ll_list(points) -> list:
    return [[_r(a, 7), _r(b, 7)] for a, b in points]


def plan_section(pub: PublishedState) -> dict:
    p = pub.plan
    out = {"boundary": [], "fence": [], "safe": [], "scout_path": [], "pad": None,
           "estimates": {"scout_time_s": None, "path_m": None, "swath_m": None, "spacing_m": None,
                         "trigger_m": None, "photos": None},
           "validation": {"errors": [], "warnings": []}}
    if p is None:
        if pub.mission_file is not None:
            out["boundary"] = _ll_list(pub.mission_file.boundary_ll)
        if pub.plan_error:
            out["validation"]["errors"] = [{"code": pub.plan_error["code"], "message": pub.plan_error["message"]}]
        return out
    a, s = p.areas, p.scout
    out.update({
        "boundary": _ll_list(a.boundary_ll), "fence": _ll_list(a.fence_ll), "safe": _ll_list(a.safe_ll),
        "scout_path": _ll_list(s.path_ll), "pad": [_r(p.pad_ll[0], 7), _r(p.pad_ll[1], 7)] if p.pad_ll else None,
        "estimates": {"scout_time_s": _r(s.est_time_s, 1), "path_m": _r(s.length_m, 1), "swath_m": _r(s.swath_m, 2),
                      "spacing_m": _r(s.spacing_m, 2), "trigger_m": _r(s.trigger_m, 2), "photos": s.est_photos},
        "validation": {"errors": [{"code": e.rule, "message": e.message} for e in p.validation.errors],
                       "warnings": [{"code": w.rule, "message": w.message} for w in p.validation.warnings]},
    })
    return out


def pad_section(pub: PublishedState) -> dict:
    if not pub.deconf:
        return {"holder": None, "holder_kind": None, "queue": []}
    pad = pub.deconf.pad
    return {"holder": pad.holder, "holder_kind": pad.holder_kind,
            "queue": [{"drone": drone, "kind": kind, "wait_s": _r(max(0, pub.t - requested), 1)}
                      for drone, kind, requested in pad.queue]}


def conflict_section(pub: PublishedState) -> dict:
    active = [{"a": c.a, "b": c.b, "horiz_m": _r(c.horiz_m, 2), "vert_m": _r(c.vert_m, 2),
               "yielder": c.yielder} for c in pub.deconf.conflicts] if pub.deconf else []
    recent = [dict(e) for e in pub.events if e.get("source") == "deconfliction"
              and e.get("data", {}).get("kind") in ("conflict", "conflict_end")]
    return {"active": active, "recent": recent}


def progress_section(pub: PublishedState, cfg) -> dict:
    return {"coverage_pct": 0, "survey_progress_pct": 0, "found": 0, "confirmed": 0, "delivered": 0,
            "kits_left": sum(d.kit_capacity for d in cfg.drones), "complete": pub.mission.state == MissionState.COMPLETE,
            "unaccounted": list(pub.progress.get("unaccounted", ()))}


def reports_section(pub: PublishedState) -> dict:
    r = dict(pub.board_stats.get("reports", {})) if pub.board_stats else {}
    keys = ("accepted", "duplicate", "stale", "rejected", "ignored", "known_count_remote")
    return {k: int(r.get(k, 0)) for k in keys}


def operator_log_section(pub: PublishedState) -> list[dict]:
    out = []
    for e in pub.operator_log:
        e = dict(e)
        out.append({"t_wall": e.get("t_wall", ""), "action": e.get("action", ""), "ok": bool(e.get("ok", False)),
                    "message": e.get("message", ""), "op_id": e.get("op_id")})
    return out


def build(pub: PublishedState, cfg, videos: dict | None = None) -> dict[str, Any]:
    drones = [drone_section(d, pub, videos) for d in cfg.drones]
    # fleet-level banner: one line per drone whose link is not OK (details stay on the drone card)
    warnings = [f"{d['name']}: link {d['link']['status']}" for d in drones if d["link"]["stale"]]
    if pub.deconf:
        warnings.extend(pub.deconf.warnings)
    warnings.extend(f"{did}: unaccounted for" for did in pub.progress.get("unaccounted", ()))
    return {
        "schema": SCHEMA, "t": _r(pub.t, 3), "wall": pub.wall,
        "mission": mission_section(pub),
        "plan": plan_section(pub),
        "drones": drones,
        "diagnostics": {**summary(pub.checklists), "placement": pub.placement},
        "survivors": [],
        "deliveries": list(pub.deliveries),
        "pad": pad_section(pub),
        "conflicts": conflict_section(pub),
        "progress": progress_section(pub, cfg),
        "reports": reports_section(pub),
        "operator_log": operator_log_section(pub),
        "events": [dict(e) for e in pub.events],
        "warnings": warnings,
    }
