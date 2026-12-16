"""Preflight: per-drone checklist, FC parameters and uploads (design section 12 + review fix #13; brief task 7).

Pure: PARAM_ALIASES, candidate_order, mavlink_channel_of, compute_params, check_state, companion_item,
forwarding_check. I/O (prepare threads only): resolve_param_names, prepare_drone, prepare_fleet.

Parameter names are chosen by PRESENCE on the connected FC (authoritative), never by version string:
RTL_ALT (cm, ArduCopter <= 4.6) vs RTL_ALT_M (m, 4.7+), WPNAV_SPEED (cm/s) vs WP_SPD (m/s), SYSID_MYGCS vs
MAV_GCS_SYSID, SRn_* vs MAVn_* stream rates. `probe_param_errors()` tells whether the FC answers unknown names
with PARAM_ERROR (4.7+): then a timeout is a lost reply (retried once, then the item fails "param read timed
out"), never absence. On silent firmware (<= 4.6) a timeout counts as absent and old names are tried first
(review fix #13); a name that is not resolved `ok` is never written, so a lost reply fails safe ("not found").

prepare_drone order: state checks -> probe/resolve -> forwarding (scout) -> params (read back) -> fence upload
(type 1, count verified) -> survey mission (scout, type 0, count verified) -> servo hold verify (delivery) ->
companion (scout, last, after the stream rates are written). Failed initial state checks, forwarding, parameters or uploads
skip the remaining steps. Ready only when every item on every drone is pass or warn.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Iterable

import os
os.environ.setdefault("MAVLINK20", "1")
import mission_io  # noqa: E402  (pymavlink builders for fence/mission items)
from shapely.geometry import Point, Polygon  # noqa: E402

from gcs.planner import scout_mission_items  # noqa: E402
from gcs.settings import drone_key  # noqa: E402
from gcs.vehicle import LinkStatus  # noqa: E402

log = logging.getLogger("gcs.preflight")

MAV_STATE_ACTIVE = 4
COMPANION_MAX_AGE_S = 3.0
COMPANION_WAIT_S = 5.0
SERVO_VERIFY_S = 3.0
SERVO_TOL = 10
FENCE_MARGIN_M = 2.0

# logical name -> [(param name template, scale from metres / m s^-1)], NEW names first (4.7+), then OLD (<= 4.6)
PARAM_ALIASES: dict[str, list[tuple[str, float]]] = {
    "rtl_alt": [("RTL_ALT_M", 1.0), ("RTL_ALT", 100.0)],
    "rtl_alt_final": [("RTL_ALT_FINAL_M", 1.0), ("RTL_ALT_FINAL", 100.0)],
    "rtl_climb_min": [("RTL_CLIMB_MIN_M", 1.0), ("RTL_CLIMB_MIN", 100.0)],
    "wp_speed": [("WP_SPD", 1.0), ("WPNAV_SPEED", 100.0)],
    "gcs_sysid": [("MAV_GCS_SYSID", 1.0), ("SYSID_MYGCS", 1.0)],
    "this_sysid": [("MAV_SYSID", 1.0), ("SYSID_THISMAV", 1.0)],                     # read-only check
    # companion stream rates (scout). {c} = MAVLink channel of SERIAL2 (SRn_), {c1} = c + 1 (MAVn_)
    "stream_position": [("MAV{c1}_POSITION", 1.0), ("SR{c}_POSITION", 1.0)],
    "stream_extra1": [("MAV{c1}_EXTRA1", 1.0), ("SR{c}_EXTRA1", 1.0)],
    "stream_ext_stat": [("MAV{c1}_EXT_STAT", 1.0), ("SR{c}_EXT_STAT", 1.0)],
    "stream_extra3": [("MAV{c1}_EXTRA3", 1.0), ("SR{c}_EXTRA3", 1.0)],
    # forwarding options (scout, read-only). {k} = serial port number, {ch1} = that port's channel + 1
    "fwd_options": [("MAV{ch1}_OPTIONS", 1.0), ("SERIAL{k}_OPTIONS", 1.0)],
    # same name on every supported firmware (presence still checked before writing)
    "serial_protocol": [("SERIAL{k}_PROTOCOL", 1.0)],
    "fence_enable": [("FENCE_ENABLE", 1.0)],
    "fence_type": [("FENCE_TYPE", 1.0)],
    "fence_action": [("FENCE_ACTION", 1.0)],
    "fence_alt_max": [("FENCE_ALT_MAX", 1.0)],
    "fence_margin": [("FENCE_MARGIN", 1.0)],
    "rtl_cone_slope": [("RTL_CONE_SLOPE", 1.0)],
    "fs_gcs_enable": [("FS_GCS_ENABLE", 1.0)],
    "fs_gcs_timeout": [("FS_GCS_TIMEOUT", 1.0)],
    "batt_fs_low_act": [("BATT_FS_LOW_ACT", 1.0)],
    "batt_fs_crt_act": [("BATT_FS_CRT_ACT", 1.0)],
    "batt_low_volt": [("BATT_LOW_VOLT", 1.0)],
    "batt_crt_volt": [("BATT_CRT_VOLT", 1.0)],
    "servo_function": [("SERVO{n}_FUNCTION", 1.0)],
    "servo_min": [("SERVO{n}_MIN", 1.0)],
    "servo_max": [("SERVO{n}_MAX", 1.0)],
    "servo_trim": [("SERVO{n}_TRIM", 1.0)],
}
STREAM_RATES = {"stream_position": 10.0, "stream_extra1": 10.0, "stream_ext_stat": 2.0, "stream_extra3": 2.0}
SERVO_FIELDS = ("servo_function", "servo_min", "servo_max", "servo_trim")
COMMON_LOGICAL = ("rtl_alt", "rtl_alt_final", "rtl_climb_min", "wp_speed", "gcs_sysid", "this_sysid",
                  "fence_enable", "fence_type", "fence_action", "fence_alt_max", "fence_margin", "rtl_cone_slope",
                  "fs_gcs_enable", "fs_gcs_timeout", "batt_fs_low_act", "batt_fs_crt_act")


@dataclass(frozen=True)
class CheckItem:
    id: str
    label: str
    status: str             # pass | fail | warn | pending | skip
    detail: str = ""

    def to_dict(self) -> dict:
        return {"id": self.id, "label": self.label, "status": self.status, "detail": self.detail}


@dataclass(frozen=True)
class DroneChecklist:
    drone_id: str
    items: tuple[CheckItem, ...]
    passed: bool

    def to_dict(self) -> dict:
        return {"drone_id": self.drone_id, "passed": self.passed, "items": [i.to_dict() for i in self.items]}


@dataclass(frozen=True)
class Resolved:
    logical: str
    name: str | None
    scale: float
    status: str             # ok | absent | timeout
    value: float | None
    tried: tuple[str, ...] = ()

    def failure_detail(self) -> str:
        names = "/".join(self.tried) or self.name or self.logical
        if self.status == "timeout":
            return f"param read timed out: {names}"
        return f"param {names} not found"


def checklist_of(drone_id: str, items: Iterable[CheckItem]) -> DroneChecklist:
    items = tuple(items)
    return DroneChecklist(drone_id, items, passed=bool(items) and all(i.status in ("pass", "warn") for i in items))


# ---------------------------------------------------------------------------------------------- pure helpers
def mavlink_channel_of(serial_protocols: dict, port: int) -> int | None:
    """MAVLink channel number of SERIAL<port>: count of lower-numbered SERIALk with PROTOCOL 1/2. None if the
    port itself is not MAVLink."""
    if serial_protocols.get(port) not in (1, 2, 1.0, 2.0):
        return None
    return sum(1 for k, v in serial_protocols.items() if k < port and v in (1, 2, 1.0, 2.0))


def candidate_order(logical: str, param_error_capable: bool | None) -> list[tuple[str, float]]:
    """New names first on PARAM_ERROR-capable firmware (4.7+), old names first on silent firmware."""
    cands = list(PARAM_ALIASES[logical])
    return cands if param_error_capable else cands[::-1]


def servo_channels(drone) -> tuple[int, ...]:
    if drone.servo is None:
        return ()
    if drone.servo.kit_channels:
        return tuple(dict.fromkeys(int(c) for c in drone.servo.kit_channels))
    return (int(drone.servo.channel),)


def logical_names(drone) -> list[str]:
    """Resolution keys for one drone; '<logical>@<n>' for per-channel servo params."""
    names = list(COMMON_LOGICAL)
    if drone.battery_cells > 0:
        names += ["batt_low_volt", "batt_crt_volt"]
    for ch in servo_channels(drone):
        names += [f"{f}@{ch}" for f in SERVO_FIELDS]
    if drone.role == "scout":
        names += list(STREAM_RATES)
    return names


def compute_params(drone, settings: dict, resolved: dict, *, gcs_sysid: int = 255
                   ) -> tuple[dict[str, float], list[CheckItem]]:
    """Values to write (FC param name -> value in the FC's unit) and fail/warn items. Never writes a name that
    is not resolved `ok`."""
    s = settings
    rtl = float(s[drone_key(drone.id, "rtl_alt_m")])
    speed = float(s["scout_speed_mps"] if drone.role == "scout" else s["delivery_speed_mps"])
    want: list[tuple[str, float, str]] = [            # (key, value in metres/SI, "required" | warn message)
        ("fence_enable", 1, "required"), ("fence_type", 5, "required"), ("fence_action", 1, "required"),
        ("fence_alt_max", float(s["ceiling_m"]), "required"), ("fence_margin", FENCE_MARGIN_M, "required"),
        ("wp_speed", speed, "required"), ("rtl_alt", rtl, "required"),
        ("rtl_alt_final", 0.0 if s["rtl_auto_land"] else rtl, "required"),
        ("rtl_climb_min", 0.0, "climb-minimum parameter not found; left unchanged"),
        ("rtl_cone_slope", 0.0, "RTL_CONE_SLOPE not found: return altitude may drop near home"),
        ("fs_gcs_enable", 1 if s["fs_gcs_action"] == "RTL" else 5, "required"),
        ("fs_gcs_timeout", float(s["fs_gcs_timeout_s"]), "firmware uses fixed GCS timeout"),
        ("gcs_sysid", float(gcs_sysid), "required"),
        ("batt_fs_low_act", 2, "required"), ("batt_fs_crt_act", 1, "required"),
    ]
    items: list[CheckItem] = []
    if drone.battery_cells > 0:
        want += [("batt_low_volt", round(drone.battery_cells * float(s["batt_low_cell_v"]), 3), "required"),
                 ("batt_crt_volt", round(drone.battery_cells * float(s["batt_crit_cell_v"]), 3), "required")]
    else:
        items.append(CheckItem("param:batt_volt", "Battery voltage failsafe", "warn",
                               "battery_cells = 0 in gcs_config.json: voltage thresholds left unchanged"))
    if drone.servo is not None:
        hold, rel = int(drone.servo.hold_pwm), int(drone.servo.release_pwm)
        lo, hi = max(800, min(hold, rel) - 50), min(2200, max(hold, rel) + 50)
        for ch in servo_channels(drone):
            want += [(f"servo_function@{ch}", 0, "required"), (f"servo_min@{ch}", lo, "required"),
                     (f"servo_max@{ch}", hi, "required"), (f"servo_trim@{ch}", hold, "required")]
    if drone.role == "scout":
        want += [(k, v, "required") for k, v in STREAM_RATES.items()]

    writes: dict[str, float] = {}
    for key, value, need in want:
        r = resolved.get(key)
        if r is not None and r.status == "ok":
            writes[r.name] = round(float(value) * r.scale, 6)
            continue
        if need == "required" or (r is not None and r.status == "timeout"):
            detail = r.failure_detail() if r is not None else f"param {key} not found"
            items.append(CheckItem(f"param:{key}", f"Param {key}", "fail", detail))
        else:
            items.append(CheckItem(f"param:{key}", f"Param {key}", "warn", need))
    r = resolved.get("this_sysid")
    if r is None or r.status != "ok":
        detail = r.failure_detail() if r else "param MAV_SYSID/SYSID_THISMAV not found"
        items.append(CheckItem("param:this_sysid", "Vehicle sysid param", "fail", detail))
    elif r.value != drone.sysid:
        items.append(CheckItem("param:this_sysid", "Vehicle sysid param", "fail",
                               f"{r.name} = {r.value:g}, expected {drone.sysid}"))
    return writes, items


def companion_item(snap, settings: dict) -> CheckItem:
    status = "fail" if settings.get("require_companion", True) else "warn"
    age, st = snap.companion_age_s, snap.companion_status
    if age is None or age > COMPANION_MAX_AGE_S:
        return CheckItem("companion", "Companion", status,
                         "no companion heartbeat forwarded" + ("" if age is None else f" for {age:.1f} s")
                         + f" (max {COMPANION_MAX_AGE_S:g} s)")
    if st != MAV_STATE_ACTIVE:
        return CheckItem("companion", "Companion", status, "companion has no FC data (stream rates?)")
    return CheckItem("companion", "Companion", "pass", f"active, heartbeat {age:.1f} s ago")


def _fence_poly(plan):
    f = plan.areas.frame
    return Polygon([f.to_xy(la, lo) for la, lo in plan.areas.fence_ll])


def check_state(snap, drone, settings: dict, plan, *, include_companion: bool = True) -> list[CheckItem]:
    """State items from one VehicleState snapshot (pure)."""
    s = settings
    items = []
    st = snap.link_status
    if st == LinkStatus.OK and snap.sysid_seen == drone.sysid:
        if snap.foreign_hb_count > 0:
            items.append(CheckItem("link", "Link and sysid", "warn",
                                   f"{snap.foreign_hb_count} heartbeats from another autopilot on this radio"))
        else:
            items.append(CheckItem("link", "Link and sysid", "pass", f"sysid {drone.sysid}, {snap.link_age_s:.1f} s"))
    elif st == LinkStatus.SYSID_MISMATCH:
        items.append(CheckItem("link", "Link and sysid", "fail",
                               f"SYSID MISMATCH: radio shows sysid {snap.sysid_seen}, expected {drone.sysid}"))
    else:
        items.append(CheckItem("link", "Link and sysid", "fail", f"link {st.value}"))
    gps_ok = snap.gps_fix >= 3 and snap.sats >= s["min_gps_sats"] and snap.hdop <= s["max_hdop"]
    items.append(CheckItem("gps", "GPS", "pass" if gps_ok else "fail",
                           f"fix {snap.gps_fix} (min 3), {snap.sats} sats (min {s['min_gps_sats']}), hdop {snap.hdop:.1f} "
                           f"(max {s['max_hdop']:g})"))
    if snap.batt_pct < 0:
        items.append(CheckItem("battery", "Battery", "fail", "battery monitor not configured"))
    else:
        ok = snap.batt_pct >= s["batt_min_start_pct"]
        items.append(CheckItem("battery", "Battery", "pass" if ok else "fail",
                               f"{snap.batt_pct}% (min {s['batt_min_start_pct']}%)"))
    items.append(CheckItem("disarmed", "Disarmed", "fail" if snap.armed else "pass",
                           "armed: disarm before Prepare" if snap.armed else ""))
    items.append(CheckItem("home", "Home position", "pass" if snap.home else "fail",
                           "" if snap.home else "no HOME_POSITION yet"))
    if snap.lat is None or snap.lon is None or plan is None:
        items.append(CheckItem("in_fence", "Inside geofence", "fail", "no position"))
        items.append(CheckItem("near_pad", "On the pad", "warn", "no position"))
    else:
        x, y = plan.areas.frame.to_xy(snap.lat, snap.lon)
        inside = _fence_poly(plan).covers(Point(x, y))
        items.append(CheckItem("in_fence", "Inside geofence", "pass" if inside else "fail",
                               "" if inside else "drone is outside the fence: it cannot arm"))
        if plan.pad_xy is None:
            items.append(CheckItem("near_pad", "On the pad", "warn", "pad not known"))
        else:
            d = math.hypot(x - plan.pad_xy[0], y - plan.pad_xy[1])
            near = d <= s["pad_radius_m"]
            items.append(CheckItem("near_pad", "On the pad", "pass" if near else "warn",
                                   f"{d:.1f} m from the pad centre (radius {s['pad_radius_m']:g} m)"))
    if snap.rc_present and snap.rc_healthy is False:
        items.append(CheckItem("rc_failsafe", "RC receiver", "warn" if s["rtl_auto_land"] else "fail",
                               "RC failsafe active: RTL will land instead of hovering; landing will not be "
                               "sequenced"))
    elif snap.rc_present:
        items.append(CheckItem("rc_failsafe", "RC receiver", "pass", "RC receiver healthy"))
    else:
        items.append(CheckItem("rc_failsafe", "RC receiver", "pass", "no RC receiver reported"))
    if include_companion and drone.role == "scout":
        items.append(companion_item(snap, s))
    return items


def forwarding_check(values: dict, fw_new: bool) -> CheckItem:
    """Scout forwarding: SERIAL1/2_PROTOCOL in {1, 2}; options without NO_FORWARD/UNICAST (MAVn_OPTIONS bits 1
    and 4, 4.7+/4.8+) or 'don't forward' (SERIALn_OPTIONS bit 10, <= 4.6). values: param name -> value|None."""
    bad = []
    for name in ("SERIAL1_PROTOCOL", "SERIAL2_PROTOCOL"):
        v = values.get(name)
        if v is None:
            bad.append(f"could not read {name}")
        elif int(round(v)) not in (1, 2):
            bad.append(f"{name} = {v:g} (must be 1 or 2, MAVLink)")
    protocols = {0: values.get("SERIAL0_PROTOCOL", 2), 1: values.get("SERIAL1_PROTOCOL"),
                 2: values.get("SERIAL2_PROTOCOL")}
    for port in (1, 2):
        channel = mavlink_channel_of(protocols, port)
        if channel is None:
            continue
        candidates = [tmpl.format(k=port, ch1=channel + 1) for tmpl, _ in candidate_order("fwd_options", fw_new)]
        name = next((n for n in candidates if n in values), candidates[0])
        v = values.get(name)
        if v is None:
            bad.append(f"could not read {name}")
            continue
        # Apply the mask for the resolved alias on each port.
        modern = name.startswith("MAV")
        mask = (2 | 16) if modern else 1024
        if int(round(v)) & mask:
            what = "NO_FORWARD/UNICAST bit set" if modern else "bit 10 (don't forward) set"
            bad.append(f"{name} = {int(round(v))}: {what}")
    if bad:
        return CheckItem("forwarding", "Companion forwarding", "fail", "; ".join(bad))
    return CheckItem("forwarding", "Companion forwarding", "pass",
                     ", ".join(f"{k}={int(round(v))}" for k, v in sorted(values.items())))


# ---------------------------------------------------------------------------------------------- I/O
def resolve_param_names(link, logical: Iterable[str], subst: dict | None = None) -> dict[str, Resolved]:
    """Resolve logical names to the FC's parameter names by presence (tri-state reads, section 12)."""
    capable = link.param_error_capable
    subst = dict(subst or {})
    out: dict[str, Resolved] = {}
    for key in logical:
        base = key.split("@")[0]
        sub = dict(subst)
        if "@" in key:
            sub["n"] = int(key.split("@")[1])
        tried: list[str] = []
        res = None
        for tmpl, scale in candidate_order(base, capable):
            name = tmpl.format(**sub)
            tried.append(name)
            r = link.get_param(name)
            if r.status == "timeout" and capable:
                r = link.get_param(name)           # lost reply on a PARAM_ERROR-capable FC: retry once
                if r.status == "timeout":
                    res = Resolved(key, name, scale, "timeout", None, tuple(tried))
                    break
            if r.status == "ok":
                res = Resolved(key, name, scale, "ok", r.value, tuple(tried))
                break
            # absent (or a timeout on silent firmware): next candidate
        out[key] = res or Resolved(key, None, 1.0, "absent", None, tuple(tried))
    return out


class _Progress:
    def __init__(self, drone, planned: list[tuple[str, str]], on_progress):
        self.drone, self.on_progress = drone, on_progress
        self.items: list[CheckItem] = []
        self.planned = planned                   # remaining (id, label) steps, shown as pending

    def add(self, *items: CheckItem) -> None:
        for it in items:
            self.items.append(it)
            self.planned = [p for p in self.planned if p[0] != it.id]
        self.report()

    def report(self) -> None:
        if self.on_progress:
            pending = [CheckItem(i, label, "pending") for i, label in self.planned]
            try:
                self.on_progress(self.drone.id, checklist_of(self.drone.id, self.items + pending))
            except Exception:
                log.exception("prepare progress callback failed")

    def skip_rest(self, why: str) -> None:
        for i, label in self.planned:
            self.items.append(CheckItem(i, label, "skip", why))
        self.planned = []
        self.report()

    def done(self) -> DroneChecklist:
        return checklist_of(self.drone.id, self.items)


def _upload(link, items: list, mission_type: int) -> tuple[bool, str]:
    if not link.clear_items(mission_type):
        log.warning("%s: clear of mission type %d not acknowledged", link.cfg.id, mission_type)
    if not link.upload_items(items, mission_type):
        return False, "upload not accepted"
    n = link.count_items(mission_type)
    if n != len(items):
        return False, f"count mismatch: FC reports {n}, sent {len(items)}"
    return True, f"{len(items)} items, count verified"


def prepare_drone(link, drone, settings: dict, plan, *, gcs_sysid: int = 255,
                  on_progress: Callable[[str, DroneChecklist], None] | None = None) -> tuple[DroneChecklist, dict]:
    """Run the whole checklist for one drone (prepare thread). Returns (checklist, params_before)."""
    scout = drone.role == "scout"
    planned = ([("forwarding", "Companion forwarding")] if scout else []) + [("params", "Parameters"),
                                                                             ("fence", "Fence upload")]
    planned += [("mission", "Survey mission upload"), ("companion", "Companion")] if scout else \
        [("servo", "Servo hold")]
    pr = _Progress(drone, planned, on_progress)
    before: dict[str, float] = {}
    try:
        state = check_state(link.snapshot(), drone, settings, plan, include_companion=False)
        pr.add(*state)
        failed_checks = [item.label for item in state if item.status == "fail"]
        if failed_checks:
            pr.skip_rest("skipped: failed state checks: " + ", ".join(failed_checks))
            return pr.done(), before
        cap = link.probe_param_errors()
        if cap is None:
            pr.add(CheckItem("params", "Parameters", "fail", "link down"))
            pr.skip_rest("skipped: earlier step failed")
            return pr.done(), before
        subst: dict = {}
        if scout:
            prot = {}
            missing = []
            for k in (0, 1, 2):
                r = resolve_param_names(link, ["serial_protocol"], {"k": k})["serial_protocol"]
                prot[k] = r.value if r.status == "ok" else None
                if r.status == "ok":
                    before[r.name] = r.value
                else:
                    missing.append(r.failure_detail())
            c = mavlink_channel_of(prot, 2)
            ch_radio = mavlink_channel_of(prot, 1)
            values = {f"SERIAL{k}_PROTOCOL": v for k, v in prot.items()}
            if not missing and c is not None and ch_radio is not None:
                subst = {"c": c, "c1": c + 1}
                for port, ch in ((1, ch_radio), (2, c)):
                    r = resolve_param_names(link, ["fwd_options"], {"k": port, "ch1": ch + 1})["fwd_options"]
                    if r.status == "ok":
                        before[r.name] = r.value
                        values[r.name] = r.value
                    else:
                        missing.append(r.failure_detail())
            if missing:
                item = CheckItem("forwarding", "Companion forwarding", "fail", "; ".join(missing))
            else:
                item = forwarding_check(values, cap)
            pr.add(item)
            if item.status == "fail":
                pr.skip_rest("skipped: earlier step failed")
                return pr.done(), before
        resolved = resolve_param_names(link, logical_names(drone), subst)
        for r in resolved.values():
            if r.status == "ok" and r.name not in before:
                before[r.name] = r.value
        writes, issues = compute_params(drone, settings, resolved, gcs_sysid=gcs_sysid)
        fails = [i for i in issues if i.status == "fail"]
        warns = [i for i in issues if i.status == "warn"]
        if fails:
            pr.add(CheckItem("params", "Parameters", "fail", "; ".join(i.detail for i in fails)))
            pr.skip_rest("skipped: earlier step failed")
            return pr.done(), before
        for name, value in writes.items():
            if not link.set_param(name, value):
                pr.add(CheckItem("params", "Parameters", "fail", f"could not set {name}"))
                pr.skip_rest("skipped: earlier step failed")
                return pr.done(), before
        shown = ", ".join(f"{n}={v:g}" for n, v in writes.items()
                          if n.startswith(("RTL_ALT", "WP", "FENCE_ALT", "FS_GCS")))
        detail = f"{len(writes)} written and read back ({shown})"
        if warns:
            detail += "; " + "; ".join(i.detail for i in warns)
        pr.add(CheckItem("params", "Parameters", "warn" if warns else "pass", detail))
        ok, d = _upload(link, mission_io.fence_items(list(plan.areas.fence_ll)), mission_io.MT_FENCE)
        pr.add(CheckItem("fence", "Fence upload", "pass" if ok else "fail", d))
        if not ok:
            pr.skip_rest("skipped: earlier step failed")
            return pr.done(), before
        if scout:
            ok, d = _upload(link, scout_mission_items(plan), mission_io.MT_MISSION)
            pr.add(CheckItem("mission", "Survey mission upload", "pass" if ok else "fail", d))
            if not ok:
                pr.skip_rest("skipped: earlier step failed")
                return pr.done(), before
            end = time.monotonic() + COMPANION_WAIT_S
            item = companion_item(link.snapshot(), settings)
            while item.status != "pass" and time.monotonic() < end:
                time.sleep(0.25)
                item = companion_item(link.snapshot(), settings)
            pr.add(item)
        else:
            pr.add(_servo_hold(link, drone))
    except Exception as e:                       # any exception: fail with the text, never kill the thread
        log.exception("%s: prepare failed", drone.id)
        pr.add(CheckItem("error", "Prepare", "fail", f"{type(e).__name__}: {e}"))
        pr.skip_rest("skipped: earlier step failed")
    return pr.done(), before


def _servo_hold(link, drone) -> CheckItem:
    hold = int(drone.servo.hold_pwm)
    bad = []
    for ch in servo_channels(drone):
        if not link.set_servo(ch, hold).accepted:
            bad.append(f"SERVO{ch} hold command not acknowledged")
            continue
        end = time.monotonic() + SERVO_VERIFY_S
        seen = None
        while time.monotonic() < end:
            seen = link.snapshot().servo_pwm[ch - 1]
            if abs(seen - hold) <= SERVO_TOL:
                break
            time.sleep(0.1)
        else:
            bad.append(f"SERVO{ch} output {seen} not at hold {hold}")
    if bad:
        return CheckItem("servo", "Servo hold", "fail", "; ".join(bad))
    return CheckItem("servo", "Servo hold", "pass", f"hold {hold} us on channel(s) "
                     + ", ".join(str(c) for c in servo_channels(drone)))


def prepare_fleet(fleet, cfg, settings: dict, plan, on_progress: Callable[[str, DroneChecklist], None] | None = None
                  ) -> tuple[dict[str, DroneChecklist], dict[str, dict]]:
    """One prepare thread per drone, joined. Returns (checklists, params_before) by drone id."""
    out: dict[str, tuple] = {}
    lock = threading.Lock()

    def run(d):
        res = prepare_drone(fleet.links[d.id], d, settings, plan, gcs_sysid=cfg.gcs.sysid, on_progress=on_progress)
        with lock:
            out[d.id] = res

    threads = [threading.Thread(target=run, args=(d,), daemon=True, name=f"prepare-{d.id}") for d in cfg.drones]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    checklists = {d.id: out[d.id][0] if d.id in out else
                  checklist_of(d.id, [CheckItem("error", "Prepare", "fail", "prepare thread died")])
                  for d in cfg.drones}
    params = {d.id: out[d.id][1] if d.id in out else {} for d in cfg.drones}
    return checklists, params
