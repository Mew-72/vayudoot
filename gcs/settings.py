"""Mission settings: typed schema, field validation, cross-check rules, presets and the lockable store
(design section 10 + review fixes #4 and #16; brief task 5).

Every altitude, speed, margin, separation distance, battery threshold, the time limit and the kits per drone
are settings here (not code constants), editable in the GCS settings tab ONLY before Start: the orchestrator
locks the store on READY -> COUNTDOWN.

- Field errors (wrong type, out of range, unknown key) reject the whole update: nothing is applied.
- Cross-check errors (rules R1..R13) do not block saving (the operator fixes fields one at a time) but block
  Prepare/Ready. Warnings (R3 hover, R14) are shown only.
Pure functions apart from SettingsStore (thread-safe, copy-on-read) and its preset file I/O.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import threading
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

BUILTIN_PRESET_DIR = Path(__file__).resolve().parent / "presets"
PRESET_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
FIELD_RULES = frozenset({"type", "range", "choice", "unknown_key"})
WP_ACCEL_MPS2 = 2.5           # ~ArduCopter default WP acceleration (R4)
GPS_ERROR_M = 2.0             # R4 allowance for position error

# rule number -> rule id (used in Issue.rule, tests and docs/CONFIG.md)
RULE_IDS = {
    "R1": "layer_gap", "R2": "ceiling", "R3": "drop_below_layers", "R4": "stopping_margin", "R5": "rtl_staggered",
    "R6": "pad_below_layers", "R7": "link_vs_fs", "R8": "battery_order", "R9": "time_budget",
    "R10": "clearance_vs_sep", "R11": "kits", "R12": "margins", "R13": "layer_vs_sep", "R14": "auto_land_unsequenced",
}


@dataclass(frozen=True)
class FieldSpec:
    key: str
    label: str
    group: str
    unit: str
    type: str                    # "float" | "int" | "enum" | "bool" | "float_or_null"
    default: Any
    min: float | None
    max: float | None
    choices: tuple | None
    help: str

    def to_dict(self) -> dict:
        d = asdict(self)
        d["choices"] = list(self.choices) if self.choices is not None else None
        return d


@dataclass(frozen=True)
class Issue:
    rule: str
    keys: tuple[str, ...]
    message: str

    def to_dict(self) -> dict:
        return {"rule": self.rule, "keys": list(self.keys), "message": self.message}


@dataclass(frozen=True)
class ValidationReport:
    errors: tuple[Issue, ...] = ()
    warnings: tuple[Issue, ...] = ()
    ok: bool = True

    @property
    def field_errors(self) -> tuple[Issue, ...]:
        return tuple(e for e in self.errors if e.rule in FIELD_RULES)

    def to_dict(self) -> dict:
        return {"ok": self.ok, "errors": [e.to_dict() for e in self.errors],
                "warnings": [w.to_dict() for w in self.warnings]}


def make_report(errors, warnings) -> ValidationReport:
    errors, warnings = tuple(errors), tuple(warnings)
    return ValidationReport(errors=errors, warnings=warnings, ok=not errors)


class SettingsLocked(Exception):
    """Settings are locked from Start until the mission ends (a new mission is loaded)."""


# ---------------------------------------------------------------------------------------------- schema
# (key, label, group, unit, type, default, min, max, choices, help)
_GLOBAL = [
    ("scout_speed_mps", "Scout speed", "Scout survey", "m/s", "float", 5.0, 1, 12, None,
     "Scout waypoint speed (WP speed param and the mission DO_CHANGE_SPEED)."),
    ("overlap_side", "Side overlap", "Scout survey", "fraction", "float", 0.25, 0, 0.8, None,
     "Overlap between adjacent camera strips; sets strip spacing."),
    ("overlap_forward", "Forward overlap", "Scout survey", "fraction", "float", 0.35, 0, 0.9, None,
     "Overlap between consecutive photos; sets the trigger distance shown in estimates."),
    ("sweep_angle_deg", "Sweep angle", "Scout survey", "deg", "float_or_null", None, 0, 180, None,
     "Lawnmower strip direction; empty = along the long edge of the safe area."),
    ("delivery_speed_mps", "Delivery speed", "Delivery", "m/s", "float", 5.0, 1, 12, None,
     "Delivery drone waypoint speed in transit."),
    ("climb_rate_mps", "Climb rate", "Delivery", "m/s", "float", 2.0, 0.5, 5, None,
     "Used for time estimates only."),
    ("drop_mode", "Drop mode", "Drop", "", "enum", "hover", None, None, ("hover", "descend"),
     "hover: release from the travel layer; descend: descend to the drop height first (needs scout clear)."),
    ("drop_alt_m", "Drop height", "Drop", "m", "float", 5.0, 2, 30, None,
     "Release height in descend mode."),
    ("drop_offset_m", "Drop offset", "Drop", "m", "float", 3.0, 0, 10, None,
     "Release this far from the survivor, toward the pad (not on top of them)."),
    ("drop_dwell_s", "Release dwell", "Drop", "s", "float", 1.0, 0.2, 5, None,
     "Time the servo is held at the release PWM."),
    ("max_drop_clamp_m", "Max drop clamp", "Drop", "m", "float", 10.0, 0, 30, None,
     "A survivor further than this outside the safe area is marked unreachable."),
    ("arrive_radius_m", "Arrival radius", "Drop", "m", "float", 1.5, 0.5, 5, None,
     "Target acceptance radius."),
    ("confirm_timeout_s", "Confirm timeout", "Drop", "s", "float", 5.0, 0, 30, None,
     "Visual-confirmation hook timeout before a drop."),
    ("drop_overhead_s", "Drop overhead", "Drop", "s", "float", 15.0, 0, 120, None,
     "Estimate of settle + confirm + drop time per delivery."),
    ("max_delivery_attempts", "Max delivery attempts", "Drop", "", "int", 2, 1, 5, None,
     "Attempts per survivor before it is marked failed."),
    ("ceiling_m", "Ceiling", "Altitudes", "m", "float", 40.0, 10, 120, None,
     "Maximum altitude (FENCE_ALT_MAX on every drone)."),
    ("ceiling_margin_m", "Ceiling margin", "Altitudes", "m", "float", 5.0, 2, 20, None,
     "Highest layer + this margin must stay below the ceiling (R2)."),
    ("min_layer_gap_m", "Min layer gap", "Altitudes", "m", "float", 5.0, 3, 30, None,
     "Minimum vertical gap between cruise layers and between RTL layers (R1, R5, R13)."),
    ("fence_margin_m", "Fence margin", "Boundaries", "m", "float", 2.0, 0, 20, None,
     "Boundary -> geofence inset uploaded to every FC."),
    ("path_margin_m", "Path margin", "Boundaries", "m", "float", 10.0, 1, 40, None,
     "Boundary -> safe-area inset; every planned path stays inside the safe area (R4, R12)."),
    ("sep_horizontal_m", "Horizontal separation", "Separation", "m", "float", 8.0, 3, 50, None,
     "Separation watchdog horizontal distance."),
    ("sep_vertical_m", "Vertical separation", "Separation", "m", "float", 4.0, 2, 20, None,
     "Separation watchdog vertical distance and vertical-move permission band (R6, R13)."),
    ("descent_clearance_m", "Descent clearance", "Separation", "m", "float", 15.0, 5, 100, None,
     "A delivery drone descends only if the scout is at least this far away horizontally (R10)."),
    ("sep_lookahead_s", "Separation look-ahead", "Separation", "s", "float", 2.0, 0, 10, None,
     "Predicted-conflict horizon."),
    ("hold_release_s", "Hold release", "Separation", "s", "float", 2.0, 0.5, 10, None,
     "Conflict must be clear this long before a held drone continues."),
    ("pad_side_ft", "Marked square side", "Pad", "ft", "float", 12.0, 1, 100, None,
     "Side length of the physical placement area for all drones."),
    ("pad_bearing_deg", "Square edge bearing", "Pad", "deg", "float", 0, 0, 360, None,
     "Clockwise from true north. Leave at zero for a north-aligned square."),
    ("pad_lat", "Marked center latitude", "Pad", "deg", "float_or_null", None, -90, 90, None,
     "Optional. Leave both coordinates blank to estimate the center from vehicle homes."),
    ("pad_lon", "Marked center longitude", "Pad", "deg", "float_or_null", None, -180, 180, None,
     "Optional. Enter both coordinates for a fixed placement reference."),
    ("pad_radius_m", "Separation zone radius", "Pad", "m", "float", 4.0, 2, 20, None,
     "Pad zone radius: one drone at a time inside it below the pad clear height."),
    ("pad_clear_alt_m", "Pad clear height", "Pad", "m", "float", 8.0, 3, 30, None,
     "Pad zone ceiling (R6)."),
    ("batt_min_start_pct", "Min battery to start", "Battery", "%", "int", 70, 20, 100, None,
     "Preflight check."),
    ("batt_return_pct", "Return battery", "Battery", "%", "int", 35, 10, 80, None,
     "GCS sends a drone home at this level (R8)."),
    ("batt_reserve_pct", "Assignment reserve", "Battery", "%", "int", 20, 5, 60, None,
     "Battery that must remain after a there-and-home delivery (R8)."),
    ("delivery_batt_pct_per_min", "Delivery battery use", "Battery", "%/min", "float", 3.0, 0.5, 15, None,
     "Energy model for assignment."),
    ("batt_low_cell_v", "Low cell voltage", "Battery", "V/cell", "float", 3.5, 3.2, 3.9, None,
     "BATT_LOW_VOLT = cells x this (R8)."),
    ("batt_crit_cell_v", "Critical cell voltage", "Battery", "V/cell", "float", 3.3, 3.0, 3.7, None,
     "BATT_CRT_VOLT = cells x this (R8)."),
    ("time_limit_s", "Time limit", "Time", "s", "int", 1800, 300, 3600, None,
     "Mission flight-time limit (brief: 30 min)."),
    ("recall_reserve_s", "Recall reserve", "Time", "s", "int", 180, 30, 900, None,
     "Automatic recall at time limit minus this (R9)."),
    ("start_countdown_s", "Start countdown", "Time", "s", "int", 5, 3, 15, None,
     "Countdown after Start before the scout arms."),
    ("fs_gcs_action", "GCS-link failsafe action", "Failsafe and link", "", "enum", "RTL", None, None,
     ("RTL", "LAND"), "FS_GCS_ENABLE: RTL (1) or LAND (5)."),
    ("fs_gcs_timeout_s", "GCS-link failsafe timeout", "Failsafe and link", "s", "float", 5.0, 2, 30, None,
     "FS_GCS_TIMEOUT (R7)."),
    ("link_lost_s", "Link lost after", "Failsafe and link", "s", "float", 10.0, 3, 60, None,
     "GCS treats a drone as dropped out after this (R7)."),
    ("rtl_auto_land", "RTL lands automatically", "Failsafe and link", "", "bool", False, None, None, None,
     "true: RTL_ALT_FINAL = 0 (FC lands itself, landings not sequenced, R14); false: hover over home, GCS lands "
     "drones one at a time."),
    ("min_gps_sats", "Min GPS satellites", "Preflight", "", "int", 10, 4, 30, None, "Preflight check."),
    ("max_hdop", "Max HDOP", "Preflight", "", "float", 1.5, 0.5, 5, None, "Preflight check."),
    ("require_companion", "Require companion", "Preflight", "", "bool", True, None, None, None,
     "Scout checklist requires a forwarded companion heartbeat with fresh FC data."),
    ("survivor_merge_radius_m", "Survivor merge radius", "Survivors", "m", "float", 3.0, 1, 15, None,
     "Reports closer than this are the same survivor."),
]


def _spec(row) -> FieldSpec:
    key, label, group, unit, typ, default, lo, hi, choices, help_ = row
    return FieldSpec(key=key, label=label, group=group, unit=unit, type=typ, default=default,
                     min=None if lo is None else float(lo), max=None if hi is None else float(hi),
                     choices=choices, help=help_)


def drone_key(drone_id: str, field: str) -> str:
    return f"drone.{drone_id}.{field}"


def build_schema(cfg) -> dict[str, FieldSpec]:
    """Global fields + per-drone cruise/RTL altitude (and kits for delivery drones). Ordered for the UI."""
    schema = {s.key: s for s in map(_spec, _GLOBAL)}
    i = 0
    for d in cfg.drones:
        group = f"Drone: {d.name}"
        if d.role == "scout":
            cruise, rtl, what = 18.0, 20.0, "Survey altitude"
        else:
            cruise = rtl = 25.0 + 5.0 * i
            what = "Travel layer"
            i += 1
        schema[drone_key(d.id, "cruise_alt_m")] = FieldSpec(
            drone_key(d.id, "cruise_alt_m"), "Cruise altitude", group, "m", "float", cruise, 8.0, 100.0, None,
            f"{what} of {d.name} (R1, R2, R5, R6).")
        schema[drone_key(d.id, "rtl_alt_m")] = FieldSpec(
            drone_key(d.id, "rtl_alt_m"), "RTL altitude", group, "m", "float", rtl, 8.0, 100.0, None,
            f"RTL_ALT(_M) of {d.name}: its staggered return layer (R2, R5).")
        if d.role == "delivery":
            schema[drone_key(d.id, "kits")] = FieldSpec(
                drone_key(d.id, "kits"), "Kits loaded", group, "", "int", d.kit_capacity, 0.0,
                float(d.kit_capacity), None, f"Kits loaded on {d.name} (max {d.kit_capacity}, R11).")
    return schema


def defaults(schema: dict[str, FieldSpec]) -> dict[str, Any]:
    return {k: s.default for k, s in schema.items()}


def _is_num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def check_field(key: str, value: Any, spec: FieldSpec) -> Issue | None:
    t = spec.type
    if t == "bool":
        return None if isinstance(value, bool) else Issue("type", (key,), f"{spec.label}: must be true or false")
    if t == "enum":
        if value not in spec.choices:
            return Issue("choice", (key,), f"{spec.label}: must be one of {', '.join(spec.choices)}")
        return None
    if t == "float_or_null" and value is None:
        return None
    if t == "int":
        if not (isinstance(value, int) and not isinstance(value, bool)):
            return Issue("type", (key,), f"{spec.label}: must be a whole number")
    elif not _is_num(value):
        return Issue("type", (key,), f"{spec.label}: must be a number")
    if (spec.min is not None and value < spec.min) or (spec.max is not None and value > spec.max):
        unit = f" {spec.unit}" if spec.unit else ""
        return Issue("range", (key,), f"{spec.label}: {value}{unit} is outside {spec.min:g}..{spec.max:g}{unit}")
    return None


def check_fields(values: dict, schema: dict[str, FieldSpec]) -> list[Issue]:
    issues = []
    for k, v in values.items():
        spec = schema.get(k)
        if spec is None:
            issues.append(Issue("unknown_key", (k,), f"unknown setting {k!r}"))
            continue
        iss = check_field(k, v, spec)
        if iss:
            issues.append(iss)
    return issues


# ---------------------------------------------------------------------------------------------- cross-checks
def stopping_distance_m(v_mps: float) -> float:
    return v_mps * v_mps / (2.0 * WP_ACCEL_MPS2) + GPS_ERROR_M


def cross_check(values: dict, cfg) -> ValidationReport:
    """Rules R1..R14 over a complete settings dict. Errors block Prepare; warnings are advisory."""
    v = values
    E, W = [], []
    if (v["pad_lat"] is None) != (v["pad_lon"] is None):
        E.append(Issue("pad_coordinates", ("pad_lat", "pad_lon"), "Enter both pad coordinates or leave both blank."))
    ids = [d.id for d in cfg.drones]
    deliv = [d for d in cfg.drones if d.role == "delivery"]
    ck = {i: drone_key(i, "cruise_alt_m") for i in ids}
    rk = {i: drone_key(i, "rtl_alt_m") for i in ids}
    cruise = {i: v[ck[i]] for i in ids}
    rtl = {i: v[rk[i]] for i in ids}
    gap = v["min_layer_gap_m"]

    # R1 layer_gap: adjacent cruise layers at least min_layer_gap apart
    order = sorted(ids, key=lambda i: cruise[i])
    for a, b in zip(order, order[1:]):
        if cruise[b] - cruise[a] < gap:
            E.append(Issue("layer_gap", (ck[a], ck[b], "min_layer_gap_m"),
                           f"cruise layers {a} {cruise[a]:g} m and {b} {cruise[b]:g} m are less than "
                           f"{gap:g} m apart"))
    # R2 ceiling: highest layer + margin below the ceiling
    top_key = max(list(ck.values()) + list(rk.values()), key=lambda k: v[k])
    if v[top_key] + v["ceiling_margin_m"] >= v["ceiling_m"]:
        E.append(Issue("ceiling", (top_key, "ceiling_margin_m", "ceiling_m"),
                       f"highest layer {v[top_key]:g} m + margin {v['ceiling_margin_m']:g} m is not below the "
                       f"ceiling {v['ceiling_m']:g} m"))
    # R3 drop_below_layers
    if deliv:
        low = min(deliv, key=lambda d: cruise[d.id])
        if v["drop_alt_m"] >= cruise[low.id]:
            E.append(Issue("drop_below_layers", ("drop_alt_m", ck[low.id]),
                           f"drop height {v['drop_alt_m']:g} m must be below the lowest delivery layer "
                           f"({low.id} {cruise[low.id]:g} m)"))
    if v["drop_mode"] == "hover":
        W.append(Issue("drop_below_layers", ("drop_mode",),
                       "hover mode: release from the travel layer, accuracy reduced"))
    # R4 stopping_margin
    speed = max(v["scout_speed_mps"], v["delivery_speed_mps"])
    need = stopping_distance_m(speed)
    have = v["path_margin_m"] - v["fence_margin_m"]
    if have < need:
        E.append(Issue("stopping_margin", ("path_margin_m", "fence_margin_m", "scout_speed_mps", "delivery_speed_mps"),
                       f"path margin - fence margin = {have:g} m is less than the stopping distance at "
                       f"{speed:g} m/s ({need:.1f} m)"))
    # R5 rtl_staggered
    for i in ids:
        if rtl[i] < cruise[i]:
            E.append(Issue("rtl_staggered", (rk[i], ck[i]),
                           f"{i}: RTL altitude {rtl[i]:g} m is below its cruise altitude {cruise[i]:g} m"))
    rorder = sorted(ids, key=lambda i: rtl[i])
    for a, b in zip(rorder, rorder[1:]):
        if rtl[b] - rtl[a] < gap:
            E.append(Issue("rtl_staggered", (rk[a], rk[b], "min_layer_gap_m"),
                           f"RTL altitudes {a} {rtl[a]:g} m and {b} {rtl[b]:g} m are less than {gap:g} m apart"))
    # R6 pad_below_layers
    lowest = min(ids, key=lambda i: cruise[i])
    if v["pad_clear_alt_m"] >= cruise[lowest] - v["sep_vertical_m"]:
        E.append(Issue("pad_below_layers", ("pad_clear_alt_m", ck[lowest], "sep_vertical_m"),
                       f"pad clear height {v['pad_clear_alt_m']:g} m must be below the lowest layer "
                       f"{cruise[lowest]:g} m - vertical separation {v['sep_vertical_m']:g} m"))
    # R7 link_vs_fs
    if v["link_lost_s"] < v["fs_gcs_timeout_s"]:
        E.append(Issue("link_vs_fs", ("link_lost_s", "fs_gcs_timeout_s"),
                       "link-lost time must be at least the FC's GCS failsafe timeout"))
    # R8 battery_order
    if not v["batt_reserve_pct"] < v["batt_return_pct"] < v["batt_min_start_pct"]:
        E.append(Issue("battery_order", ("batt_reserve_pct", "batt_return_pct", "batt_min_start_pct"),
                       "battery thresholds must satisfy reserve < return < min start"))
    if not v["batt_crit_cell_v"] < v["batt_low_cell_v"]:
        E.append(Issue("battery_order", ("batt_crit_cell_v", "batt_low_cell_v"),
                       "critical cell voltage must be below the low cell voltage"))
    # R9 time_budget
    if v["recall_reserve_s"] >= v["time_limit_s"]:
        E.append(Issue("time_budget", ("recall_reserve_s", "time_limit_s"),
                       "recall reserve must be shorter than the time limit"))
    # R10 clearance_vs_sep
    if v["descent_clearance_m"] < v["sep_horizontal_m"]:
        E.append(Issue("clearance_vs_sep", ("descent_clearance_m", "sep_horizontal_m"),
                       "descent clearance must be at least the horizontal separation"))
    # R11 kits
    for d in deliv:
        k = drone_key(d.id, "kits")
        if v[k] > d.kit_capacity:
            E.append(Issue("kits", (k,), f"{d.id}: {v[k]} kits loaded but capacity is {d.kit_capacity}"))
    # R12 margins
    if v["path_margin_m"] <= v["fence_margin_m"]:
        E.append(Issue("margins", ("path_margin_m", "fence_margin_m"),
                       "path margin must be larger than the fence margin"))
    # R13 layer_vs_sep (strict: the vertical permission band is inclusive)
    if not gap > v["sep_vertical_m"]:
        E.append(Issue("layer_vs_sep", ("min_layer_gap_m", "sep_vertical_m"),
                       f"min layer gap {gap:g} m must be greater than the vertical separation "
                       f"{v['sep_vertical_m']:g} m (else stacked drones block each other's landing)"))
    # R14 auto_land_unsequenced (warning)
    if v["rtl_auto_land"]:
        W.append(Issue("auto_land_unsequenced", ("rtl_auto_land",), "recall landings will not be sequenced"))
    return make_report(E, W)


def canonical_hash(values: dict) -> str:
    return hashlib.sha256(json.dumps(values, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


# ---------------------------------------------------------------------------------------------- store
class SettingsStore:
    def __init__(self, cfg, schema: dict[str, FieldSpec] | None = None, preset_dirs=None):
        self.cfg = cfg
        self.schema = schema if schema is not None else build_schema(cfg)
        if preset_dirs is None:
            preset_dirs = (BUILTIN_PRESET_DIR, cfg.resolve("presets_user"))
        self.builtin_dir, self.user_dir = Path(preset_dirs[0]), Path(preset_dirs[1])
        self._lock = threading.RLock()
        self._values = defaults(self.schema)
        self._locked = False
        self._report = cross_check(self._values, cfg)

    # -- reading
    def current(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._values)

    def report(self) -> ValidationReport:
        with self._lock:
            return self._report

    @property
    def locked(self) -> bool:
        return self._locked

    def lock(self) -> None:
        with self._lock:
            self._locked = True

    def unlock(self) -> None:
        with self._lock:
            self._locked = False

    def snapshot_hash(self) -> str:
        return canonical_hash(self.current())

    # -- writing
    def update(self, changes: dict, _extra_warnings=()) -> ValidationReport:
        """All-or-nothing on field errors; cross-check errors are reported but the values are applied."""
        if not isinstance(changes, dict):
            raise TypeError("changes must be a dict")
        with self._lock:
            if self._locked:
                raise SettingsLocked("settings are locked after Start")
            field_issues = check_fields(changes, self.schema)
            if field_issues:
                return make_report(field_issues, _extra_warnings)
            new = dict(self._values)
            new.update(changes)
            rep = cross_check(new, self.cfg)
            self._values = new
            self._report = rep
            if _extra_warnings:
                return make_report(rep.errors, tuple(_extra_warnings) + rep.warnings)
            return rep

    # -- presets
    def list_presets(self) -> dict[str, list[str]]:
        def names(d: Path):
            return sorted(p.stem for p in d.glob("*.json") if PRESET_NAME_RE.match(p.stem)) if d.is_dir() else []
        return {"builtin": names(self.builtin_dir), "user": names(self.user_dir)}

    def _preset_path(self, name: str) -> Path:
        if not isinstance(name, str) or not PRESET_NAME_RE.match(name):
            raise KeyError(name)
        for d in (self.user_dir, self.builtin_dir):
            p = d / f"{name}.json"
            if p.is_file():
                return p
        raise KeyError(name)

    def read_preset(self, name: str) -> dict:
        p = self._preset_path(name)
        doc = json.loads(p.read_text(encoding="utf-8"))
        if not isinstance(doc, dict) or not isinstance(doc.get("values"), dict):
            raise ValueError(f"preset {name!r} has no 'values' object")
        return doc

    def load_preset(self, name: str) -> ValidationReport:
        """= update(preset values); unknown keys (e.g. other drone ids) are ignored with a warning.
        Raises KeyError for an unknown preset, SettingsLocked when locked."""
        if self._locked:
            raise SettingsLocked("settings are locked after Start")
        vals = self.read_preset(name)["values"]
        known = {k: v for k, v in vals.items() if k in self.schema}
        unknown = sorted(set(vals) - set(known))
        extra = (Issue("preset_unknown_key", tuple(unknown),
                       f"preset {name!r}: ignored unknown settings {', '.join(unknown)}"),) if unknown else ()
        return self.update(known, _extra_warnings=extra)

    def save_preset(self, name: str, description: str = "") -> Path:
        if not isinstance(name, str) or not PRESET_NAME_RE.match(name):
            raise ValueError("preset name must match ^[A-Za-z0-9_-]{1,40}$")
        if (self.builtin_dir / f"{name}.json").is_file():
            raise ValueError(f"{name!r} is a built-in preset name; choose another name")
        doc = {"name": name, "description": description, "values": self.current()}
        self.user_dir.mkdir(parents=True, exist_ok=True)
        p = self.user_dir / f"{name}.json"
        tmp = p.with_name(p.name + ".part")
        tmp.write_text(json.dumps(doc, indent=2, sort_keys=True), encoding="utf-8")
        tmp.replace(p)
        return p
