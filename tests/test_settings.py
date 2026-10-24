"""Settings schema, field validation, every cross-check rule, presets and the lock (brief task 5)."""
import json
from pathlib import Path

import pytest

from gcs.config import load_config
from gcs.settings import (BUILTIN_PRESET_DIR, RULE_IDS, SettingsLocked, SettingsStore, build_schema, check_fields,
                          cross_check, defaults)

ROOT = Path(__file__).resolve().parent.parent
CFG = load_config(ROOT / "gcs_config.json")
SCHEMA = build_schema(CFG)
DEF = defaults(SCHEMA)


def d(i, f):
    return f"drone.{i}.{f}"


def with_(**kw):
    v = dict(DEF)
    for k, val in kw.items():
        v[k.replace("__", ".")] = val
    return v


@pytest.fixture
def store(tmp_path):
    return SettingsStore(CFG, SCHEMA, preset_dirs=(BUILTIN_PRESET_DIR, tmp_path / "presets_user"))


# ------------------------------------------------------------------------------------------------ schema
def test_schema_has_every_brief_setting_and_per_drone_fields():
    for k in ("scout_speed_mps", "delivery_speed_mps", "drop_mode", "drop_alt_m", "drop_offset_m", "ceiling_m",
              "fence_margin_m", "path_margin_m", "sep_horizontal_m", "sep_vertical_m", "pad_radius_m",
              "pad_clear_alt_m", "batt_return_pct", "batt_reserve_pct", "time_limit_s", "min_layer_gap_m"):
        assert k in SCHEMA
    for did in ("scout", "deliveryA", "deliveryB"):
        assert d(did, "cruise_alt_m") in SCHEMA and d(did, "rtl_alt_m") in SCHEMA
    assert d("deliveryA", "kits") in SCHEMA and d("scout", "kits") not in SCHEMA
    for s in SCHEMA.values():
        assert s.label and s.group and s.help and s.type in ("float", "int", "enum", "bool", "float_or_null")


def test_approved_defaults():
    assert DEF[d("scout", "cruise_alt_m")] == 18.0 and 15 <= DEF[d("scout", "cruise_alt_m")] <= 20
    assert DEF[d("deliveryA", "cruise_alt_m")] == 25.0 and DEF[d("deliveryB", "cruise_alt_m")] == 30.0
    assert DEF["min_layer_gap_m"] == 5.0 and DEF["drop_alt_m"] == 5.0
    assert DEF[d("deliveryA", "kits")] == 5 and SCHEMA[d("deliveryA", "kits")].max == 5
    rtl = sorted(DEF[d(i, "rtl_alt_m")] for i in ("scout", "deliveryA", "deliveryB"))
    assert rtl == [20.0, 25.0, 30.0]                 # staggered


def test_defaults_pass_cross_check():
    r = cross_check(DEF, CFG)
    assert r.ok and r.errors == ()
    assert [w.rule for w in r.warnings] == ["drop_below_layers"]     # hover-mode accuracy warning


NUMERIC = [k for k, s in SCHEMA.items() if s.type in ("float", "int", "float_or_null")]
ENUMS = [k for k, s in SCHEMA.items() if s.type == "enum"]
BOOLS = [k for k, s in SCHEMA.items() if s.type == "bool"]


@pytest.mark.parametrize("key", NUMERIC)
def test_below_min_and_above_max_rejected(key):
    s = SCHEMA[key]
    lo = s.min - 1 if s.type != "int" else int(s.min) - 1
    hi = s.max + 1 if s.type != "int" else int(s.max) + 1
    for bad in (lo, hi):
        issues = check_fields({key: bad}, SCHEMA)
        assert [i.rule for i in issues] == ["range"], (key, bad)
    assert check_fields({key: s.min if s.type != "int" else int(s.min)}, SCHEMA) == []
    assert check_fields({key: s.max if s.type != "int" else int(s.max)}, SCHEMA) == []


@pytest.mark.parametrize("key", NUMERIC + BOOLS)
def test_wrong_type_rejected(key):
    for bad in ("5", [1], {"a": 1}) + ((True,) if key in NUMERIC else (1, "true")):
        assert [i.rule for i in check_fields({key: bad}, SCHEMA)] == ["type"], (key, bad)


@pytest.mark.parametrize("key", [k for k, s in SCHEMA.items() if s.type == "int"])
def test_int_fields_reject_floats(key):
    assert [i.rule for i in check_fields({key: 2.5}, SCHEMA)] == ["type"]


def test_float_fields_reject_nan_and_null():
    assert [i.rule for i in check_fields({"ceiling_m": float("nan")}, SCHEMA)] == ["type"]
    assert [i.rule for i in check_fields({"ceiling_m": None}, SCHEMA)] == ["type"]
    assert check_fields({"sweep_angle_deg": None}, SCHEMA) == []          # float_or_null
    assert check_fields({"sweep_angle_deg": 90}, SCHEMA) == []


@pytest.mark.parametrize("key", ENUMS)
def test_bad_enum_rejected(key):
    assert [i.rule for i in check_fields({key: "sideways"}, SCHEMA)] == ["choice"]
    for c in SCHEMA[key].choices:
        assert check_fields({key: c}, SCHEMA) == []


def test_unknown_key_rejected():
    assert [i.rule for i in check_fields({"warp_speed": 9}, SCHEMA)] == ["unknown_key"]


# ------------------------------------------------------------------------------------------------ cross-check rules
def errs(v):
    return {e.rule for e in cross_check(v, CFG).errors}


def warns(v):
    return {w.rule for w in cross_check(v, CFG).warnings}


# rule id -> (violating settings, passing settings)
RULE_CASES = {
    "layer_gap": (with_(drone__deliveryA__cruise_alt_m=27.0, drone__deliveryA__rtl_alt_m=27.0),   # 27 vs 30
                  with_(drone__deliveryA__cruise_alt_m=24.0)),
    "ceiling": (with_(ceiling_m=34.0), with_(ceiling_m=35.5)),                                     # 30 + 5 vs ceiling
    "drop_below_layers": (with_(drop_alt_m=25.0, drop_mode="descend"), with_(drop_alt_m=24.0, drop_mode="descend")),
    "stopping_margin": (with_(scout_speed_mps=8.0), with_(scout_speed_mps=5.0)),
    "rtl_staggered": (with_(drone__scout__rtl_alt_m=16.0), with_(drone__scout__rtl_alt_m=19.0)),
    "pad_below_layers": (with_(pad_clear_alt_m=14.0), with_(pad_clear_alt_m=13.5)),
    "link_vs_fs": (with_(link_lost_s=4.0), with_(link_lost_s=5.0)),
    "battery_order": (with_(batt_return_pct=15), with_(batt_return_pct=25)),
    "time_budget": (with_(time_limit_s=300, recall_reserve_s=300), with_(time_limit_s=300, recall_reserve_s=299)),
    "clearance_vs_sep": (with_(descent_clearance_m=7.0), with_(descent_clearance_m=8.0)),
    "kits": (with_(drone__deliveryA__kits=6), with_(drone__deliveryA__kits=5)),
    "margins": (with_(path_margin_m=2.0, fence_margin_m=2.0, scout_speed_mps=1.0, delivery_speed_mps=1.0),
                with_(path_margin_m=10.0, fence_margin_m=2.0)),
    "layer_vs_sep": (with_(min_layer_gap_m=4.0, sep_vertical_m=4.0), with_(min_layer_gap_m=5.0, sep_vertical_m=4.0)),
}


def test_every_numbered_rule_has_cases():
    assert set(RULE_IDS.values()) == set(RULE_CASES) | {"auto_land_unsequenced"}


@pytest.mark.parametrize("rule", sorted(RULE_CASES))
def test_rule_violation_and_pass(rule):
    bad, good = RULE_CASES[rule]
    assert rule in errs(bad)
    assert rule not in errs(good)
    assert cross_check(good, CFG).ok, cross_check(good, CFG).errors


def test_r1_layer_gap_exact_boundary():
    v = with_(drone__deliveryA__cruise_alt_m=23.0, drone__deliveryA__rtl_alt_m=25.0)   # scout 18 -> 23: gap 5
    assert "layer_gap" not in errs(v)
    v = with_(drone__deliveryA__cruise_alt_m=22.9)
    assert "layer_gap" in errs(v)


def test_r2_ceiling_counts_rtl_layers_too():
    v = with_(drone__deliveryB__rtl_alt_m=36.0)                    # rtl 36 + 5 >= 40
    assert "ceiling" in errs(v)


def test_r3_hover_warning():
    assert "drop_below_layers" in warns(with_(drop_mode="hover"))
    assert "drop_below_layers" not in warns(with_(drop_mode="descend"))


def test_r4_numeric_example():
    assert "stopping_margin" not in errs(DEF)                      # 10 - 2 = 8 >= 25/5 + 2 = 7
    assert "stopping_margin" in errs(with_(scout_speed_mps=8.0))    # 64/5 + 2 = 14.8 > 8
    assert "stopping_margin" in errs(with_(delivery_speed_mps=8.0))


def test_r5_rtl_pairwise_gap():
    v = with_(drone__scout__rtl_alt_m=22.0)                         # 22 vs 25: gap 3
    assert "rtl_staggered" in errs(v)


def test_r8_cell_voltage_order():
    assert "battery_order" in errs(with_(batt_crit_cell_v=3.5, batt_low_cell_v=3.5))


def test_r13_layer_vs_sep_strict():
    assert "layer_vs_sep" in errs(with_(min_layer_gap_m=4.0, sep_vertical_m=4.0))
    assert "layer_vs_sep" not in errs(with_(min_layer_gap_m=5.0, sep_vertical_m=4.0))


def test_r14_auto_land_warning_only():
    v = with_(rtl_auto_land=True)
    r = cross_check(v, CFG)
    assert r.ok and "auto_land_unsequenced" in {w.rule for w in r.warnings}
    assert "auto_land_unsequenced" not in warns(DEF)


@pytest.mark.parametrize("name", ["default", "low_ceiling", "high_ceiling"])
def test_builtin_presets_pass_cross_check(name):
    doc = json.loads((BUILTIN_PRESET_DIR / f"{name}.json").read_text())
    vals = dict(DEF)
    vals.update(doc["values"])
    assert check_fields(doc["values"], SCHEMA) == []
    r = cross_check(vals, CFG)
    assert r.ok, r.errors


def test_preset_altitudes():
    low = json.loads((BUILTIN_PRESET_DIR / "low_ceiling.json").read_text())["values"]
    assert (low["ceiling_m"], low[d("scout", "cruise_alt_m")], low[d("deliveryB", "rtl_alt_m")]) == (30.0, 12.0, 23.0)
    high = json.loads((BUILTIN_PRESET_DIR / "high_ceiling.json").read_text())["values"]
    assert (high["ceiling_m"], high[d("scout", "cruise_alt_m")], high[d("deliveryA", "cruise_alt_m")]) == (60.0, 25.0, 35.0)


# ------------------------------------------------------------------------------------------------ store
def test_update_applies_and_reports(store):
    r = store.update({"ceiling_m": 50.0})
    assert r.ok and store.current()["ceiling_m"] == 50.0


def test_update_with_one_bad_field_applies_nothing(store):
    before = store.current()
    r = store.update({"ceiling_m": 50.0, "scout_speed_mps": 99.0})
    assert not r.ok and [e.rule for e in r.field_errors] == ["range"]
    assert store.current() == before


def test_cross_check_errors_are_stored_but_values_applied(store):
    r = store.update({"ceiling_m": 30.0})
    assert not r.ok and "ceiling" in {e.rule for e in r.errors} and r.field_errors == ()
    assert store.current()["ceiling_m"] == 30.0 and store.report() == r


def test_current_is_a_copy(store):
    store.current()["ceiling_m"] = 1
    assert store.current()["ceiling_m"] == 40.0


def test_locked_store_refuses_edits(store):
    store.lock()
    assert store.locked
    with pytest.raises(SettingsLocked):
        store.update({"ceiling_m": 50.0})
    with pytest.raises(SettingsLocked):
        store.load_preset("high_ceiling")
    assert store.current()["ceiling_m"] == 40.0
    store.unlock()
    store.update({"ceiling_m": 50.0})
    assert store.current()["ceiling_m"] == 50.0


def test_list_and_load_builtin_preset(store):
    assert store.list_presets() == {"builtin": ["default", "high_ceiling", "low_ceiling"], "user": []}
    r = store.load_preset("low_ceiling")
    assert r.ok and store.current()["ceiling_m"] == 30.0
    store.load_preset("default")
    assert store.current() == DEF


def test_unknown_preset_and_bad_name(store):
    with pytest.raises(KeyError):
        store.load_preset("nope")
    with pytest.raises(KeyError):
        store.load_preset("../gcs_config")


def test_preset_save_load_round_trip(store, tmp_path):
    store.update({"ceiling_m": 55.0, d("scout", "cruise_alt_m"): 16.0})
    p = store.save_preset("field_A")
    assert p.parent == tmp_path / "presets_user" and json.loads(p.read_text())["values"]["ceiling_m"] == 55.0
    assert store.list_presets()["user"] == ["field_A"]
    store.load_preset("default")
    assert store.current()["ceiling_m"] == 40.0
    store.load_preset("field_A")
    assert store.current()["ceiling_m"] == 55.0 and store.current()[d("scout", "cruise_alt_m")] == 16.0


@pytest.mark.parametrize("name", ["", "a b", "../x", "x" * 41, "naïve", "default"])
def test_invalid_preset_name_rejected(store, name):
    with pytest.raises(ValueError):
        store.save_preset(name)


def test_preset_unknown_keys_ignored_with_warning(store, tmp_path):
    user = tmp_path / "presets_user"
    user.mkdir()
    (user / "other_fleet.json").write_text(json.dumps({"name": "other_fleet", "values": {
        "ceiling_m": 45.0, "drone.hexa1.cruise_alt_m": 20.0}}))
    r = store.load_preset("other_fleet")
    assert store.current()["ceiling_m"] == 45.0
    assert any(w.rule == "preset_unknown_key" and "drone.hexa1.cruise_alt_m" in w.keys for w in r.warnings)


def test_snapshot_hash_stable_and_sensitive(store, tmp_path):
    h = store.snapshot_hash()
    other = SettingsStore(CFG, SCHEMA, preset_dirs=(BUILTIN_PRESET_DIR, tmp_path / "u2"))
    other._values = dict(reversed(list(other._values.items())))       # different key order
    assert other.snapshot_hash() == h
    store.update({"drop_offset_m": 2.0})
    assert store.snapshot_hash() != h
