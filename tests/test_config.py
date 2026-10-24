import copy
import json
from pathlib import Path

import pytest

from gcs.config import ConfigError, config_from_dict, load_config

ROOT = Path(__file__).resolve().parent.parent
SHIPPED = ["gcs_config.json", "gcs_config.sitl.json", "gcs_config.fakes.json"]


@pytest.mark.parametrize("name", SHIPPED)
def test_shipped_configs_load(name):
    cfg = load_config(ROOT / name)
    assert [d.id for d in cfg.drones] == ["scout", "deliveryA", "deliveryB"]
    assert [d.sysid for d in cfg.drones] == [1, 2, 3]
    assert [d.role for d in cfg.drones] == ["scout", "delivery", "delivery"]
    assert cfg.gcs.host == "127.0.0.1" and cfg.gcs.sysid == 255 and cfg.gcs.compid == 190
    assert cfg.drones[0].companion_compid == 191 and cfg.drones[0].servo is None
    for d in cfg.drones[1:]:
        assert d.kit_capacity == 5 and d.servo.channel == 9 and d.servo.hold_pwm != d.servo.release_pwm
    assert cfg.tiles.default_source == "eox_s2cloudless_2020"
    assert "openstreetmap" not in cfg.tiles.sources["eox_s2cloudless_2020"].url
    assert cfg.tiles_dir == ROOT / "tiles"


def test_connections_per_config():
    assert [d.connection for d in load_config(ROOT / "gcs_config.json").drones] == ["COM5", "COM6", "COM7"]
    assert [d.connection for d in load_config(ROOT / "gcs_config.sitl.json").drones] == \
        ["tcp:127.0.0.1:5762", "tcp:127.0.0.1:5772", "tcp:127.0.0.1:5782"]
    assert [d.connection for d in load_config(ROOT / "gcs_config.fakes.json").drones] == \
        ["udpin:127.0.0.1:14551", "udpin:127.0.0.1:14552", "udpin:127.0.0.1:14553"]


@pytest.fixture
def base():
    return json.loads((ROOT / "gcs_config.json").read_text())


def _bad(raw, path_fragment):
    with pytest.raises(ConfigError) as e:
        config_from_dict(raw)
    assert path_fragment in str(e.value), str(e.value)


def _set(raw, path, value):
    raw = copy.deepcopy(raw)
    obj = raw
    for k in path[:-1]:
        obj = obj[k]
    if value is _DEL:
        del obj[path[-1]]
    else:
        obj[path[-1]] = value
    return raw


_DEL = object()

NEGATIVE = [
    ("bad id regex", ("drones", 0, "id"), "1scout", "drones[0].id"),
    ("id too long", ("drones", 0, "id"), "a" * 17, "drones[0].id"),
    ("bad role", ("drones", 0, "role"), "relay", "drones[0].role"),
    ("sysid 0", ("drones", 0, "sysid"), 0, "drones[0].sysid"),
    ("sysid 255", ("drones", 0, "sysid"), 255, "drones[0].sysid"),
    ("sysid bool", ("drones", 0, "sysid"), True, "drones[0].sysid"),
    ("empty connection", ("drones", 1, "connection"), "", "drones[1].connection"),
    ("bad baud", ("drones", 1, "baud"), 12345, "drones[1].baud"),
    ("delivery without servo", ("drones", 1, "servo"), None, "drones[1].servo"),
    ("servo channel 0", ("drones", 1, "servo", "channel"), 0, "drones[1].servo.channel"),
    ("pwm low", ("drones", 1, "servo", "hold_pwm"), 799, "drones[1].servo.hold_pwm"),
    ("pwm high", ("drones", 1, "servo", "release_pwm"), 2201, "drones[1].servo.release_pwm"),
    ("hold == release", ("drones", 1, "servo", "release_pwm"), 1100, "drones[1].servo.release_pwm"),
    ("kit_capacity 0", ("drones", 1, "kit_capacity"), 0, "drones[1].kit_capacity"),
    ("kit_capacity 11", ("drones", 1, "kit_capacity"), 11, "drones[1].kit_capacity"),
    ("kit_channels wrong length", ("drones", 1, "servo", "kit_channels"), [9, 10], "drones[1].servo.kit_channels"),
    ("battery_cells 15", ("drones", 1, "battery_cells"), 15, "drones[1].battery_cells"),
    ("url scheme ftp", ("drones", 0, "video_url"), "ftp://x/video", "drones[0].video_url"),
    ("port 0", ("gcs", "port"), 0, "gcs.port"),
    ("port 65536", ("gcs", "port"), 65536, "gcs.port"),
    ("companion_compid 0", ("drones", 0, "companion_compid"), 0, "drones[0].companion_compid"),
    ("companion_compid 256", ("drones", 0, "companion_compid"), 256, "drones[0].companion_compid"),
    ("companion_compid == compid", ("drones", 0, "companion_compid"), 1, "drones[0].companion_compid"),
    ("host not a string", ("gcs", "host"), 5, "gcs.host"),
    ("unknown tile default", ("tiles", "default_source"), "osm", "tiles.default_source"),
]


@pytest.mark.parametrize("label,path,value,frag", NEGATIVE, ids=[n[0] for n in NEGATIVE])
def test_rule_violations(base, label, path, value, frag):
    _bad(_set(base, path, value), frag)


def test_duplicate_id(base):
    _bad(_set(base, ("drones", 2, "id"), "deliveryA"), "drones[2].id")


def test_duplicate_sysid(base):
    _bad(_set(base, ("drones", 2, "sysid"), 2), "drones[2].sysid")


def test_sysid_equal_to_gcs_sysid(base):
    raw = _set(base, ("gcs", "sysid"), 3)
    _bad(raw, "drones[2].sysid")


def test_no_scout_and_two_scouts(base):
    raw = copy.deepcopy(base)
    raw["drones"][0]["role"] = "delivery"
    raw["drones"][0]["kit_capacity"] = 1
    raw["drones"][0]["servo"] = {"channel": 9, "hold_pwm": 1100, "release_pwm": 1900, "kit_channels": None}
    _bad(raw, "exactly one scout")
    raw = copy.deepcopy(base)
    raw["drones"][1] = dict(raw["drones"][0], id="scout2", sysid=9)
    _bad(raw, "exactly one scout")


def test_no_delivery(base):
    raw = copy.deepcopy(base)
    raw["drones"] = raw["drones"][:1]
    _bad(raw, "at least one delivery")


def test_kit_channels_valid_length(base):
    raw = _set(base, ("drones", 1, "servo", "kit_channels"), [9, 10, 11, 12, 13])
    cfg = config_from_dict(raw)
    assert cfg.drones[1].servo.kit_channels == (9, 10, 11, 12, 13)


def test_null_urls_and_defaults(base):
    raw = copy.deepcopy(base)
    del raw["drones"][0]["companion_compid"]
    cfg = config_from_dict(raw)
    assert cfg.drones[0].companion_compid == 191 and cfg.drones[0].compid == 1
    assert cfg.drones[1].video_url is None


def test_bad_json_file(tmp_path):
    p = tmp_path / "c.json"
    p.write_text("{not json")
    with pytest.raises(ConfigError, match="not valid JSON"):
        load_config(p)
    with pytest.raises(ConfigError, match="cannot read"):
        load_config(tmp_path / "missing.json")
