import dataclasses
import math

import pytest

from gcs.executor import PRIORITY, Action, make_action
from gcs.fleet import Fleet, Track, format_table, is_airborne, to_track
from gcs.vehicle import LinkStatus, VehicleState
from geo import LocalFrame


def _state(**kw):
    base = VehicleState(drone_id="deliveryA", role="delivery", sysid=2)
    return dataclasses.replace(base, **kw)


@pytest.mark.integration
def test_cli_table_has_three_rows(fleet):
    text = fleet.cli_table()
    lines = text.splitlines()
    assert lines[0].split()[:6] == ["id", "role", "sysid", "link", "age_s", "mode"]
    rows = lines[2:]
    assert len(rows) == 3
    for row, (did, role, sysid) in zip(rows, [("scout", "scout", 1), ("deliveryA", "delivery", 2),
                                              ("deliveryB", "delivery", 3)]):
        cols = row.split()
        assert cols[:4] == [did, role, str(sysid), "ok"]
        assert float(cols[4]) < 2.0
        assert cols[5] == "STABILIZE"
    assert fleet.scout_id() == "scout" and fleet.delivery_ids() == ["deliveryA", "deliveryB"]


def test_format_table_shows_mismatch_and_unknowns(tmp_path):
    from gcs.config import load_config
    from pathlib import Path
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.fakes.json")
    snaps = {"scout": VehicleState("scout", "scout", 1, link_status=LinkStatus.SYSID_MISMATCH, sysid_seen=2),
             "deliveryA": VehicleState("deliveryA", "delivery", 2)}
    text = format_table(cfg, snaps)
    assert "MISMATCH(2)" in text
    assert "connecting" in text
    assert len(text.splitlines()) == 4          # header, rule, 2 rows (deliveryB has no snapshot)


def test_fleet_uses_link_factory_and_gcs_identity():
    from gcs.config import load_config
    from pathlib import Path
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")
    made = []

    class StubLink:
        def __init__(self, d, **kw):
            made.append((d.id, kw))

        def set_lost_threshold(self, s):
            made.append(("lost", s))

    fl = Fleet(cfg, link_factory=StubLink)
    assert list(fl.links) == ["scout", "deliveryA", "deliveryB"]
    assert made[0][1]["gcs_sysid"] == 255 and made[0][1]["gcs_compid"] == 190 and made[0][1]["stale_s"] == 3.0
    fl.set_lost_threshold(12.0)
    assert made.count(("lost", 12.0)) == 3


def test_to_track_none_without_position():
    assert to_track(_state(), LocalFrame(-35.0, 149.0), True) is None


def test_to_track_local_frame():
    f = LocalFrame(-35.0, 149.0)
    lat, lon = f.to_ll(30.0, -20.0)
    t = to_track(_state(lat=lat, lon=lon, alt_rel_m=25.0, vn=1.0, ve=2.0, vd=-0.5, pos_age_s=0.2,
                        armed=True, landed_state="in_air", mode="GUIDED"), f, False)
    assert isinstance(t, Track)
    assert t.x == pytest.approx(30.0, abs=1e-6) and t.y == pytest.approx(-20.0, abs=1e-6)
    assert (t.vx, t.vy, t.vz_up) == (2.0, 1.0, 0.5)
    assert t.alt == 25.0 and t.airborne and not t.commandable and t.mode == "GUIDED" and t.pos_age_s == 0.2


def test_to_track_unknown_pos_age_is_inf():
    t = to_track(_state(lat=-35.0, lon=149.0), LocalFrame(-35.0, 149.0), True)
    assert math.isinf(t.pos_age_s)


@pytest.mark.parametrize("armed,landed,alt,expect", [
    (False, "in_air", 10.0, False),       # disarmed is never airborne
    (True, "in_air", 0.0, True),
    (True, "on_ground", 0.6, True),       # landed_state unknown/late but clearly above 0.5 m
    (True, "on_ground", 0.4, False),
    (True, "undefined", 0.5, False),
    (True, "takeoff", 0.2, False),
])
def test_airborne_rule(armed, landed, alt, expect):
    assert is_airborne(_state(armed=armed, landed_state=landed, alt_rel_m=alt)) is expect


def test_make_action_priority_and_ids():
    a = make_action("deliveryA", "GOTO", lat=1.0, lon=2.0, alt=25.0)
    b = make_action("deliveryA", "RTL")
    assert isinstance(a, Action) and a.priority == PRIORITY["GOTO"] == 3 and b.priority == 0
    assert a.args == {"lat": 1.0, "lon": 2.0, "alt": 25.0} and a.action_id != b.action_id
    with pytest.raises(ValueError):
        make_action("deliveryA", "FLIP")
