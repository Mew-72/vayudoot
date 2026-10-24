"""Planner with nested safety boundaries (brief task 6): containment, interior routing, drop clamping,
spacing recompute and validate_plan codes."""
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
from shapely.geometry import LineString, Point, Polygon

from geo import LocalFrame
from gcs.config import load_config
from gcs.mission_file import parse_mission_file
from gcs.planner import (CameraSpec, PlanError, Router, build_areas, build_plan, camera_footprint, clamp_drop_point,
                         plan_scout, route_inside, scout_mission_items, validate_plan)
from gcs.settings import build_schema, defaults

ROOT = Path(__file__).resolve().parent.parent
FIX = Path(__file__).resolve().parent / "fixtures" / "missions"
CFG = load_config(ROOT / "gcs_config.json")
CAM = CameraSpec.from_config(CFG.camera)
DEF = defaults(build_schema(CFG))


def mission(name):
    return parse_mission_file(name, (FIX / name).read_bytes())


def settings(**kw):
    v = dict(DEF)
    v.update({k.replace("__", "."): val for k, val in kw.items()})
    return v


@pytest.fixture(scope="module")
def square_plan():
    return build_plan(mission("square.kml"), DEF, CAM, None)


@pytest.fixture(scope="module")
def l_plan():
    return build_plan(mission("L_shape.geojson"), DEF, CAM, None)


# ------------------------------------------------------------------------------------------------ containment
@pytest.mark.parametrize("name", ["square.kml", "L_shape.geojson"])
def test_nested_containment(name):
    p = build_plan(mission(name), DEF, CAM, None)
    a = p.areas
    assert a.boundary.contains(a.fence) and a.fence.contains(a.safe)
    assert a.boundary.area > a.fence.area > a.safe.area
    # fence upload polygon (lat/lon) stays inside the boundary
    fence_xy = Polygon([a.frame.to_xy(*ll) for ll in a.fence_ll])
    assert a.boundary.buffer(1e-6).contains(fence_xy)
    tol = a.safe.buffer(0.01)
    for s, e in zip(p.scout.path_xy, p.scout.path_xy[1:]):
        assert tol.covers(LineString([s, e]))
    assert p.validation.errors == ()


def test_margins_respected(square_plan):
    a = square_plan.areas
    assert a.boundary.exterior.distance(Point(a.safe.exterior.coords[0])) == pytest.approx(DEF["path_margin_m"], abs=1e-6)
    assert a.boundary.exterior.distance(Point(a.fence.exterior.coords[0])) == pytest.approx(DEF["fence_margin_m"], abs=1e-6)


def test_area_errors():
    sq = mission("square.kml").boundary_ll                        # 65 x 100 m
    with pytest.raises(PlanError) as e:
        build_areas(sq, 2.0, 33.0)
    assert e.value.code == "SAFE_EMPTY"
    with pytest.raises(PlanError) as e:
        build_areas(sq, 40.0, 41.0)
    assert e.value.code == "FENCE_EMPTY"


def test_safe_split_dumbbell():
    f = LocalFrame(-35.3632, 149.1652)
    xy = [(-100, -40), (-20, -40), (-20, -5), (20, -5), (20, -40), (100, -40), (100, 40), (20, 40), (20, 5),
          (-20, 5), (-20, 40), (-100, 40)]                          # two 80x80 m squares, 10 m wide neck
    with pytest.raises(PlanError) as e:
        build_areas([f.to_ll(x, y) for x, y in xy], 2.0, 10.0)
    assert e.value.code == "SAFE_SPLIT"
    build_areas([f.to_ll(x, y) for x, y in xy], 1.0, 4.0)          # smaller margin keeps it connected


def test_fence_simplified_to_60_vertices():
    f = LocalFrame(-35.3632, 149.1652)
    ring = [f.to_ll(150 * math.cos(2 * math.pi * i / 200), 150 * math.sin(2 * math.pi * i / 200)) for i in range(200)]
    a = build_areas(ring, 2.0, 10.0)
    assert len(a.fence_ll) <= 60
    assert a.boundary.contains(Polygon([a.frame.to_xy(*ll) for ll in a.fence_ll]))


# ------------------------------------------------------------------------------------------------ routing
L_A, L_B = (70.0, -60.0), (-60.0, 70.0)            # local metres around the fixture centre: right arm, top arm


def _l_xy(l_plan, xy):
    """Fixture coordinates are relative to (-35.3632, 149.1652); the plan frame is the vertex mean."""
    ll = LocalFrame(-35.3632, 149.1652).to_ll(*xy)
    return l_plan.areas.frame.to_xy(*ll)


def test_l_shape_routing_goes_around_the_notch(l_plan):
    a, b = _l_xy(l_plan, L_A), _l_xy(l_plan, L_B)
    safe = l_plan.areas.safe
    assert not safe.covers(LineString([a, b]))                      # straight line crosses the notch
    r = l_plan.router.route(a, b)
    assert r is not None and len(r.points_xy) >= 3 and r.adjusted_ends is False
    for s, e in zip(r.points_xy, r.points_xy[1:]):
        assert safe.covers(LineString([s, e]))
    assert r.length_m > math.dist(a, b)
    assert l_plan.router.route_length(a, b) == pytest.approx(r.length_m)
    r2 = route_inside(a, b, safe)
    assert r2 is not None and r2.length_m == pytest.approx(r.length_m, abs=1e-6)


def test_direct_route_when_visible(l_plan):
    a, b = _l_xy(l_plan, (-60, -60)), _l_xy(l_plan, (70, -60))
    r = l_plan.router.route(a, b)
    assert len(r.points_xy) == 2 and r.length_m == pytest.approx(math.dist(a, b))


def test_route_ends_outside_safe_inside_fence_adjusted(l_plan):
    a = _l_xy(l_plan, (-96.0, -60.0))                               # 4 m from the boundary: in fence, not in safe
    assert l_plan.areas.fence.covers(Point(a)) and not l_plan.areas.safe.covers(Point(a))
    r = l_plan.router.route(a, _l_xy(l_plan, L_B))
    assert r is not None and r.adjusted_ends is True and r.points_xy[0] == a
    for s, e in zip(r.points_xy[1:], r.points_xy[2:]):
        assert l_plan.areas.safe.covers(LineString([s, e]))


def test_route_outside_fence_is_none(l_plan):
    assert l_plan.router.route(_l_xy(l_plan, (-99.5, -60.0)), _l_xy(l_plan, L_B)) is None
    assert l_plan.router.route(_l_xy(l_plan, (50.0, 50.0)), _l_xy(l_plan, L_B)) is None   # in the notch


def test_l_shape_scout_path_stays_inside(l_plan):
    tol = l_plan.areas.safe.buffer(0.01)
    assert all(tol.covers(LineString([s, e])) for s, e in zip(l_plan.scout.path_xy, l_plan.scout.path_xy[1:]))


# ------------------------------------------------------------------------------------------------ drop clamping
def test_clamp_interior_unclamped(square_plan):
    a = square_plan.areas
    dp = clamp_drop_point((0.0, 0.0), 0.0, None, a.safe, a.frame, 10.0)
    assert dp.clamped is False and dp.reachable and dp.xy == (0.0, 0.0) and dp.clamp_dist_m == 0.0
    lat, lon = dp.ll
    assert (lat, lon) == pytest.approx(a.frame.to_ll(0.0, 0.0))


def test_clamp_offset_toward_pad(square_plan):
    a = square_plan.areas
    dp = clamp_drop_point((0.0, 0.0), 3.0, (0.0, -20.0), a.safe, a.frame, 10.0)
    assert dp.xy == pytest.approx((0.0, -3.0)) and not dp.clamped


def test_clamp_edge_drop_moved_inward(square_plan):
    a = square_plan.areas
    minx, miny, maxx, maxy = a.boundary.bounds
    surv = (0.0, maxy - 1.0)                                       # 1 m inside the boundary edge
    dp = clamp_drop_point(surv, 0.0, None, a.safe, a.frame, 10.0)
    assert dp.clamped and dp.reachable and dp.clamp_dist_m > 0
    assert a.safe.covers(Point(dp.xy))
    assert dp.clamp_dist_m == pytest.approx(DEF["path_margin_m"] - 1.0 + 0.5, abs=1e-6)


def test_clamp_far_outside_unreachable(square_plan):
    a = square_plan.areas
    maxy = a.safe.bounds[3]
    dp = clamp_drop_point((0.0, maxy + 25.0), 0.0, None, a.safe, a.frame, 10.0)
    assert dp.reachable is False and dp.reason == "survivor 25 m outside safe area"


# ------------------------------------------------------------------------------------------------ scout recompute
def test_camera_footprint_matches_make_mission():
    swath, along = camera_footprint(15.0, CameraSpec(80.0, 1920, 1080))
    assert swath == pytest.approx(25.17, abs=0.01) and along == pytest.approx(swath * 1080 / 1920)


def test_spacing_recomputed_on_height_change():
    m = mission("square.kml")
    p15 = build_plan(m, settings(drone__scout__cruise_alt_m=15.0), CAM, None)
    p30 = build_plan(m, settings(drone__scout__cruise_alt_m=30.0), CAM, None)
    assert p30.scout.spacing_m == pytest.approx(2 * p15.scout.spacing_m)
    assert p30.scout.swath_m == pytest.approx(2 * p15.scout.swath_m)
    assert p30.scout.trigger_m == pytest.approx(2 * p15.scout.trigger_m)
    assert p30.scout.alt_m == 30.0
    assert p30.scout.est_time_s != p15.scout.est_time_s and p30.scout.est_photos != p15.scout.est_photos
    assert len(p30.scout.path_xy) < len(p15.scout.path_xy)
    assert p15.settings_hash != p30.settings_hash


def test_speed_and_overlap_recompute():
    m = mission("square.kml")
    slow = build_plan(m, settings(scout_speed_mps=2.0), CAM, None)
    fast = build_plan(m, settings(scout_speed_mps=10.0), CAM, None)
    assert slow.scout.est_time_s > fast.scout.est_time_s
    more = build_plan(m, settings(overlap_side=0.5), CAM, None)
    assert more.scout.spacing_m < slow.scout.spacing_m


def test_plan_scout_reproduces_make_mission_path():
    f = json.loads((ROOT / "sitl_test_field.json").read_text())
    gold = json.loads((ROOT / "tests" / "golden" / "make_mission_sitl" / "mission.json").read_text())
    a = build_areas(f["boundary_latlon"], f["margins"]["fence_m"], f["margins"]["path_m"])
    s = plan_scout(a, f["altitude_agl_m"], f["speed_mps"], CameraSpec.from_config(f["camera"]),
                   f["overlap"]["side"], f["overlap"]["forward"], f["sweep_angle_deg"], tuple(f["home_latlon"]))
    assert [list(p) for p in s.path_ll] == gold["path"]
    assert [list(p) for p in a.fence_ll] == gold["fence"]
    assert (s.swath_m, s.spacing_m, s.trigger_m, s.angle_deg) == \
        (gold["swath_m"], gold["strip_spacing_m"], gold["trigger_m"], gold["sweep_angle_deg"])
    assert (s.length_m, s.est_time_s, s.est_photos) == (gold["est_path_m"], gold["est_time_s"], gold["est_photos"])


# ------------------------------------------------------------------------------------------------ validate_plan
def _homes_near(plan, offsets):
    a = plan.areas
    return {did: a.frame.to_ll(x, y) for did, (x, y) in offsets.items()}


def test_validate_plan_clean_with_homes():
    m = mission("square.kml")
    p0 = build_plan(m, DEF, CAM, None)
    homes = _homes_near(p0, {"scout": (0.0, 0.0), "deliveryA": (1.2, 0.0), "deliveryB": (-1.2, 0.0)})
    p = build_plan(m, DEF, CAM, homes)
    assert p.validation.ok and p.validation.warnings == ()
    assert p.pad_ll == pytest.approx(homes["scout"]) and p.pad_xy == pytest.approx((0.0, 0.0), abs=1e-6)


def test_validate_plan_codes():
    m = mission("square.kml")
    p0 = build_plan(m, DEF, CAM, None)
    maxy = p0.areas.boundary.bounds[3]
    homes = _homes_near(p0, {"scout": (0.0, maxy + 5.0),           # outside the fence
                             "deliveryA": (0.0, maxy - 5.0),        # between fence and safe area
                             "deliveryB": (0.0, 0.0)})
    p = build_plan(m, DEF, CAM, homes)
    assert {e.rule for e in p.validation.errors} == {"HOME_OUTSIDE_FENCE"}
    w = {x.rule for x in p.validation.warnings}
    assert {"HOME_OUTSIDE_SAFE", "DRONE_FAR_FROM_PAD"} <= w
    # estimate over the time budget
    tight = settings(time_limit_s=300, recall_reserve_s=290)
    assert "ESTIMATE_OVER_LIMIT" in {e.rule for e in build_plan(m, tight, CAM, None).validation.errors}
    # a scout segment outside the safe area
    bad = p0.scout.__class__(**{**p0.scout.__dict__, "path_xy": p0.scout.path_xy + ((0.0, maxy + 30.0),)})
    assert "SEGMENT_OUTSIDE" in {e.rule for e in validate_plan(p0.areas, bad, {}, None, DEF).errors}
    # non-convex warning
    assert "NON_CONVEX" in {x.rule for x in build_plan(mission("L_shape.geojson"), DEF, CAM, None).validation.warnings}


def test_scout_mission_items(square_plan):
    items = scout_mission_items(square_plan)
    assert len(items) == len(square_plan.scout.path_ll) + 3
    assert items[1]["cmd"] == 178 and items[1]["p"][1] == DEF["scout_speed_mps"]
    assert all(it["alt"] == DEF["drone.scout.cruise_alt_m"] for it in items[2:-1]) and items[-1]["cmd"] == 20


def test_router_standalone_polygon():
    poly = Polygon([(0, 0), (100, 0), (100, 100), (0, 100)])
    r = Router(poly).route((10, 10), (90, 90))
    assert r is not None and len(r.points_xy) == 2


def test_planner_does_not_import_pymavlink():
    code = "import sys, gcs.planner, gcs.mission_file, gcs.settings; print('pymavlink' in sys.modules)"
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "False"
