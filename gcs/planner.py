"""Mission planner with nested safety boundaries (design section 11, brief task 6).

    boundary (organisers' file)  ->  fence (boundary inset by fence_margin_m, uploaded to every FC)
                                 ->  safe area (boundary inset by path_margin_m; every planned path stays inside)

- Scout lawnmower from the camera footprint at the scout altitude (re-run whenever height/speed/overlap change).
- Router / route_inside(): shortest path that stays inside the safe area (visibility graph + Dijkstra), so
  transits on irregular (e.g. L-shaped) fields never cut across the outside.
- clamp_drop_point(): drop points near or outside the edge are moved inward and flagged; too far = unreachable.
- validate_plan(): every scout segment inside the safe area, homes inside the fence, estimate within the limit.

rot_pt, long_edge_angle, lawnmower, path_length and write_waypoints are moved verbatim from make_mission.py
(which imports them from here, so its CLI output is byte-identical). This module must not import pymavlink:
scout_mission_items() imports mission_io lazily.
"""
from __future__ import annotations

import heapq
import math
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points
from shapely.prepared import prep

from geo import LocalFrame
from gcs.settings import Issue, ValidationReport, canonical_hash, drone_key, make_report

MAX_FENCE_VERTICES = 60
FENCE_SIMPLIFY_STEPS = (0.25, 0.5, 1.0)


class PlanError(ValueError):
    def __init__(self, code: str, detail: str):
        super().__init__(f"{code}: {detail}")
        self.code = code
        self.detail = detail


# ---------------------------------------------------------------------------------------------- moved verbatim from make_mission.py
def rot_pt(p, ang_deg, origin):
    a = math.radians(ang_deg)
    c, s = math.cos(a), math.sin(a)
    x, y = p[0] - origin[0], p[1] - origin[1]
    return (origin[0] + x * c - y * s, origin[1] + x * s + y * c)


def long_edge_angle(poly):
    rect = poly.minimum_rotated_rectangle
    xs, ys = rect.exterior.coords.xy
    best, ang = -1.0, 0.0
    for i in range(4):
        dx, dy = xs[i + 1] - xs[i], ys[i + 1] - ys[i]
        length = math.hypot(dx, dy)
        if length > best:
            best, ang = length, math.degrees(math.atan2(dy, dx))
    return ang


def lawnmower(poly, spacing, angle_deg, reverse=False, flip0=False):
    """Back-and-forth waypoints inside poly (local metres). Returns list of (x, y)."""
    c = poly.centroid
    origin = (c.x, c.y)
    from shapely import affinity
    rot = affinity.rotate(poly, -angle_deg, origin=origin)
    minx, miny, maxx, maxy = rot.bounds
    n = max(1, math.ceil((maxy - miny) / spacing))
    step = (maxy - miny) / n
    ys = [miny + (i + 0.5) * step for i in range(n)]
    if reverse:
        ys.reverse()
    pts, flip = [], flip0
    for y in ys:
        seg = rot.intersection(LineString([(minx - 1.0, y), (maxx + 1.0, y)]))
        if seg.geom_type == "LineString":
            parts = [seg]
        else:
            parts = [g for g in getattr(seg, "geoms", []) if g.geom_type == "LineString"]
        ends = []
        for g in parts:
            if g.length < 0.5:
                continue
            a, b = sorted([g.coords[0], g.coords[-1]])      # left -> right
            ends.append((a, b))
        ends.sort(key=lambda ab: ab[0][0])
        if flip:
            ends = [(b, a) for (a, b) in ends[::-1]]
        for a, b in ends:
            pts += [a, b]
        flip = not flip
    return [rot_pt(p, angle_deg, origin) for p in pts]


def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def write_waypoints(path, home, wps, alt, speed):
    rows = []
    rows.append((0, 1, 0, 16, 0, 0, 0, 0, home[0], home[1], 0.0))              # home placeholder
    rows.append((1, 0, 3, 178, 1, speed, -1, 0, 0.0, 0.0, 0.0))                # change speed
    for lat, lon in wps:
        rows.append((len(rows), 0, 3, 16, 0, 0, 0, 0, lat, lon, alt))
    rows.append((len(rows), 0, 3, 20, 0, 0, 0, 0, 0.0, 0.0, 0.0))              # RTL
    with open(path, "w") as f:
        f.write("QGC WPL 110\n")
        for r in rows:
            f.write("\t".join(str(x) if not isinstance(x, float) else f"{x:.8f}" for x in r) + "\t1\n")


# ---------------------------------------------------------------------------------------------- data types
@dataclass(frozen=True)
class CameraSpec:
    hfov_deg: float
    width: int
    height: int

    @classmethod
    def from_config(cls, cam: dict) -> "CameraSpec":
        return cls(float(cam["hfov_deg"]), int(cam["width"]), int(cam["height"]))


@dataclass(frozen=True)
class Areas:
    frame: LocalFrame
    boundary: Polygon
    fence: Polygon
    safe: Polygon
    boundary_ll: tuple
    fence_ll: tuple
    safe_ll: tuple
    area_m2: float


@dataclass(frozen=True)
class ScoutPlan:
    path_xy: tuple
    path_ll: tuple
    alt_m: float
    speed_mps: float
    swath_m: float
    spacing_m: float
    trigger_m: float
    angle_deg: float
    length_m: float
    est_time_s: float
    est_photos: int


@dataclass(frozen=True)
class Route:
    points_xy: tuple[tuple[float, float], ...]
    length_m: float
    adjusted_ends: bool


@dataclass(frozen=True)
class DropPoint:
    xy: tuple[float, float]
    ll: tuple[float, float] | None
    clamped: bool
    clamp_dist_m: float
    reachable: bool
    reason: str | None


@dataclass(frozen=True)
class MissionPlan:
    areas: Areas
    scout: ScoutPlan
    pad_ll: tuple | None
    pad_xy: tuple | None
    homes_ll: dict
    router: "Router"
    validation: ValidationReport
    settings_hash: str
    scout_id: str = "scout"
    settings: dict = field(default_factory=dict, compare=False, repr=False)


# ---------------------------------------------------------------------------------------------- areas
def _ll_ring(frame: LocalFrame, poly: Polygon) -> tuple:
    return tuple(frame.to_ll(x, y) for x, y in list(poly.exterior.coords)[:-1])


def _is_convex(poly: Polygon) -> bool:
    return poly.convex_hull.area - poly.area <= 1e-3 * poly.area


def build_areas(boundary_ll, fence_margin_m: float, path_margin_m: float) -> Areas:
    corners = [tuple(p) for p in boundary_ll]
    lat0 = sum(c[0] for c in corners) / len(corners)
    lon0 = sum(c[1] for c in corners) / len(corners)
    frame = LocalFrame(lat0, lon0)
    boundary = Polygon([frame.to_xy(la, lo) for la, lo in corners])
    if not boundary.is_valid or boundary.area <= 0:
        raise PlanError("BOUNDARY_INVALID", "boundary polygon is invalid")
    fence = boundary.buffer(-fence_margin_m, join_style=2)
    if fence.is_empty:
        raise PlanError("FENCE_EMPTY", "boundary is too small for the fence margin; reduce fence margin")
    if fence.geom_type != "Polygon":
        raise PlanError("FENCE_SPLIT", "fence margin splits the boundary into pieces; reduce fence margin")
    safe = boundary.buffer(-path_margin_m, join_style=2)
    if safe.is_empty:
        raise PlanError("SAFE_EMPTY", "boundary is too small for the path margin; reduce path margin")
    if safe.geom_type != "Polygon":
        raise PlanError("SAFE_SPLIT", "path margin splits the safe area into pieces; reduce path margin")
    fence_s = fence.simplify(0.05)
    if len(fence_s.exterior.coords) - 1 > MAX_FENCE_VERTICES:
        for tol in FENCE_SIMPLIFY_STEPS:
            cand = fence.simplify(tol)
            if len(cand.exterior.coords) - 1 <= MAX_FENCE_VERTICES and boundary.contains(cand):
                fence_s = cand
                break
        else:
            raise PlanError("FENCE_TOO_COMPLEX", f"fence needs more than {MAX_FENCE_VERTICES} vertices; "
                                                 "use a simpler boundary")
    return Areas(frame=frame, boundary=boundary, fence=fence, safe=safe, boundary_ll=tuple(corners),
                 fence_ll=_ll_ring(frame, fence_s), safe_ll=_ll_ring(frame, safe), area_m2=boundary.area)


# ---------------------------------------------------------------------------------------------- scout
def camera_footprint(alt_m: float, cam: CameraSpec) -> tuple[float, float]:
    """(swath across track, footprint along track) in metres, as make_mission."""
    swath = 2.0 * alt_m * math.tan(math.radians(cam.hfov_deg) / 2.0)
    along = swath * cam.height / cam.width
    return swath, along


def plan_scout(areas: Areas, alt_m, speed_mps, cam: CameraSpec, overlap_side, overlap_fwd, sweep_angle_deg,
               home_ll) -> ScoutPlan:
    """Same maths and variant order as make_mission.py (strict '<' keeps the first best variant)."""
    h, v = alt_m, speed_mps
    swath, along = camera_footprint(h, cam)
    spacing = swath * (1.0 - overlap_side)
    trigger = along * (1.0 - overlap_fwd)
    angle = sweep_angle_deg
    if angle is None:
        angle = long_edge_angle(areas.safe)
    F = areas.frame
    best = None
    for reverse in (False, True):
        for flip0 in (False, True):
            pts = lawnmower(areas.safe, spacing, angle, reverse, flip0)
            if not pts:
                continue
            d = 0.0
            if home_ll:
                hx, hy = F.to_xy(*home_ll)
                d = math.hypot(pts[0][0] - hx, pts[0][1] - hy)
            if best is None or d < best[0]:
                best = (d, pts)
    if best is None:
        raise PlanError("NO_PATH", "could not generate a survey path in the safe area")
    pts_xy = route_gaps(best[1], areas.safe)
    path_ll = [F.to_ll(x, y) for x, y in pts_xy]
    L = path_length(pts_xy)
    turns = max(0, len(pts_xy) - 2)
    est_time = 15 + L / v + turns * 3 + 25
    est_photos = int(L / trigger) + 1
    return ScoutPlan(path_xy=tuple(pts_xy), path_ll=tuple(path_ll), alt_m=h, speed_mps=v, swath_m=swath,
                     spacing_m=spacing, trigger_m=trigger, angle_deg=angle, length_m=L, est_time_s=est_time,
                     est_photos=est_photos)


# ---------------------------------------------------------------------------------------------- routing
def _dist(a, b) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _vertices(poly) -> list[tuple[float, float]]:
    polys = [poly] if poly.geom_type == "Polygon" else list(getattr(poly, "geoms", []))
    out = []
    for p in polys:
        out += [tuple(c) for c in list(p.exterior.coords)[:-1]]
        for ring in p.interiors:
            out += [tuple(c) for c in list(ring.coords)[:-1]]
    return out


class Router:
    """Shortest path inside the safe area. Nodes are the vertices of the safe area shrunk by `clearance_m`
    (so legs do not graze the edge); an edge exists where the straight segment is covered by the safe area."""

    def __init__(self, safe: Polygon, frame: LocalFrame | None = None, fence: Polygon | None = None,
                 clearance_m: float = 0.5):
        self.safe, self.frame = safe, frame
        self.fence = fence if fence is not None else safe
        inner = safe.buffer(-clearance_m, join_style=2)
        self.inner = inner if not inner.is_empty else safe
        self._safe_p = prep(safe)
        self._fence_p = prep(self.fence)
        self.nodes = _vertices(self.inner)
        n = len(self.nodes)
        self.adj: list[list[tuple[int, float]]] = [[] for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                if self._visible(self.nodes[i], self.nodes[j]):
                    d = _dist(self.nodes[i], self.nodes[j])
                    self.adj[i].append((j, d))
                    self.adj[j].append((i, d))

    def _visible(self, a, b) -> bool:
        if _dist(a, b) < 1e-9:
            return True
        return self._safe_p.covers(LineString([a, b]))

    def _entry(self, p) -> tuple[tuple[float, float], bool] | None:
        pt = Point(p)
        if self._safe_p.covers(pt):
            return tuple(p), False
        if not self._fence_p.covers(pt):
            return None
        q = nearest_points(self.inner, pt)[0]
        return (q.x, q.y), True

    def route(self, a_xy, b_xy) -> Route | None:
        ea, eb = self._entry(a_xy), self._entry(b_xy)
        if ea is None or eb is None:
            return None
        (a, adj_a), (b, adj_b) = ea, eb
        core = self._core(a, b)
        if core is None:
            return None
        pts = ([tuple(a_xy)] if adj_a else []) + core + ([tuple(b_xy)] if adj_b else [])
        dedup = [pts[0]]
        for p in pts[1:]:
            if _dist(p, dedup[-1]) > 1e-9:
                dedup.append(p)
        if len(dedup) == 1:
            dedup.append(dedup[0])
        return Route(points_xy=tuple(dedup), length_m=path_length(dedup), adjusted_ends=adj_a or adj_b)

    def _core(self, a, b) -> list | None:
        if self._visible(a, b):
            return [a, b]
        n = len(self.nodes)
        A, B = n, n + 1                                       # virtual node ids
        pos = self.nodes + [a, b]
        extra: dict[int, list[tuple[int, float]]] = {A: [], B: []}
        for i, nd in enumerate(self.nodes):
            if self._visible(a, nd):
                extra[A].append((i, _dist(a, nd)))
            if self._visible(nd, b):
                extra.setdefault(i, []).append((B, _dist(nd, b)))
        dist = {A: 0.0}
        prev: dict[int, int] = {}
        heap = [(0.0, A)]
        done = set()
        while heap:
            d, u = heapq.heappop(heap)
            if u in done:
                continue
            done.add(u)
            if u == B:
                break
            nbrs = list(extra.get(u, ())) + (self.adj[u] if u < n else [])
            for w, c in nbrs:
                nd = d + c
                if nd < dist.get(w, math.inf):
                    dist[w] = nd
                    prev[w] = u
                    heapq.heappush(heap, (nd, w))
        if B not in dist:
            return None
        path, u = [B], B
        while u != A:
            u = prev[u]
            path.append(u)
        return [pos[i] for i in reversed(path)]

    def route_length(self, a_xy, b_xy) -> float | None:
        r = self.route(a_xy, b_xy)
        return None if r is None else r.length_m


def route_gaps(pts_xy, safe: Polygon) -> list:
    """Replace every path leg that leaves `safe` (a strip-to-strip jump across a notch of a non-convex field)
    by the interior route. Legs already inside are untouched, so convex fields keep make_mission's path."""
    pts_xy = list(pts_xy)
    safe_p = prep(safe.buffer(0.01))            # strip ends lie on the edge: tolerate float noise
    out = pts_xy[:1]
    for a, b in zip(pts_xy, pts_xy[1:]):
        if not safe_p.covers(LineString([a, b])):
            r = route_inside(a, b, safe)
            if r is not None:
                out.extend(r.points_xy[1:-1])
        out.append(b)
    return out


_ROUTER_CACHE: "OrderedDict[bytes, Router]" = OrderedDict()


def route_inside(a_xy, b_xy, safe: Polygon) -> Route | None:
    """Convenience: shortest interior path in `safe` (Router cached per polygon)."""
    key = safe.wkb
    r = _ROUTER_CACHE.get(key)
    if r is None:
        r = Router(safe)
        _ROUTER_CACHE[key] = r
        while len(_ROUTER_CACHE) > 8:
            _ROUTER_CACHE.popitem(last=False)
    return r.route(a_xy, b_xy)


# ---------------------------------------------------------------------------------------------- drops
def clamp_drop_point(survivor_xy, offset_m, toward_xy, safe: Polygon, frame: LocalFrame | None, max_clamp_m,
                     inner_clearance_m: float = 0.5) -> DropPoint:
    sx, sy = survivor_xy
    cand = (sx, sy)
    if offset_m > 0 and toward_xy is not None:
        dx, dy = toward_xy[0] - sx, toward_xy[1] - sy
        n = math.hypot(dx, dy)
        if n > 1e-9:
            cand = (sx + offset_m * dx / n, sy + offset_m * dy / n)
    inner = safe.buffer(-inner_clearance_m, join_style=2)
    if inner.is_empty:
        inner = safe

    def ll(p):
        return frame.to_ll(*p) if frame is not None else None

    if inner.covers(Point(cand)):
        return DropPoint(xy=cand, ll=ll(cand), clamped=False, clamp_dist_m=0.0, reachable=True, reason=None)
    q = nearest_points(inner, Point(cand))[0]
    xy = (q.x, q.y)
    clamp_dist = _dist(cand, xy)
    if _dist((sx, sy), xy) > max_clamp_m + offset_m:
        outside = safe.distance(Point(sx, sy))
        return DropPoint(xy=xy, ll=ll(xy), clamped=True, clamp_dist_m=clamp_dist, reachable=False,
                         reason=f"survivor {outside:.0f} m outside safe area")
    return DropPoint(xy=xy, ll=ll(xy), clamped=True, clamp_dist_m=clamp_dist, reachable=True, reason=None)


# ---------------------------------------------------------------------------------------------- validation
def validate_plan(areas: Areas, scout: ScoutPlan, homes_ll: dict | None, pad_ll, settings: dict) -> ValidationReport:
    E, W = [], []
    safe_tol = prep(areas.safe.buffer(0.01))
    bad = [i for i, (a, b) in enumerate(zip(scout.path_xy, scout.path_xy[1:]))
           if not safe_tol.covers(LineString([a, b]))]
    if bad:
        E.append(Issue("SEGMENT_OUTSIDE", (), f"{len(bad)} scout path segment(s) leave the safe area "
                                              f"(first: segment {bad[0] + 1})"))
    F = areas.frame
    fence_p, safe_p = prep(areas.fence), prep(areas.safe)
    pad_xy = F.to_xy(*pad_ll) if pad_ll else None
    for did, hll in sorted((homes_ll or {}).items()):
        if hll is None:
            continue
        p = Point(F.to_xy(hll[0], hll[1]))
        if not fence_p.covers(p):
            E.append(Issue("HOME_OUTSIDE_FENCE", (did,), f"{did} home/position is outside the fence; it cannot arm"))
        elif not safe_p.covers(p):
            W.append(Issue("HOME_OUTSIDE_SAFE", (did,), f"{did} home is between the fence and the safe area"))
        if pad_xy is not None and _dist((p.x, p.y), pad_xy) > settings["pad_radius_m"]:
            W.append(Issue("DRONE_FAR_FROM_PAD", (did,),
                           f"{did} is {_dist((p.x, p.y), pad_xy):.1f} m from the pad centre "
                           f"(pad radius {settings['pad_radius_m']:g} m)"))
    budget = settings["time_limit_s"] - settings["recall_reserve_s"]
    if scout.est_time_s > budget:
        E.append(Issue("ESTIMATE_OVER_LIMIT", ("time_limit_s", "recall_reserve_s"),
                       f"scout survey estimate {scout.est_time_s / 60:.1f} min exceeds the time budget "
                       f"{budget / 60:.1f} min (limit - recall reserve)"))
    if not _is_convex(areas.boundary):
        W.append(Issue("NON_CONVEX", (), "boundary is non-convex: transits use interior routing"))
    return make_report(E, W)


def pad_center(areas: Areas, homes: dict) -> tuple:
    if not homes:
        return None, None
    ll = tuple(sum(h[i] for h in homes.values()) / len(homes) for i in (0, 1))
    return ll, areas.frame.to_xy(*ll)


def build_plan(mission, settings: dict, cam: CameraSpec, homes_ll: dict | None, *, scout_id: str = "scout"
               ) -> MissionPlan:
    """Areas + scout survey + router + validation. homes_ll=None before Prepare (no pad/home checks).
    Raises PlanError if the areas cannot be built (e.g. SAFE_EMPTY)."""
    areas = build_areas(mission.boundary_ll, settings["fence_margin_m"], settings["path_margin_m"])
    home = None
    if homes_ll and homes_ll.get(scout_id):
        home = tuple(homes_ll[scout_id][:2])
    elif getattr(mission, "home_ll", None):
        home = tuple(mission.home_ll)
    scout = plan_scout(areas, settings[drone_key(scout_id, "cruise_alt_m")], settings["scout_speed_mps"], cam,
                       settings["overlap_side"], settings["overlap_forward"], settings["sweep_angle_deg"], home)
    homes = {k: tuple(v[:2]) for k, v in (homes_ll or {}).items() if v is not None}
    pad_ll, pad_xy = pad_center(areas, homes)
    router = Router(areas.safe, areas.frame, areas.fence)
    validation = validate_plan(areas, scout, homes, pad_ll, settings)
    return MissionPlan(areas=areas, scout=scout, pad_ll=pad_ll, pad_xy=pad_xy, homes_ll=homes, router=router,
                       validation=validation, settings_hash=canonical_hash(settings), scout_id=scout_id,
                       settings=dict(settings))


def scout_mission_items(plan: MissionPlan) -> list[dict]:
    import mission_io                 # lazy: keeps pymavlink out of make_mission.py and planning tests
    home = plan.homes_ll.get(plan.scout_id) or plan.pad_ll or plan.scout.path_ll[0]
    return mission_io.mission_items(home, list(plan.scout.path_ll), plan.scout.alt_m, plan.scout.speed_mps)


def plan_to_dict(plan: MissionPlan | None) -> dict[str, Any] | None:
    """JSON view used by /api/state and the session's mission.json (lat/lon pairs)."""
    if plan is None:
        return None
    a, s = plan.areas, plan.scout
    return {
        "boundary": [list(p) for p in a.boundary_ll], "fence": [list(p) for p in a.fence_ll],
        "safe": [list(p) for p in a.safe_ll], "scout_path": [list(p) for p in s.path_ll],
        "pad": list(plan.pad_ll) if plan.pad_ll else None,
        "area_m2": a.area_m2,
        "estimates": {"scout_time_s": s.est_time_s, "path_m": s.length_m, "swath_m": s.swath_m,
                      "spacing_m": s.spacing_m, "trigger_m": s.trigger_m, "photos": s.est_photos,
                      "alt_m": s.alt_m, "speed_mps": s.speed_mps, "angle_deg": s.angle_deg},
        "validation": {"errors": [{"code": e.rule, "message": e.message} for e in plan.validation.errors],
                       "warnings": [{"code": w.rule, "message": w.message} for w in plan.validation.warnings]},
        "settings_hash": plan.settings_hash,
    }
