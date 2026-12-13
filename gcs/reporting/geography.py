"""One set of validated features for GeoJSON and the tile-free SVG."""

import math
from html import escape
from collections import defaultdict

from .records import drone, items, number, obj

COLORS = ("#007d76", "#365acb", "#ae4c97", "#996114", "#4a7622")


def point(lat, lon):
    y, x = number(lat, -90, 90), number(lon, -180, 180)
    if x is not None and y is not None:
        return [x, y]


def features(mission, tracks, survivors, deliveries, accuracy, detections):
    result = []

    def add(kind, geometry, coords, **props):
        if coords:
            result.append(
                dict(
                    type="Feature",
                    properties=dict(kind=kind, **props),
                    geometry=dict(type=geometry, coordinates=coords),
                )
            )

    def line(kind, points, **props):
        if len(points) == 1:
            add(kind, "Point", points[0], **props)
        elif points:
            add(kind, "LineString", points, **props)

    plan = {**obj(mission.get("file")), **mission, **obj(mission.get("plan"))}
    for key in ("boundary", "safe", "fence", "scout_path"):
        pairs = items(plan.get(key))
        coords = [point(*p[:2]) for p in pairs if len(items(p)) >= 2]
        if not coords or None in coords or len(coords) != len(pairs):
            continue
        if key == "scout_path":
            line(key, coords)
        elif len(coords) >= 3:
            if coords[0] != coords[-1]:
                coords.append(coords[0])
            if len(coords) >= 4:
                add(key, "Polygon", [coords])
    for key in ("home", "pad", "origin"):
        pair = items(plan.get(key))
        if len(pair) >= 2:
            add(key, "Point", point(*pair[:2]))
    paths = defaultdict(list)
    for row in tracks:
        p = point(row.get("lat"), row.get("lon"))
        if p:
            paths[drone(row)].append(p)
    for name, coords in paths.items():
        line("track", coords, drone=name)
    for kind, rows in (("survivor", survivors), ("delivery", deliveries), ("accuracy", accuracy)):
        for row in rows or []:
            for prefix in ("", "drop_", "drone_", "survivor_"):
                coords = point(row.get(prefix + "lat"), row.get(prefix + "lon"))
                add(prefix.rstrip("_") or kind, "Point", coords, record=row)
    for feature in detections:
        coords = items(obj(obj(feature).get("geometry")).get("coordinates"))
        if len(coords) >= 2:
            add(
                "detection",
                "Point",
                point(coords[1], coords[0]),
                record=obj(feature["properties"]) if "properties" in feature else {},
            )
    return dict(type="FeatureCollection", features=result)


def svg(collection):
    layers = []
    palette = {
        "boundary": "#73899e",
        "safe": "#6b9467",
        "fence": "#b17156",
        "scout_path": "#8493bd",
        "survivor": "#db5c19",
        "detection": "#ab4384",
    }
    legend = {}
    for feature in collection["features"]:
        props, g = feature["properties"], feature["geometry"]
        coords = g["coordinates"]
        kind = props["kind"]
        if kind == "track":
            key = "Flight · " + props["drone"]
            palette.setdefault(key, COLORS[(len(palette) - 6) % len(COLORS)])
        else:
            key = kind.replace("_", " ").title()
        color = palette.get(kind, palette.get(key, "#5946a8"))
        legend[key] = color
        points = coords[0] if g["type"] == "Polygon" else [coords] if g["type"] == "Point" else coords
        layers.append((kind, color, points))
    if not layers:
        return "<p>No geographic records available</p>"
    xs, ys = zip(*(p for _, _, points in layers for p in points))
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    ratio = math.cos(math.radians(cy))
    scale = min(640 / max(1e-8, (max(xs) - min(xs)) * ratio), 290 / max(1e-8, max(ys) - min(ys)))
    shapes = []
    for kind, color, points in layers:
        xy = [(350 + (x - cx) * ratio * scale, 175 - (y - cy) * scale) for x, y in points]
        if len(xy) == 1:
            x, y = xy[0]
            shapes.append(
                f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6" fill="{color}" stroke="white" stroke-width="2"/>'
            )
        else:
            vertices = " ".join(f"{x:.2f},{y:.2f}" for x, y in xy)
            style = 'stroke-width="3.5"' if kind == "track" else 'stroke-width="2" stroke-dasharray="7 5"'
            shapes.append(f'<polyline points="{vertices}" fill="none" stroke="{color}" {style}/>')
    labels = "".join(
        f'<span><b style="color:{color}">●</b> {escape(key)}</span>' for key, color in legend.items()
    )
    return f"""<svg viewBox="0 0 700 350" role="img" aria-label="North-up mission map">
    <text x="16" y="23">↑ N</text>{"".join(shapes)}</svg><div class="key">{labels}</div>
    <small>Map centre · {cy:.5f}°, {cx:.5f}°</small>"""
