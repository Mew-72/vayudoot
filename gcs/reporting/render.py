"""Static, self-contained HTML. All record values go through text()."""

import base64
import json
from html import escape
from pathlib import Path

from .geography import svg
from .records import diagnostic_checks, items, obj, first

NA = "Unavailable"


def text(value, suffix=""):
    if value is None or value == "":
        return NA
    if isinstance(value, (list, dict)):
        value = json.dumps(value, ensure_ascii=False)
    if isinstance(value, float):
        value = str(int(value)) if value.is_integer() else str(value)
    return escape(str(value)) + suffix


def time_label(value):
    return text(value).replace("T", " ").replace(".000Z", "Z")


def duration(value):
    if value is None:
        return NA
    minutes, s = divmod(int(value), 60)
    h, m = divmod(minutes, 60)
    return f"{h:02}:{m:02}:{s:02}"


def page(title, label, description, content, status=None):
    css = Path(__file__).with_name("style.css").read_text()
    badge = ""
    if status is not None:
        style = "done" if str(status).upper() in ("COMPLETE", "COMPLETED") else ""
        badge = f'<em class="{style}">{text(status)}</em>'
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; img-src data:">
<title>{text(title)} · RescueSwarm</title><style>{css}</style></head>
<body><header><div><nav><strong>✥ RescueSwarm</strong>{label}</nav>
<div class="row"><h1>{text(title)}</h1>{badge}</div><p>{description}</p>
</div></header><main>{content}</main></body></html>"""


def panel(title, body):
    return f"<section><h2>{title}</h2>{body}</section>"


def table(headers, rows):
    if not rows:
        return "<p>No records</p>"
    head = "".join(f"<th>{h}</th>" for h in headers)
    body = "".join(
        "<tr>" + "".join(f'<td data-label="{h}">{v}</td>' for h, v in zip(headers, row)) + "</tr>"
        for row in rows
    )
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def gallery(path, survivors, detections, issues):
    refs = set()
    for row in (survivors or []) + [obj(obj(d).get("properties")) for d in detections]:
        for ref in items(row.get("photos")) + [row.get("photo")]:
            if isinstance(ref, str) and ref:
                refs.add(Path(ref).stem)
    photos = {}
    available = False
    for folder in ("annotated", "photos"):
        directory = path / folder
        if directory.is_symlink() or not directory.is_dir():
            continue
        available = True
        try:
            for file in sorted(directory.iterdir()):
                if (
                    file.is_symlink()
                    or not file.is_file()
                    or file.suffix.lower() not in (".png", ".jpg", ".jpeg")
                ):
                    continue
                if not refs or file.stem in refs:
                    photos.setdefault(file.stem, file)
        except OSError:
            issues.append(f"Cannot read {folder}")
    figures = []
    for file in photos.values():
        try:
            data = file.read_bytes()
            if data.startswith(b"\xff\xd8\xff"):
                kind = "jpeg"
            elif data.startswith(b"\x89PNG\r\n\x1a\n"):
                kind = "png"
            else:
                raise ValueError
        except (OSError, ValueError):
            issues.append(f"Unreadable photograph: {file.name}")
            continue
        src = base64.b64encode(data).decode()
        name = text(file.name)
        figures.append(
            f'<figure><img alt="{name}" src="data:image/{kind};base64,{src}"><figcaption>{name}</figcaption></figure>'
        )
    for missing in sorted(refs - photos.keys()):
        issues.append(f"Missing photograph: {missing}")
    return '<div class="gallery">' + "".join(figures) + "</div>" if figures else "<p>" + NA + "</p>", (
        len(figures) if available else None
    )


def timeline(events):
    rows = []
    for e in events:
        action = text(e["action"]) + " · " if e.get("action") else ""
        message = first(e, "message", "detail", "reason")
        rows.append(
            [
                time_label(e.get("utc")),
                text(e.get("level")),
                text(e.get("source")),
                action + text(e if message is None else message),
            ]
        )
    return table(["Time (UTC)", "Level", "Source", "Message"], rows)


def diagnostics(events):
    rows = []
    for event in events:
        for drone_id, item in diagnostic_checks(event):
            rows.append([
                time_label(event.get("utc")),
                text(event["data"].get("mission")),
                text(drone_id),
                text(first(item, "label", "id")),
                text(item.get("status")),
                text(item.get("detail")),
            ])
    if not rows:
        return ""
    return panel("Preflight diagnostics", table(
        ["Time (UTC)", "Mission", "Drone", "Check", "Status", "Detail"], rows
    ))


def outcomes(title, stats, records):
    if stats is None:
        return panel(title, NA)
    labels = " · ".join(f"{text(k)} × {v}" for k, v in stats["by_status"].items())
    if records is None:
        return panel(title, f"<p>{labels}</p>Individual records unavailable")
    rows = [
        [
            text(first(r, "id", "drop_id", "sid", "survivor_id")),
            text(first(r, "drone", "drone_id", "assigned")),
            text(first(r, "status", "state", "outcome")),
            text(first(r, "lat", "drop_lat")),
            text(first(r, "lon", "drop_lon")),
        ]
        for r in records
    ]
    return panel(title, f"<p>{labels}</p>" + table(["ID", "Drone", "Status", "Latitude", "Longitude"], rows))


def report(s, events, alerts, geo, survivors, deliveries, photos):
    metrics = [
        ("Duration", duration(s["duration_s"])),
        ("Survey coverage", text(s["coverage_pct"], "%")),
        ("Survivors", text(obj(s["survivors"]).get("count"))),
        ("Deliveries", text(obj(s["deliveries"]).get("count"))),
    ]
    body = (
        '<div class="metrics">'
        + "".join(f"<div><small>{k}</small><b>{v}</b></div>" for k, v in metrics)
        + "</div>"
    )
    details = [
        ("Start", time_label(s["start"])),
        ("End", time_label(s["end"])),
        ("First record", time_label(s["first_record"])),
        ("Last record", time_label(s["last_record"])),
        ("Area", text(s["area_m2"], " m²")),
        ("Format", text(s["format"])),
    ]
    info = "<dl>" + "".join(f"<dt>{k}</dt><dd>{v}</dd>" for k, v in details) + "</dl>"
    fleet = [
        [text(name)] + [text(obj(b).get(key), "%") for key in ("start", "minimum", "end")]
        for name, b in s["drones"].items()
    ]
    body += (
        '<div class="split">'
        + panel("Mission map", svg(geo))
        + "<div>"
        + panel("Mission details · UTC", info)
        + panel("Fleet · battery", table(["Drone", "First", "Min", "Last"], fleet) if fleet else NA)
        + "</div></div>"
    )
    if s["issues"]:
        body += panel(
            "Record quality", "".join(f'<p class="alert">{text(issue)}</p>' for issue in s["issues"])
        )
    body += panel("Warnings and errors", timeline(alerts) if s["alerts"] is not None else NA)
    body += diagnostics(events)
    body += outcomes("Survivors", s["survivors"], survivors) + outcomes(
        "Deliveries", s["deliveries"], deliveries
    )
    body += panel("Detection photographs", photos) + panel(
        "Event timeline", timeline(events) if events else "No events available"
    )
    return page(
        s["name"], "Post-mission report", text(s["session"]), body, s["status"] or "Status unavailable"
    )


def history(entries):
    rows = []
    for s, link in sorted(entries, key=lambda e: e[0]["start"] or e[0]["first_record"] or "", reverse=True):
        rows.append(
            [
                f'<a href="{link}">{text(s["name"])}</a><br><small>{text(s["session"])}</small>',
                time_label(s["start"]),
                text(s["status"]),
                duration(s["duration_s"]),
                text(s["coverage_pct"], "%"),
                text(obj(s["survivors"]).get("count")),
            ]
        )
    return page(
        "Mission history",
        "Offline archive",
        f"{len(rows)} sessions · Open a mission to review its report",
        panel(
            "Session records",
            table(["Mission", "Start (UTC)", "Status", "Duration", "Coverage", "Survivors"], rows),
        ),
    )
