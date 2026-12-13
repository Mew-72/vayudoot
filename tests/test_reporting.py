"""Synthetic sessions only. No running GCS or network needed."""

import base64
import csv
import json
import subprocess
import sys
from pathlib import Path

import pytest

from gcs.reporting.__main__ import generate
from gcs.session_log import SessionLog


def synthetic(path):
    path.mkdir()

    def write(name, data):
        (path / name).write_text(json.dumps(data), encoding="utf-8")

    def log(name, rows):
        (path / name).write_text("\n".join(map(json.dumps, rows)), encoding="utf-8")

    def at(minute):
        return f"2026-06-14T07:{minute:02}:00Z"

    write(
        "mission.json",
        {
            "file": {"name": "North River · Sector 04", "format": "GeoJSON", "area_m2": 156400},
            "plan": {
                "boundary": [[35.001, -81.002], [35.001, -80.997], [34.998, -80.9975], [34.998, -81.0017]]
            },
        },
    )
    write("summary.json", {"start": at(10), "end": at(32), "status": "COMPLETE", "coverage_pct": 96.4})
    log(
        "events.jsonl",
        [
            dict(t_wall=at(i), level="INFO", source="mission", message=msg)
            for i, msg in [
                (10, "COUNTDOWN -> RUNNING"),
                (32, "RECALLING -> COMPLETE"),
                (28, "RUNNING -> RECALLING"),
            ]
        ],
    )
    log(
        "operator_log.jsonl", [dict(t_wall=at(9), action="prepare", ok=True, code=200, message="Fleet ready")]
    )
    log(
        "diagnostics.jsonl",
        [dict(t_wall=at(17), level="WARNING", source="Scout 01", message="Brief telemetry gap")],
    )
    points = [
        (34.9983, -81.0014),
        (35.0007, -81.0014),
        (35.0007, -81.0006),
        (34.9983, -81.0006),
        (34.9983, -80.9998),
        (35.0007, -80.9998),
        (35.0007, -80.999),
        (34.9983, -80.999),
        (34.9983, -80.9982),
        (35.0007, -80.9982),
    ]
    rows = [f"{at(i+10)},Scout 01,{lat},{lon},{99-i*5}" for i, (lat, lon) in enumerate(points)]
    rows.extend(
        [
            f"{at(12)},Relay 02,34.9982,-81.0015,92",
            f"{at(20)},Relay 02,35.0002,-80.999,68",
            f"{at(24)},Relay 02,34.9991,-80.9982,47",
        ]
    )
    (path / "tracks.csv").write_text("t_wall,drone,lat,lon,batt_pct\n" + "\n".join(rows))
    write(
        "survivors.json",
        [
            dict(id=f"S{i}", lat=lat, lon=lon, status="DELIVERED")
            for i, (lat, lon) in enumerate([(35.0002, -80.999), (34.9991, -80.9982)], 1)
        ],
    )
    log(
        "deliveries.jsonl",
        [
            dict(drop_id=i, sid=f"S{i}", drone="Relay 02", status="DELIVERED", drop_lat=lat, drop_lon=lon)
            for i, (lat, lon) in enumerate([(35.00018, -80.9991), (34.99915, -80.9983)], 1)
        ],
    )


def run(*args):
    return Path(subprocess.check_output([sys.executable, "-m", "gcs.reporting", *args], text=True).strip())


def test_complete_and_exports(tmp_path):
    path = tmp_path / "Training flight"
    synthetic(path)
    before = {p: p.read_bytes() for p in path.iterdir()}
    page = run("--session", path)
    assert before == {p: p.read_bytes() for p in path.iterdir()}
    out = page.parent
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert s["duration_s"] == 1320 and s["coverage_pct"] == 96.4
    assert s["drones"]["Relay 02"] == dict(start=92, minimum=47, end=47)
    assert s["deliveries"]["by_status"] == {"DELIVERED": 2}
    assert s["alerts"] == 1

    def rows(name):
        with (out / name).open(newline="") as f:
            return list(csv.DictReader(f))

    assert [r["source"] for r in rows("events.csv")] == [
        "operator_log",
        "mission",
        "Scout 01",
        "mission",
        "mission",
    ]
    assert rows("survivors.csv")[1]["id"] == "S2"
    assert rows("deliveries.csv")[0]["sid"] == "S1"
    geo = json.loads((out / "mission.geojson").read_text(encoding="utf-8"))
    assert geo["features"][1]["geometry"]["coordinates"][0] == [-81.0014, 34.9983]
    html = page.read_text(encoding="utf-8")
    assert "<svg" in html and "Brief telemetry gap" in html
    assert all(s not in html for s in ("http:", "https:", "<script", "<link "))


@pytest.fixture
def session(tmp_path):
    path = tmp_path / "session_gcs_1"
    path.mkdir()
    out = tmp_path / "out"
    out.mkdir()
    return path, out


def test_empty(session):
    s = generate(*session)
    assert all(
        s[k] is None
        for k in ("survivors", "deliveries", "duration_s", "alerts", "coverage_pct", "photos", "status")
    )
    assert "Unavailable" in (session[1] / "report.html").read_text(encoding="utf-8")


def test_zero_without_telemetry(session):
    path, out = session
    (path / "mission.json").write_text('{"coverage_pct":0,"duration_s":0,"drones":["A"]}')
    (path / "survivors.json").write_text("[]")
    (path / "deliveries.jsonl").touch()
    s = generate(path, out)
    assert s["duration_s"] == s["coverage_pct"] == s["survivors"]["count"] == s["deliveries"]["count"] == 0
    assert s["drones"] == {"A": None}


def test_interrupted_and_corrupt(session):
    path, out = session
    (path / "mission.json").write_text("{")
    (path / "events.jsonl").write_bytes(
        b'{"source":"mission","message":"READY -> RUNNING","t_wall":100}\n'
        b'null\n{bad\n\xff\n{"level":"ERROR","message":"lost","t_wall":200}\n{"t_wall":'
    )
    (path / "survivors.jsonl").write_text("bad")
    s = generate(path, out)
    assert s["status"] == "RUNNING" and s["end"] is s["duration_s"] is s["survivors"] is None
    assert len(s["issues"]) == 6 and s["alerts"] == 1
    assert "lost" in (out / "report.html").read_text(encoding="utf-8")


def test_writer_and_escaping(session):
    path, out = session
    writer = SessionLog(path)
    try:
        writer.event("WARNING", "<b>", "<script>alert(1)</script>")
        writer.operator("open", False, 400, "A & B")
    finally:
        writer.close()
    assert generate(Path(writer.path), out)["alerts"] == 2
    html = (out / "report.html").read_text(encoding="utf-8")
    assert "&lt;script&gt;" in html and "<script" not in html and "A &amp; B" in html


def test_legacy_and_missing_photo(session):
    path, out = session
    (path / "track.csv").write_text("t_wall,lat,lon,batt_pct\n100,0,0,-1\n101,0,1,0\n")
    (path / "survivors.json").write_text('[{"photos":["gone","00001"]}]')
    (path / "photos").mkdir()
    (path / "photos/00001.png").write_bytes(
        base64.b64decode(
            "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII="
        )
    )
    s = generate(path, out)
    assert s["photos"] == 1 and "gone" in s["issues"][0]
    assert "data:image/png;base64," in (out / "report.html").read_text(encoding="utf-8")
    assert s["drones"]["Unidentified"]["minimum"] == 0


def test_history(tmp_path):
    root = tmp_path / "sessions"
    root.mkdir()
    synthetic(root / "flight")
    (root / "session_empty").mkdir()
    (root / "other").mkdir()
    run("--session", root / "flight")
    index = run("--history", root)
    assert index.read_text(encoding="utf-8").count("href=") == 2
    assert len(list(index.parent.glob("*/report.html"))) == 2


def test_optional_board_telemetry_and_summary(session):
    path, out = session
    (path / "board_history.jsonl").write_text('{"sid":"S1","to":"DETECTED"}\n{"sid":"S1","to":"CONFIRMED"}')
    (path / "telemetry.jsonl").write_text(
        '{"drone_id":"D","lat":1,"lon":2,"battery_pct":0}\n{"lat":100,"lon":0}'
    )
    (path / "summary.json").write_text('{"deliveries":0}')
    s = generate(path, out)
    assert s["survivors"] == {"count": 1, "by_status": {"CONFIRMED": 1}}
    assert s["deliveries"]["count"] == 0
    assert s["drones"]["D"]["end"] == 0
    assert len(json.loads((out / "mission.geojson").read_text(encoding="utf-8"))["features"]) == 1


def test_external_files_and_in_place_output_rejected(session):
    path, out = session
    (out / "external.json").write_text('{"name":"private"}')
    (path / "mission.json").symlink_to(out / "external.json")
    assert generate(path, out)["name"] == path.name
    with pytest.raises(subprocess.CalledProcessError):
        run("--session", path, "--output", path / "nested")
    assert not (path / "nested").exists()


def test_sample_matches_generator(tmp_path):
    path = tmp_path / "Training flight"
    synthetic(path)
    html = run("--session", path)
    assert html.read_text(encoding="utf-8") == Path("docs/reporting/sample.html").read_text(encoding="utf-8")


def test_checklist_and_diagnostics(session):
    path, out = session
    (path / "checklist.json").write_text(
        '{"drone_id":"A","items":[{"label":"GPS","status":"fail","detail":"No fix"}]}'
    )
    (path / "diagnostics.json").write_text('[{"severity":"WARNING","message":"Link loss"}]')
    assert generate(path, out)["alerts"] == 2
    assert "No fix" in (out / "report.html").read_text(encoding="utf-8")
