"""Run with python -m gcs.reporting."""

import argparse
import csv
import json
import tempfile
from pathlib import Path

from . import geography, records, render


def write_csv(path, rows, columns):
    fields = dict.fromkeys(columns)
    for row in rows or []:
        fields.update(dict.fromkeys(row))
    with path.open("w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=list(fields))
        writer.writeheader()
        for row in rows or []:
            writer.writerow(
                {
                    k: json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v
                    for k, v in row.items()
                }
            )


def generate(path, out):
    session = records.load(path)
    s = session.summary
    survivors, deliveries = session.survivors, session.deliveries
    geo = geography.features(
        session.mission, session.tracks, survivors, deliveries, session.accuracy, session.detections
    )
    photos, s["photos"] = render.gallery(path, survivors, session.detections, s["issues"])
    html = render.report(s, session.events, session.alerts, geo, survivors, deliveries, photos)
    (out / "report.html").write_text(html, encoding="utf-8")
    for name, data in (("summary.json", s), ("mission.geojson", geo)):
        (out / name).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    write_csv(out / "events.csv", session.events, ["utc", "level", "source", "message", "log"])
    write_csv(out / "survivors.csv", survivors, ["id", "lat", "lon", "status"])
    write_csv(out / "deliveries.csv", deliveries, ["drop_id", "drone", "sid", "status"])
    return s


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--session", type=Path)
    mode.add_argument("--history", type=Path)
    parser.add_argument("--output", type=Path, help="New destination outside the input directory")
    args = parser.parse_args()
    root = (args.session or args.history).resolve()
    if not root.is_dir():
        parser.error("Input must be a directory")
    try:
        if args.output:
            out = args.output.resolve()
            if out.is_relative_to(root):
                parser.error("Output must be outside the input directory")
            out.mkdir(parents=True)
        else:
            out = Path(tempfile.mkdtemp(prefix="rescueswarm-", dir=root.parent))
        if args.session:
            generate(root, out)
            print(out / "report.html")
        else:
            entries = []
            for i, path in enumerate(records.discover(root), 1):
                folder = out / f"mission-{i:04}"
                folder.mkdir()
                entries.append((generate(path, folder), folder.name + "/report.html"))
            (out / "index.html").write_text(render.history(entries), encoding="utf-8")
            print(out / "index.html")
    except OSError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
