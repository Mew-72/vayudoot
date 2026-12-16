# Offline RescueSwarm reports

Run from the repository root with Python 3.10 or later. Reporting uses only the standard library. It reads saved files without starting the GCS, connecting to drones or loading map tiles.

```sh
python -m gcs.reporting --session sessions/session_gcs_20260614_071000
python -m gcs.reporting --history sessions
```

Open the printed HTML path in a browser. Each run creates a unique `rescueswarm-*` folder beside the input directory. For read-only media, add `--output /writable/path/new-folder` to either command. Choose a new directory outside the input. Existing destinations are refused. The original two-argument `python report.py out/mission.json session_dir` remains available separately.

History scans direct subdirectories for recognized records or a `session_` name, including empty interrupted sessions. It skips symlinked folders and generated bundles. It builds an `index.html` with relative links to new reports, newest first by start or first observation. Copy the whole archive to retain navigation. A single `report.html` can travel alone. Use the browser print dialog for paper or PDF.

[Download the synthetic HTML example](reporting/sample.html) or view the [mission](reporting/report.png) and [history](reporting/history.png) screenshots. The example comes from `synthetic()` in `tests/test_reporting.py`.

## Reading the results

* Each preflight snapshot expands into per-drone checks in the HTML report. The CSV retains one event per snapshot with the original nested data and operation ID. A failed snapshot counts once in the alert total.
* Older sessions can lack an initial state transition. A successful load in the operator log establishes LOADED, but only a RUNNING transition or explicit start metadata establishes a start. A stray load event after COMPLETE belongs to the next session and does not reopen the completed report.
* Start and end come from explicit metadata or recorded mission transitions into RUNNING and a terminal state. Duration uses recorded elapsed seconds or the difference between these timestamps. First and last record describe the observed log window. A final RUNNING state means that was the last known state. An abrupt end does not prove completion.
* Missing values appear as **Unavailable** or JSON `null`. An empty, readable survivor or delivery list counts as zero. An entirely corrupt list has unknown size. A partially recovered list counts readable records only. The record quality section and `issues` in the summary identify skipped lines and missing images.
* Fleet battery figures are the first, lowest and last valid samples from 0 to 100 percent. The unknown sentinel -1 is ignored. Coverage is displayed only when recorded. Delivery totals include attempts of every status.
* The north-up diagram uses a local equirectangular projection for field-scale review. Solid paths connect recorded positions in time order, including across telemetry gaps. Dashed lines show planned geometry. A single position appears as a point. The diagram is unsuitable for navigation.
* Reports and exports can contain sensitive coordinates, operator text and images. Keep them with authorized reviewers. CSV preserves input strings. Import untrusted CSV columns as text with formula evaluation disabled.

## Optional input schemas

All files are optional. Use UTF-8, objects per nonblank JSONL line and a header for CSV. Wall times may be ISO 8601 with offset or Unix seconds. Times without offsets are treated as UTC. The reader accepts `t_wall`, `timestamp`, `time` or `wall`. Missing or invalid times sort last. Monotonic clocks are never treated as wall times.

| File | Supported fields and conventions |
| --- | --- |
| `mission.json` | GCS `file` with `name`, `format`, `area_m2`, `home`, `boundary`, `warnings` and `plan` with `boundary`, `safe`, `fence`, `scout_path`, `pad`, `validation` and `error`. Flat legacy fields including `origin` also work. Pairs use latitude then longitude in degrees. |
| `summary.json` | Optional overrides to flat mission fields. Example `{"status":"COMPLETE","start":"2026-06-14T07:10:00Z","end":"2026-06-14T07:32:00Z","elapsed_s":1320,"coverage_pct":96.4,"drones":["Scout 01"],"survivors_by_status":{"CONFIRMED":2},"deliveries":0}`. Aggregate counts apply when individual records are absent. |
| `events.jsonl`, `operator_log.jsonl` | SessionLog event objects with `level, source, message, data` or operator entries with `action, ok, code, message, args, op_id`. A failed operation is an error. Mission transitions use source `mission` and `data.state`, `data.to` or messages such as `RUNNING -> COMPLETE`. |
| `diagnostics.jsonl`, `diagnostics.csv`, `diagnostics.json`, `conflicts.jsonl` | Event-like records. Diagnostics can also use `severity` and `detail`. JSON accepts an array or a `diagnostics` array property. |
| `checklist.json` | One DroneChecklist object or a map by drone ID. Each `items` entry uses `label, status, detail`. The statuses `fail` and `warn` appear in alerts. |
| `track.csv`, `tracks.csv`, `telemetry.csv`, `telemetry.jsonl`, `telemetry.json` | Samples with `drone` or `drone_id`, `lat, lon, batt_pct` and wall time. JSON accepts an array or a `telemetry` array property. All files contribute samples. Legacy tracks without an ID share the Unidentified series. |
| `survivors.json` or `survivors.jsonl` | One row per survivor with `id, status, lat, lon, photos`. JSON takes precedence. If absent, `board_history.jsonl` transitions with `sid, to` supply the latest state per ID. |
| `deliveries.jsonl` or `deliveries.json` | One row per attempt with `drop_id, sid, drone, status, drop_lat, drop_lon`. JSONL takes precedence. Survivor and delivery JSON accept arrays or an array under the file stem. |
| `drop_accuracy.csv` | Recorded `drop_lat, drop_lon, drone_lat, drone_lon, survivor_lat, survivor_lon` become points with the row attached. |
| `detections.geojson`, `annotated/`, `photos/` | GeoJSON FeatureCollection of Points with `properties.photo`. Image references match by filename stem, including extensionless legacy names. Annotated images take priority. Without references all local JPEG and PNG images are embedded, which can make reports large. Symlinks are skipped. |

## Exports and verification

Each report directory contains `summary.json`, chronological `events.csv`, `survivors.csv`, `deliveries.csv` and `mission.geojson`. CSV includes additional source columns, with nested objects encoded as JSON. Header-only exports contain no readable rows. Consult the summary for availability. The GeoJSON FeatureCollection uses longitude then latitude and a `kind` property for each layer.

Run `python -m pytest -q tests/test_reporting.py` in the project's test environment. The tests cover the current SessionLog writer, synthetic future sources, damaged and empty sessions, escaping, discovery, read-only behavior, exports and sample reproducibility.
