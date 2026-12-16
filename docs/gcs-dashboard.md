# Offline RescueSwarm dashboard

This rehearsal uses only the laptop. The three fake autopilots produce MAVLink telemetry on loopback. They approximate protocol behavior and cannot validate aircraft dynamics, sensor accuracy or flight readiness.

## Set up once

From the repository root, create an environment with Python 3.11. Install the packages while connected or from a prepared package cache.

```sh
python -m venv .venv
```

Activate the environment in **both** terminals. Use `source .venv/bin/activate` on Linux or macOS, or `.\.venv\Scripts\Activate.ps1` in Windows PowerShell. Install once with `python -m pip install -r requirements.txt`.

The dashboard serves its scripts, styles and Leaflet locally. A grid appears wherever map imagery is missing. The boundary, paths and markers still work. For optional imagery, review the configured source's terms and attribution before caching tiles. This example requires internet access during the download only.

```sh
python tools/cache_tiles.py --config gcs_config.fakes.json --mission tests/fixtures/missions/square.csv --zoom 14-16
```

## Run without internet

In the first terminal, start the dashboard. Keep the explicit fake configuration and the loopback address. The web server has no login.

```sh
python -m gcs --config gcs_config.fakes.json
```

In the second terminal, start the simulated telemetry.

```sh
python tools/run_fakes.py --config gcs_config.fakes.json
```

To test with a simulated Scout companion, use this command instead in the second terminal.

```sh
python tools/run_fakes.py --config gcs_config.fakes.json --fake-companion
```

The Scout fake sends a simulated active heartbeat once per second on 127.0.0.1. This tests heartbeat reception only. It provides no camera, detector or proof of hardware readiness. Omit the flag to test a missing companion.

Open [http://127.0.0.1:8000/](http://127.0.0.1:8000/). Wait for Scout, Delivery A and Delivery B to connect. Their simulated homes are only 1.2 m apart, so markers may overlap.

## Rehearse a mission review

1. Choose **Load mission** and select [square.csv](../tests/fixtures/missions/square.csv). Expect the filename and a **LOADED** state. The loader also accepts QGC waypoints, Mission Planner polygons, KML/KMZ and GeoJSON. A rejected file can leave the previous plan visible. Check the displayed filename after each attempt.
2. Check the boundary, geofence, safe area and planned Scout path against the map legend. Inspect the plan for errors and warnings. Loading a valid polygon alone does not guarantee a valid plan.
3. To try a different configuration, use **Settings** and **Apply settings**, or select a preset and choose **Load preset**. Review the recalculated plan. **Save preset** stores the applied values in `presets_user/`.
4. Choose **Refresh diagnostics** and expand each drone's results. The summary counts checks, so a single drone can have multiple warnings. With the default fakes, expect **Scout → Companion** to fail because the demo does not send companion heartbeats. The other two vehicles can pass. Leave **Physical placement** pending in this laptop exercise. Changing settings or reloading a mission resets the checks. See [diagnostics](preflight/README.md) for status details.
5. Stop the fake fleet with Ctrl+C in the second terminal. After the three-second heartbeat timeout, check for stale links. Treat retained positions as last known. Restart the fake fleet to observe recovery while the browser remains connected to the dashboard.

## Read the offline map

Choose **Fit field** after panning or zooming to return to the boundary. The automatic view stops at zoom 18. Manual zoom goes to 22. Use the metric scale to judge distances.

The imagery indicator describes the center of the map. Nearby areas can have different coverage. If a detailed tile is missing, the map can enlarge a cached lower-zoom tile. Magnification makes the same pixels larger without adding detail. The sample EOX source tops out at zoom 16.

## What the demo can show

The fake configuration supplies no video or detection feed. The server uses an empty mission board. Zero survivor and delivery counts give no evidence of search coverage. Prepare, Start, Recall all and Abort are unavailable in this dashboard build. A diagnostics pass describes the sampled data only.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Server cannot bind port 8000 | Stop the other local web server or append `--port 8001` to the GCS command and open [port 8001](http://127.0.0.1:8001/). |
| Browser loses contact with the GCS | Open [/api/health](http://127.0.0.1:8000/api/health) on the selected port and check the first terminal. Treat the entire display as stale until updates resume. |
| GCS responds but telemetry is missing | Check the second terminal and both config filenames. Only one GCS instance should listen on UDP ports 14551, 14552 and 14553. |
| Only a grid appears behind the plan | Inspect [/api/tiles/info](http://127.0.0.1:8000/api/tiles/info) and check the local tile coverage and zoom level. |

## Finish and review

Press Ctrl+C in both terminals. Closing the browser leaves both processes running. The first successful mission load creates a `session_gcs_YYYYMMDD_HHMMSS/` directory beside the fake configuration. Review `mission.json`, `events.jsonl` and `operator_log.jsonl` there. For an offline HTML review, follow the [reporting guide](reporting.md) using that directory as the session path.
