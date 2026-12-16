# RescueSwarm GCS: handoff (updated 2026-12-16)

Read this first on the new machine. The agent workflow and chat history do not travel with the repo. Everything needed to continue is in this branch and in `handoff/rescueswarm-gcs/`.

## What this project is

NIDAR RescueSwarm: one offline GCS app (laptop) that controls 3 drones (1 scout, 2 delivery) over 3 telemetry radios, plus a read-only companion program on the scout's Pi/Jetson that runs the camera and detector. Requirements are in `handoff/rescueswarm-gcs/brief.md`, the design in `design.md`, the item-by-item build plan in `plan.md`.

## State of the branch `feat/rescueswarm-gcs`

| Group | Tasks | Status |
|---|---|---|
| G1 | link layer, fake autopilots, live fleet web view, offline tile cache | Done, review APPROVED |
| G2 | mission file loading, settings + presets, planner with nested boundaries | Done, review APPROVED |
| G3 · 7–9 | Preflight and mission controls | Partial. Read-only diagnostics and the preflight early exit are merged. Prepare, Start, Recall and Abort still lack dashboard integration. Deconfliction needs integration tests and review. |
| G4 · 10–12 | Companion, survivor board and video | Standalone camera/YOLO demo only. Companion integration, survivor messages, shared board and live video panel remain open. |
| G5 · 13–15 | Assignment, delivery and reporting | Offline reports, history and exports work from saved files. Assignment, delivery, live progress and completion logging remain open. Reports now include per-drone diagnostics from dashboard sessions. Full execution logs remain unverified. |
| G6 · 16 | Documentation and acceptance | README and [offline operator guide](../docs/gcs-dashboard.md) cover the simulated dashboard. Full mission simulation, operating procedures for future controls and final review remain open. |

### Dashboard verification · 16 December 2026

- Ran the Linux suite with Python 3.12, worker checks and Chromium 152. All 451 tests passed. See [browser setup](../docs/testing.md) to reproduce the optional tests.
- Two loopback rehearsals connected all three fake vehicles, loaded the sample CSV and generated an offline report from the new session. The Scout lacked a companion heartbeat as expected. Both rehearsals stopped at LOADED.
- Chromium tests cover upload errors, settings, diagnostic refresh, connection recovery, field fitting, an empty cache and magnification of a synthetic parent tile. The GITAM preview KML fit within the map at zoom 18. No real campus imagery was used.

### Evidence through [69e5a2c](https://github.com/Mew-72/vayudoot/commit/69e5a2cba270ebc2fd85589d9be879e0b9196c36)

All five PRs merged into the feature branch on 13 December. The following results are from individual PRs. No workflow run was returned for the combined tip.

- [#1](https://github.com/Mew-72/vayudoot/pull/1) stops preflight when required state checks fail. Both new regression tests passed.
- [#2](https://github.com/Mew-72/vayudoot/pull/2) fixed the golden file line endings and fake parameter timeout test. Ubuntu and Windows each passed 404 tests. The failures in older PR logs predate these fixes.
- [#3](https://github.com/Mew-72/vayudoot/pull/3) added [diagnostics](../docs/preflight/README.md). All 19 diagnostics tests passed, including Chromium and simulated telemetry. A PASS only describes telemetry.
- [#4](https://github.com/Mew-72/vayudoot/pull/4) added [offline reporting](../docs/reporting.md). All 11 reporting tests passed. Missing session data still limits what a report can show.
- [#5](https://github.com/Mew-72/vayudoot/pull/5) added `camera_yolo_web_test.py`. Integrated companion operation remains unverified.

## How to resume on a new machine

```powershell
git clone https://github.com/Mew-72/vayudoot rescue_demo_pack
cd rescue_demo_pack
git checkout feat/rescueswarm-gcs
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pytest -q
```

Use Python 3.11 and Node.js 22. Follow [the testing guide](../docs/testing.md) for environment variables and CI checks.

Leaflet 1.9.4 is vendored under `third_party/` and `gcs/static/vendor/`. No internet is needed to run.

An October bundle is outdated. Fetch the current branch before continuing.

### Continue the work

1. Check Ubuntu and Windows CI for the integrated revision. Run the optional Chromium tests separately if CI skips them.
2. Resume G3 in [the plan](rescueswarm-gcs/plan.md). Compare sections 3.x with `gcs/orchestrator.py`, `gcs/server.py` and the existing preflight, scout and deconfliction modules. Verify mission state transitions and failure paths with fakes. Record G3 verification and review before moving on.
3. Continue G4–G6 using the table above. Reuse the reporting module and check its input schemas against the session logs. Preserve the golden mission outputs and track the design review findings through each group.

Resolve old Windows paths relative to this checkout. The original reviews and verification logs are historical records.

## Decisions already made (do not re-ask)

- 3 drones: scout + delivery A + delivery B, sysids 1/2/3, one radio and COM port each. A flight controller USB cable behaves the same as a radio (it is just a COM port).
- Vision runs on the companion (Pi + YOLO now, Jetson + Grounding DINO later, pluggable detector). The companion only reads from the FC and never commands it.
- GCS is the only thing that commands the drones. Operator inputs are limited to: load mission file, Prepare, Start, Abort, Recall (the rules count anything else as manual intervention).
- Survivor positions reach the GCS over MAVLink through the FC; video goes over a separate IP link whose URL is set per drone (link type not chosen yet).
- Drop mode selectable: hover drop or descend-and-drop, with drop height, drop offset and an accuracy log. Visual confirmation before a drop is a pass-through hook for now.
- All altitudes, speeds, margins, separation distances and limits are settings (validated, presets, locked at Start).
- The design review was left at CHANGES_REQUESTED on purpose. The 19 open findings must be applied (listed at the end of `design.md` and in `design-review.md`). The most important: keep checking permission for vertical moves in the pad column (not only when the pad is granted), and Recall must not reverse a landing.

## Not verified yet

- Nothing has been run on real radios or a real flight controller.
- Verify GITAM field alignment against independently sourced imagery. Full browser acceptance depends on the remaining mission controls.
- Group 1 was run against 3 ArduPilot SITL instances in WSL (tools/sitl_fleet.sh); later groups were only run against the fake autopilots.
- Real mission-file format from the organisers is unknown; parsers cover `.waypoints`, `.poly`, KML/KMZ, GeoJSON, CSV.

## Things on the old machine that are NOT in git

- `d:\rescue_demo_pack\session_2026*` folders (old test photos and survey outputs). Copy them over only if you want them.
- `.venv` (recreate it) and `tiles/` (re-run `tools/cache_tiles.py` for your field).
- YOLO model weights (`yolov8n_ncnn_model`) were not in the repo. Export them again as the main README describes.
