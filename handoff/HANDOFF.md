# RescueSwarm GCS: handoff (saved 2026-10-24)

Read this first on the new machine. The agent workflow and chat history do not travel with the repo. Everything needed to continue is in this branch and in `handoff/rescueswarm-gcs/`.

## What this project is

NIDAR RescueSwarm: one offline GCS app (laptop) that controls 3 drones (1 scout, 2 delivery) over 3 telemetry radios, plus a read-only companion program on the scout's Pi/Jetson that runs the camera and detector. Requirements are in `handoff/rescueswarm-gcs/brief.md`, the design in `design.md`, the item-by-item build plan in `plan.md`.

## State of the branch `feat/rescueswarm-gcs`

| Group | Tasks | Status |
|---|---|---|
| G1 | link layer, fake autopilots, live fleet web view, offline tile cache | Done, review APPROVED |
| G2 | mission file loading, settings + presets, planner with nested boundaries | Done, review APPROVED |
| G3 | preflight/params/upload, orchestrator Start/Recall/Abort, deconfliction | **Partly coded, WIP commit, not reviewed** |
| G4 | companion agent + detector, survivor reports + shared board, video panel | Not started |
| G5 | capability assignment, delivery execution, progress/report | Not started |
| G6 | docs + README + full end-to-end check, then merge | Not started |

### G3 work in progress (the last commit, "WIP")
- New files: `gcs/preflight.py`, `gcs/scout.py`, `gcs/deconfliction.py`, `gcs/delivery_api.py` (about 1100 lines, untested).
- Changed: `fake_autopilot.py` (now has a param store, servo, AUTO/RTL/LAND), `gcs/executor.py`, `gcs/session_log.py`, `tests/test_session_log.py`.
- Test status at save time: 395 passed, **1 failed** (`tests/test_vehicle.py::test_param_set_and_get_timeout`). The G1 test assumes the fake has no param store; the G3 fake now has one, so the test needs updating. Run with `-x`, so later tests were not reached; run the full suite to see everything.
- Plan items for G3 are 3.1 to 3.x in `plan.md`. Check which are actually finished against the plan's "verification" lines before trusting the WIP.

## How to resume on a new machine

```powershell
git clone https://github.com/Mew-72/vayudoot rescue_demo_pack
cd rescue_demo_pack
git checkout feat/rescueswarm-gcs            # needs the branch pushed, or restore from the .bundle file
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt -r requirements.txt
.\.venv\Scripts\python.exe -m pytest -q      # expect the 1 known failure above
```

Python 3.11 was used. `requirements-dev.txt` has pytest; `requirements.txt` has the GCS deps (pyserial, shapely, flask, pymavlink, pinned).

Leaflet 1.9.4 is vendored under `third_party/` and `gcs/static/vendor/`. No internet is needed to run.

To restore from the bundle instead of GitHub: `git clone rescueswarm-gcs.bundle rescue_demo_pack` then `git checkout feat/rescueswarm-gcs`.

### Continue the work

The old workflow is gone. Start a new one (or work by hand) from the artifacts here:
1. Copy `handoff/rescueswarm-gcs/` to `.agents/tasks/rescueswarm-gcs/` (that folder is gitignored; the plan and design refer to it).
2. The design and plan use absolute paths like `d:/rescue_demo_pack/.worktrees/rescueswarm-gcs`. Either use the same layout on the new machine, or tell the agent to substitute the new repo path. You do not need a worktree any more: work directly on `feat/rescueswarm-gcs`.
3. Suggested prompt for the new session:

> Continue the RescueSwarm GCS build on branch `feat/rescueswarm-gcs`. Read `handoff/HANDOFF.md`, then `handoff/rescueswarm-gcs/brief.md`, `design.md` and `plan.md`. G1 and G2 are done and reviewed. Finish G3 (the last commit is WIP: check each plan item 3.x against the code, fix the failing test, write the missing tests), then do G4, G5, G6 in order. Apply every finding in `design-review.md` (rev 2) as the design.md appendix says. After each group run the full pytest suite and have it reviewed before moving on. `make_mission.py` output must stay byte-identical (hashes in `baseline-make-mission/hashes.txt`).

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
- The web UI has never been opened in a real browser; only the API and JS syntax were checked.
- Group 1 was run against 3 ArduPilot SITL instances in WSL (tools/sitl_fleet.sh); later groups were only run against the fake autopilots.
- Real mission-file format from the organisers is unknown; parsers cover `.waypoints`, `.poly`, KML/KMZ, GeoJSON, CSV.

## Things on the old machine that are NOT in git

- `d:\rescue_demo_pack\session_2026*` folders (old test photos and survey outputs). Copy them over only if you want them.
- `.venv` (recreate it) and `tiles/` (re-run `tools/cache_tiles.py` for your field).
- YOLO model weights (`yolov8n_ncnn_model`) were not in the repo. Export them again as the main README describes.
