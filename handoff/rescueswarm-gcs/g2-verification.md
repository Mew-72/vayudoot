# G2 verification (tasks 4, 5, 6) — first pass

Worktree `d:/rescue_demo_pack/.worktrees/rescueswarm-gcs`, branch `feat/rescueswarm-gcs`, base `8733d197eafd72cc9559a8fbb7f9e58e6e15cb80` (g2-base.txt). Interpreter `d:/rescue_demo_pack/.venv/Scripts/python.exe` (3.11.9). No new dependencies.

## Full test suite

```
Push-Location d:/rescue_demo_pack/.worktrees/rescueswarm-gcs; & d:/rescue_demo_pack/.venv/Scripts/python.exe -m pytest; Pop-Location
```
Result: **402 passed in 74.46s** (G1: 142 before this group; all still pass).

New test files: test_mission_file.py (29), test_settings.py (157), test_planner.py (24), test_make_mission_golden.py (3), test_session_log.py (5), test_mission_step_g2.py (27), test_server_g2.py (15). Updated: test_routes.py (G2 routes), test_orchestrator_min.py (202 now carries op_id, RF#14), test_cache_tiles.py (KML/CSV/5001 via the shared parser).

## JS syntax

```
node --check d:/rescue_demo_pack/.worktrees/rescueswarm-gcs/gcs/static/app.js
```
Exit 0. test_offline_assets.py (no URL strings in our files, only allowlisted strings in Leaflet) passes.

## make_mission outputs

environment.md: baseline is deterministic (second run byte-identical, no timestamps), so a full SHA256 comparison applies.

```
cd d:/rescue_demo_pack/.worktrees/rescueswarm-gcs
& d:/rescue_demo_pack/.venv/Scripts/python.exe d:/rescue_demo_pack/.worktrees/rescueswarm-gcs/make_mission.py d:/rescue_demo_pack/.worktrees/rescueswarm-gcs/sitl_test_field.json --out $env:TEMP/rsw_g2_mm
Get-FileHash "$env:TEMP/rsw_g2_mm/*" -Algorithm SHA256   # compared with baseline-make-mission/hashes.txt
Remove-Item -Recurse -Force $env:TEMP/rsw_g2_mm
```
| file | SHA256 | matches baseline |
|---|---|---|
| fence.poly | A0837D74BC3CA430FEBB07098585129690D6B05BD523B3F50BFAE89EF1DA3A7E | yes |
| mission.json | 2ADE02F2D4153B21452810AE289A0909B341BBBBBF2805DD940D9C4726DC5F2C | yes |
| mission.waypoints | F766327C0038CD6998F6CA5F6EA22DEEFD924CCCF5DC8059F01851CB1E1AB7D8 | yes |
| preview.geojson | 8FB2C72AB2E9793E565A4A940596338B1706FA363C7B790E949FB6A9660B28BA | yes |

Console output unchanged (`Waypoints 6 | path 299 m | est. 2.5 min | ~33 photos`). Temp dir deleted. Enforced in pytest by `tests/test_make_mission_golden.py` (subprocess byte compare against `tests/golden/make_mission_sitl/` + SHA256 asserts) and `tests/test_planner.py::test_plan_scout_reproduces_make_mission_path` (exact path/fence/estimates equality with golden mission.json).

## Live server check (fakes + GCS)

```
Start-Process python tools/run_fakes.py --config gcs_config.fakes.json            (background)
Start-Process python -m gcs --config gcs_config.fakes.json --port 8765           (background, cwd = worktree)
curl.exe -s http://127.0.0.1:8765/api/health                                       -> {"ok":true}
curl.exe -s http://127.0.0.1:8765/api/settings                                     -> 52 fields, locked false, presets builtin [default, high_ceiling, low_ceiling], validation ok
curl.exe -s -H "X-RescueSwarm: 1" -F "file=@tests/fixtures/missions/square.kml" http://127.0.0.1:8765/api/mission/load
                                                                                   -> HTTP 200 "loaded square.kml (0.65 ha)"
curl.exe -s http://127.0.0.1:8765/api/state                                        -> mission.state LOADED, file {kml, 6503.8 m2}, allowed [load, prepare, settings],
                                                                                      plan boundary 4 / fence 4 / safe 4 / scout_path 6 points, validation no errors, 3 links ok
curl.exe ... -F "file=@tests/fixtures/missions/bowtie.geojson" .../api/mission/load -> HTTP 400 SELF_INTERSECTING (state stays LOADED)
POST /api/settings/preset/load {"name":"default"}                                  -> 200; estimates spacing_m 22.66, swath 30.21, photos 17
POST /api/settings {"values":{"drone.scout.cruise_alt_m":25}} (Content-Type json)  -> 200; estimates spacing_m 31.47, swath 41.95, photos 12
POST /api/settings {"values":{"ceiling_m":500}}                                    -> 400
POST /api/settings without X-RescueSwarm                                           -> 403
GET /                                                                              -> 200
```
Operator log in /api/state listed every call with an op_id. Session folder `session_gcs_20261024_230946/` contained `events.jsonl`, `mission.json`, `operator_log.jsonl`. All processes stopped (Stop-Process, checked no fake/gcs python left); session folder and temp files deleted.

## Not verified

- The browser UI was not exercised in a real browser (no headless browser here): map drawing, Load button, settings form were checked only by `node --check`, the offline-asset test and the API responses they consume.
- No real radios/FCs (fakes only), as for G1.
