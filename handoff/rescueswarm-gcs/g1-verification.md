# G1 verification (tasks 1-3), fix pass 1

Worktree `d:/rescue_demo_pack/.worktrees/rescueswarm-gcs`, branch `feat/rescueswarm-gcs`, base `825e80d` (g1-base.txt), fix on top of `072b70d`.
Interpreter `d:/rescue_demo_pack/.venv/Scripts/python.exe` (3.11.9). `PY` below = that path.

## Finding fixed
- B1 (Pi quick start fails at make_mission.py, shapely missing): added `shapely==2.2.0` (same pin as requirements.txt) to `requirements-companion.txt`, so the README Pi steps work as written. README unchanged.
- Check: make_mission.py and its imports (`geo`, stdlib, `shapely.geometry`, `shapely.affinity`) are all covered by the companion list now.
  `PY make_mission.py sitl_test_field.json "--home=-35.363262,149.165237" --out %TEMP%\g1_mm_out` -> exit 0, "Waypoints 6 | path 299 m", wrote fence.poly, mission.json, mission.waypoints, preview.geojson (temp dir deleted afterwards; no out/ created in the worktree).
- Not verified: an actual `pip install -r requirements-companion.txt` on a Raspberry Pi (no Pi here). shapely 2.2.0 is the version installed and used in the venv.

## Test suite
Command: `Push-Location d:/rescue_demo_pack/.worktrees/rescueswarm-gcs; & PY -m pytest; Pop-Location`
Result: **142 passed, 0 failed, 0 skipped** in 57 s. (No test changes; the fix is a requirements file only.)

## Demo 1: `python -m gcs --cli` with 3 fakes
```
Start-Process PY fake_autopilot.py --sysid N --port 1455N --quiet    (N = 1, 2, 3; hidden, background)
PY -m gcs --config gcs_config.fakes.json --cli --duration 5
```
Exit 0. Last frame:
```
scout      scout        1 ok                1.0 STABILIZE no    95%/16.7V  fix3 14sat    0.0
deliveryA  delivery     2 ok                0.9 STABILIZE no    95%/16.7V  fix3 14sat    0.0
deliveryB  delivery     3 ok                0.9 STABILIZE no    95%/16.7V  fix3 14sat    0.0
```
Fakes stopped; 0 fake/gcs python processes left (Get-CimInstance check).

## Demo 2: web server
```
3 fakes as above + Start-Process PY -m gcs --config gcs_config.fakes.json --port 8765 --duration 40
curl.exe -s http://127.0.0.1:8765/api/state ; curl.exe -s http://127.0.0.1:8765/ ; /static/app.js ; /static/app.css
```
- `/api/state`: schema 1, 3 drones: scout sysid 1 scout, deliveryA sysid 2 delivery, deliveryB sysid 3 delivery; all `link.status ok`, `stale false`, age ~0.4 s.
- `/` -> title "RescueSwarm GCS".
- External-URL grep (regex `https?://[^\s"'<>)]+`): `/`, `/static/app.js`, `/static/app.css` -> none. Vendored Leaflet 1.9.4 is unchanged since pass 1 (allowlisted `http://www.w3.org/2000/svg`, `https://leafletjs.com` in leaflet.js; two URLs inside `/* */` comments in leaflet.css, accepted by the reviewer).
- All processes stopped; 0 left.

## Unchanged from pass 1 (not re-run this pass)
Tile caching from EOX (11 tiles, real imagery), the 3-instance ArduCopter SITL run in WSL (`tools/sitl_fleet.sh`), and the Leaflet SHA-512 check. The fix does not touch that code.

## Not verified
- Real telemetry radios, real flight controllers, COM-port hot-replug.
- Browser rendering of the UI (no headless browser available).
- Companion install on a real Pi (see above).
