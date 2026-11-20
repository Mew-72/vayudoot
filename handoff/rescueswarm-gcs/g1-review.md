# G1 review (tasks 1-3), pass 2

Diff `825e80d..8733d19` (5 commits) on `feat/rescueswarm-gcs`. The working tree is clean. `git ls-files` contains no session_*, out/, .venv, weights, tiles or *.part files (`tiles/` and `presets_user/` are gitignored).

Verdict: APPROVED (no blockers).

## Prior finding
- B1 (the Pi quick start failed at make_mission.py because shapely was missing): resolved.
  - Commit 8733d19 touches only `requirements-companion.txt`. It adds `shapely==2.2.0`, which is the same pin as `requirements.txt`, at line 8.
  - `make_mission.py` imports only stdlib, `shapely.geometry` and `geo`, and `geo.py` imports only `math`. The companion list now covers every step of the README "Raspberry Pi quick start" (README.md:23).
  - Evidence in g1-verification.md (fix pass 1): `make_mission.py sitl_test_field.json --home=...` exits 0 and writes its outputs to a temp dir. pytest: 142 passed, 0 failed, 0 skipped.
  - Re-run after the fix: CLI demo with 3 fakes (sysid 1/2/3, all ok), and the web demo (`/api/state` schema 1, 3 ok drones, no external URLs in `/`, `app.js` or `app.css`).
  - Not verified, and accepted: an actual pip install on a Pi.

## Paths affected by the fix
The fix is a single line in the companion requirements. No GCS code, tests or GCS requirements changed. The no-torch rule applies to the GCS: `requirements.txt` still has no torch or opencv, and torch stays companion-only through ultralytics, as before.

## Re-confirmed from pass 1 (unchanged code, spot-read)
- `gcs/server.py`: loopback bind by default. `_origin_ok`/`require_post_guard` are as in §23. `/tiles/<int:z>/<int:x>/<int:y>` takes integer route params and `valid_tile` range-checks them, so there is no path traversal. A missing tile falls back to the grid PNG with `X-Tile-Fallback`.
- `gcs/vehicle.py`: the GCS heartbeat is MAV_TYPE_GCS with sysid 255 / compid 190. Link status is OK/STALE/LOST from heartbeat age. There is an expected-sysid identity lock.
- `gcs/static/app.js`: the tile attribution from `source.json` is HTML-escaped before it goes to Leaflet. The UI polls only same-origin `/api/state` and `/api/tiles/info`.

Tasks 1-3 meet the brief, design and plan as recorded in pass 1, including the required tests and demos. No new blockers.

## Not verified (accepted, per evidence)
Real radios and flight controllers, COM-port hot-replug, browser rendering of the map and cards, and the companion install on a real Pi.
