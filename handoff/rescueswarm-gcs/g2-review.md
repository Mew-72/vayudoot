# G2 review (tasks 4-6), pass 1

Diff `8733d19..51c6d40` (5 commits) on `feat/rescueswarm-gcs`. `git status` is clean, so there is no uncommitted work. The diff contains no session_* folders, out/, .venv, weights, tiles or presets_user. The only `session_` matches are the source files `gcs/session_log.py` and `tests/test_session_log.py`. No dependencies were added and the requirements files are unchanged.

Verdict: APPROVED (no blockers).

## Evidence read (not re-run)
- g2-verification.md:
  - Full suite: 402 passed.
  - `node --check app.js` exits 0, and test_offline_assets passes.
  - make_mission run: all four SHA256 values equal `baseline-make-mission/hashes.txt`. I compared them line by line.
  - The golden copies in `tests/golden/make_mission_sitl/` hash to the same four values. I checked this with Get-FileHash, a read-only step.
  - Group demo 2.7 with fakes:
    - KML load returns 200, and the state is LOADED with boundary, fence, safe area and scout path.
    - bowtie returns 400 SELF_INTERSECTING and the state is unchanged.
    - Changing the scout altitude to 25 m changes spacing from 22.66 to 31.47.
    - Out-of-range values return 400, and a missing guard returns 403.
    - The session folder held events, operator_log and mission.json, and was cleaned up afterwards.
- Accepted as not verified, consistent with G1: browser rendering of the UI, and real radios/FCs.

## Task 4: mission file loading (`gcs/mission_file.py`)
- Parsers exist for every required format:
  - .waypoints, and .txt only with a QGC WPL header. 5001 rows are preferred, and seq 0 is treated as home.
  - .poly
  - KML, using the largest polygon with a warning.
  - KMZ: doc.kml or the first .kml. The declared size is capped at 20 MB, and the actual read is capped as well.
  - GeoJSON, using the largest exterior ring.
  - CSV with header detection. Without a header, columns are swapped if |col0| > 90, with a warning.
- The validation codes match design §9:
  - Errors: FILE_TOO_LARGE, UNSUPPORTED_FORMAT, UNSAFE_XML, BAD_COORDINATE, TOO_FEW_POINTS, SELF_INTERSECTING (with explain_validity), and AREA_TOO_LARGE above 11.5 ha.
  - Warnings: 10–11.5 ha, under 0.2 ha, non-convex, and more than 100 vertices.
- Server and UI:
  - `/api/mission/load` reads at most 5 MB + 1 byte and sits behind `require_post_guard`.
  - The UI Load button is enabled from `allowed_actions` (app.js:524-528).
  - Boundary, fence and safe area are drawn yellow, red dashed and blue dashed, with the area shown in the plan panel.
- Tests in test_mission_file.py cover:
  - Every fixture format giving the same square.
  - KMZ, with and without doc.kml.
  - bowtie, too_big, two_points, lat 91, .docx and 6 MB files.
  - DOCTYPE and ENTITY declarations.
  - A zip bomb.
  - The L-shape non-convex warning and the 10.5 ha warning band.

## Task 5: settings (`gcs/settings.py`, presets)
- The schema has every brief setting and every row of the §10 table, plus per-drone cruise, RTL and kits fields. The approved defaults are present: scout 18, delivery A 25, delivery B 30, drop height 5 m, layer gap 5 m.
- Cross-check rules R1–R14 are implemented as specified, including R13 as a strict check and R14 and R3-hover as warnings.
- Store behaviour:
  - A field error rejects the whole update.
  - Cross-check errors are stored and the values applied.
  - Lock, load_preset and update raise `SettingsLocked`, which maps to HTTP 409.
  - Preset names are checked against a regex, and built-in names are protected.
  - `snapshot_hash` is a canonical sha256.
- Commands are gated by `ALLOWED_ACTIONS` before the store is touched, so locking is enforced in two layers. The UI goes read-only when locked or when "settings" is not allowed.
- Tests cover:
  - Every rule, both violating and passing, with a guard test that every rule id has cases.
  - Range, type and enum checks parametrized over the schema.
  - All three presets passing cross_check.
  - The lock.
  - The preset round trip.
  - Hash stability.

## Task 6: planner (`gcs/planner.py`, make_mission.py)
- The five functions moved verbatim. make_mission.py imports them, `main()` is untouched, and the outputs are proven unchanged by the hashes plus `test_make_mission_golden.py`.
- Nested areas follow §11:
  - SAFE_EMPTY, FENCE_EMPTY and SAFE_SPLIT errors.
  - The fence is simplified to 60 vertices or fewer, with a containment check.
- Scout planning:
  - `plan_scout` reproduces make_mission exactly; the test compares it with the golden mission.json path, fence and estimates.
  - The plan is recomputed on every settings change in `_replan`.
  - Strip-to-strip legs that cross a notch are routed through `route_gaps`. Convex fields are untouched, and the L-shape scout path test confirms the result stays inside the safe area.
- `Router` and `route_inside` match the design:
  - Visibility graph with Dijkstra.
  - Ends outside the safe area but inside the fence give `adjusted_ends`.
  - A point outside the fence returns None.
- `clamp_drop_point` and `validate_plan` match the design:
  - Clamping flags moved drops and marks far-outside survivors unreachable.
  - Validation codes: SEGMENT_OUTSIDE, HOME_OUTSIDE_FENCE, ESTIMATE_OVER_LIMIT, HOME_OUTSIDE_SAFE, DRONE_FAR_FROM_PAD and NON_CONVEX.
- Plan, three boundaries and estimates are published in `/api/state.plan` and drawn in the UI.
- `gcs.planner` does not import pymavlink; this is tested in a subprocess.

## Orchestrator, session and routes (2.4–2.6)
- `mission_step` covers the IDLE/LOADED/READY/COMPLETE load and settings rows.
- A new session plus `board.reset` happens only when loading from IDLE or COMPLETE. COMPLETE also gives UNLOCK.
- A failed load leaves the state, mission and plan unchanged.
- Operator calls made before any session exists are flushed into the first session.
- The 202 pending response carries an op_id that matches the operator log entry.
- JSON routes enforce the 64 KB limit (413), application/json, exactly the expected keys, and the OpResult code mapping. These are covered by test_server_g2 and test_mission_step_g2.

## Non-blocking observations (no action required for approval)
- Two malformed inputs raise an exception the parser does not catch, so they return HTTP 500 instead of 400. The state stays unchanged in both cases because `_drain_inbox` catches the exception.
  - A KMZ whose actual size exceeds its declared size fails the CRC check (BadZipFile).
  - A CSV made only of empty cells, such as `,,`, raises IndexError.
