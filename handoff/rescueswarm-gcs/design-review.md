# Design review: RescueSwarm GCS (design.md, revision 2)

Reviewed against brief.md, environment.md, the worktree sources (fc.py, mission_io.py, make_mission.py, vision.py, geo.py, fake_autopilot.py, main_demo.py, requirements.txt, .gitignore, sitl_test_field.json), the installed pymavlink 2.4.50 dialects, the ArduPilot checkout in WSL (master `e204ca77a8` = `ArduCopter V4.8.0-dev`, plus the release tags `Copter-4.6.3` and `Copter-4.7.1`), and the Leaflet 1.9.4 npm tarball.

Revision 2 resolves all 24 first-pass findings. The survivor encoding, RTL_ALT vs RTL_ALT_M handling, forwarding checks and the make_mission plan now check out against the real sources. What still blocks:
- The pad-column vertical moves (landing, takeoff) are checked only when the pad is granted. An FC-driven RTL arrival, or Recall itself, can put two drones into the same column at crossing altitudes.
- One wrong pymavlink call in the encoding spec.
- A G1 offline-asset test that fails on the vendored leaflet.js.
- A missing settings rule that can deadlock the sequenced landing.
- A drop-id scheme that can wedge DROPPING.
- Forward dependencies from G1/G2 onto G3 types.
- Several underspecified contracts: DeliveryManager, board lifecycle, sysid-mismatch handling in flight, SITL instance isolation.

Verdict: CHANGES_REQUESTED (1 HIGH, 9 MEDIUM, 9 NIT).

## Findings

### 1. HIGH: vertical transits in the pad column are only permission-checked at grant time (sections 14, 15, 13 RTL_ALL)
Brief task 9 requires "delivery descends only if scout beyond horizontal clearance". Today that is only enforced at specific points:
- The pad grant checks `vertical_move_permitted` once.
- During delivery LANDING (SET_MODE LAND), the landing manager's LAND, and TAKING_OFF (LAUNCH climb to the layer), nothing re-checks it. Only DESCENDING-for-drop has a "permission revoked mid-way → HOLD" rule.
- The watchdog cannot fix this either: "a drone in RTL/LAND/AUTO or not commandable cannot yield", so a LAND-vs-RTL pair gives a warning only.

The homes are 1–2 m apart (one 12×12 ft pad), so these are likely sequences, not edge cases:
- **Scout arrives during a landing.** The scout finishes its survey (mission RTL item, FC-driven) and arrives at 20 m over its home while delivery A is descending in LAND from 25 m, or climbing from the pad to 25 m. The two cross at ~1–2 m horizontal separation and < 4 m vertical.
- **Recall reverses a landing.** RTL_ALL sends RTL to a drone that is LANDING at, say, 10 m. ArduCopter RTL climbs it back to its rtl_alt (`max(rtl_alt, current)`) through lower layers that other drones are flying into for their staggered hover. In RECALLING, conflicts are "logged only".

Fix (all in deconfliction.py / scout.py / orchestrator, all pure and unit-tested):
1. **Continuous permission for pad holders.** While a pad holder is in vertical transit (kind "land" and not disarmed, or kind "takeoff" and alt < target − 1), `evaluate` re-runs `vertical_move_permitted(holder, target, others)` every tick.
   - Include predicted positions of other tracks at `sep_lookahead_s`.
   - If it is denied, the holder gets `holds[id] = "pad column: <blocker>"`. It yields with HOLD, which must set GUIDED first when the mode ≠ GUIDED: `hold_position()` = `set_mode("GUIDED")` if needed, then `goto(current)`. `on_commanded_mode` is told, so this is "expected", not an override.
   - It resumes when the hold releases: LAND again for landing, LAUNCH-remaining `GOTO(home, layer)` for takeoff.
   - Change the yield rule to: "a drone in an FC-initiated RTL/LAND/AUTO cannot yield; a drone in a GCS-commanded LAND or takeoff can".
2. **Grant precondition for FC-driven arrivals.** Do not grant land/takeoff while any airborne drone is in RTL mode, is not yet RTL-hovering, and is within `descent_clearance_m + 30 m` of the pad. The landing manager then sequences it normally once it hovers.
3. **RTL_ALL does not reverse pad traffic.** A drone that is the pad holder, or is within `pad_radius_m` of its home with `alt < its rtl_alt − sep_vertical_m`, gets LAND instead of RTL. A pad holder landing continues landing. A drone that just took off goes back down instead of climbing through the layers others are returning to.
4. **Tests.**
   - Scout enters the column during a delivery LAND, and the delivery holds at the current altitude and resumes afterwards.
   - A takeoff is not granted while the scout is RTL-inbound within the radius.
   - Recall with a drone in LANDING: no RTL is sent, the landing continues, and the hold events are logged.

### 2. MEDIUM: `survivor_msg.build` calls `debug_float_array_encode` with the wrong argument order (section 16)
The design specifies `mav.debug_float_array_encode(time_usec, array_id, name, data)`. In pymavlink 2.4.50 the signature is `debug_float_array_encode(self, time_usec: int, name: bytes, array_id: int, data=...)`, which is XML order, not wire order. Copying the spec passes the survivor id as `name` and `b"RSURV"` as `array_id`, so packing fails or produces garbage.
Fix: use keywords so the order cannot be wrong:
```python
def build(mav, r: SurvivorReport, time_usec: int):
    name, array_id, data = encode(r)
    return mav.debug_float_array_encode(time_usec=time_usec, name=name, array_id=array_id, data=data)
```
Also state the wire order separately (`<QH10s58f`: time_usec, array_id, name, data), as it already does.

### 3. MEDIUM: `test_offline_assets.py` second assertion fails on the vendored leaflet.js (section 23)
The test scans every file under `gcs/static/`, including `vendor/leaflet-1.9.4/leaflet.js`. It asserts that no `src=`/`href=`/`url(`/`import`/`fetch(` value starts with `http` or `//`. leaflet.js 1.9.4 contains the attribution-prefix literal `'<a href="https://leafletjs.com" title="A JavaScript library for interactive maps">'` (verified in the npm tarball). So G1's own test fails, and G1 is told not to widen the rules on its own.
Fix:
- Apply the attribute-prefix rule to our own files only (`index.html`, `app.js`, `app.css`).
- For `vendor/**`, apply only the URL-string allowlist, and add a separate assertion that the prefix override is set: `app.js` contains `setPrefix(` with a string that has no `<a`.
- Alternatively, keep one rule with an exact exemption `ALLOWED_ATTR_LITERALS = {'href="https://leafletjs.com"'}` that applies only under `vendor/leaflet-1.9.4/`.

### 4. MEDIUM: missing cross-check `min_layer_gap_m > sep_vertical_m` causes a landing deadlock (section 10, R-rules)
The vertical-permission band is `[min(alt, target) − sep_v, max(alt, target) + sep_v]`, inclusive. The ranges allow `min_layer_gap_m = 3` with `sep_vertical_m = 4` (default), or any gap ≤ sep_v. Example:
- RTL layers are 20/23/26 over homes 1.2 m apart.
- The lowest lander (scout, band [−4, 24]) is always blocked by A hovering at 23.
- The queue grants only its head (lowest first), so nobody lands until the battery failsafe lands all three at once on the pad.

In RUNNING, adjacent transit layers closer than sep_v also trigger watchdog holds on every crossing.
Fix: add rule R13 `layer_vs_sep` (error): `min_layer_gap_m > sep_vertical_m` (strict, because the band is inclusive). Add a test: gap 4 with sep_v 4 → error; the defaults (5 vs 4) and all three presets pass. CONFIG.md documents the interaction.

### 5. MEDIUM: `drop_id = f"{drone}-k{kits_used+1}"` collides after an attempt that released nothing, and wedges DROPPING (section 19, section 8)
After a SERVO_CYCLE that wrote nothing, `kits_used` is unchanged. This happens for: flushed, not commandable, duplicate, or a link/port error with `release_sent=False`. The next drop attempt by that drone computes the same `drop_id`, which is already in `issued_drop_ids`. The DROPPING entry row requires "drop_id not in issued_drop_ids", so no SERVO_CYCLE is emitted and the drone sits in DROPPING forever. If the first attempt actually ran (port error), the executor's executed-id set would also reject it as "duplicate drop_id".
Separately, step 0 does not say what happens for `ok=False, release_sent=False` with any other detail (exception before write, port error).
Fix:
- Add `drops_issued: int` to `DeliveryState`. Use `drop_id = f"{drone}-d{drops_issued + 1}"`, and increment `drops_issued` in the same transition that adds it to `issued_drop_ids`. The kit channel stays `kit_channels[kits_used]`.
- Step-0 rule, in priority order:
  - `release_sent` and `release_acked` → DELIVERED.
  - `release_sent` and not acked → as specified now.
  - Not `release_sent`, any detail → `kits_used` unchanged and the survivor goes back to CONFIRMED. `attempts + 1` unless the detail ∈ {"flushed", "not commandable"}. FAILED at `max_delivery_attempts`.
- Test: a SERVO_CYCLE result `ok=False, release_sent=False, detail="port error"`, followed by a reassignment of the same survivor to the same drone, emits a new SERVO_CYCLE with drop_id `-d2`.

### 6. MEDIUM: G1/G2 depend on types and objects that only exist in G3 (sections 23, 27)
- G1 delivers `api_state.build(pub: PublishedState, …)`, `AppContext(cfg, orchestrator, store, fleet, board, …)` and the "full /api/state skeleton". `PublishedState`, `Orchestrator.published()`, `SettingsStore` (G2) and `SessionLog` (G3) do not exist yet.
- G2 delivers `/api/mission/load` (409 on wrong state, new session folder) and `/api/settings*` (gated by `ALLOWED_ACTIONS`). Both go through `Orchestrator.load_mission/update_settings`, which is G3.

Implementers will invent throwaway shells that G3 then has to rework.
Fix: assign concrete early pieces:
- **G1:** `gcs/published.py` with the full `PublishedState` dataclass. Fields not yet produced get defaults (`mission=MissionCtx(IDLE…)`, `scout=None`, `delivery={}`, `plan=None`, …). `ScoutState`, `DeconflictionResult`, `Survivor` and `DroneCapability` are typed as forward-referenced strings, `Any` until defined. Also a minimal `Orchestrator` with the control thread, inbox, `published()`, and `tick()` that only refreshes snapshots and publishes. `AppContext.store/board` are `None` in G1.
- **G2:** `mission_step` for the IDLE/LOADED rows only, `ALLOWED_ACTIONS` for IDLE/LOADED, `load_mission`, `update_settings`, `load_preset`, `save_preset`, plus `SessionLog` event/operator/write_json, moved from G3 to G2.
- **G3:** extends `mission_step` with the remaining rows, and adds prepare/start/abort/recall.
- Update the section 27 "interfaces later groups rely on" column accordingly.

### 7. MEDIUM: DeliveryManager / NullDeliveryManager contract is incomplete (sections 13, 18, 19)
- `DeliveryManager.step(now, snaps, tracks, deconf, results, mission_state)` has no `health` (needed for the OUT rule), no `commandable`, and no `start_t`. `AssignParams.deadline_t = start_t + …` cannot be computed.
- `work_remaining` uses "capable ids from the previous tick's DeliveryManager", but no accessor exists.
- `__init__` needs `plan: MissionPlan`, which is only final after Prepare. The `Orchestrator` constructor has no delivery-manager parameter, and the design never says when the manager is created.
Fix:
```python
class DeliveryManagerProto(Protocol):
    def step(self, now: float, snaps: dict[str, VehicleState], tracks: dict[str, Track | None],
             deconf: DeconflictionResult | None, results: dict[str, tuple[ActionResult, ...]],
             mission: MissionCtx, health: dict[str, str], commandable: dict[str, bool]
             ) -> tuple[list[Action], dict[str, Intent]]
    def capable_ids(self) -> set[str]
    def states(self) -> dict[str, DeliveryState]          # for PublishedState.delivery
    def deliveries(self) -> tuple[dict, ...]               # for PublishedState.deliveries
DeliveryFactory = Callable[[GcsConfig, BoardView, MissionPlan, dict, VisualConfirm, SessionLog, Callable], DeliveryManagerProto]
```
- `Orchestrator.__init__(…, delivery_factory: DeliveryFactory = NullDeliveryManager.factory)`. The factory is called on COUNTDOWN → RUNNING with the READY plan and the locked settings.
- `NullDeliveryManager` returns `([], {})`, `set()`, `{}`, `()`.
- `mission.start_t` supplies the deadline.

### 8. MEDIUM: SYSID_MISMATCH is "fatal until restart" even when it happens in flight (section 6, section 26)
A single autopilot heartbeat from another sysid makes "every RPC/goto return failure without sending". This applies at any time, including RUNNING. Possible sources: another team's radio on the same NETID/frequency at the venue, or a misbound radio. An airborne, healthy drone then becomes uncommandable: Abort cannot LAND it and Recall cannot RTL it.
Fix: lock the identity on the first valid autopilot heartbeat whose sysid == `cfg.sysid`.
- **Before lock:** a foreign sysid means SYSID_MISMATCH, fatal as now, and Prepare fails.
- **After lock:** foreign-sysid autopilot heartbeats are dropped and counted (`foreign_hb_count` in VehicleState and /api/state). A WARNING is logged once per 10 s, and the `link` checklist item shows `warn`. The link stays OK and commandable.
- Test: a fake with sysid 2 injecting heartbeats on the scout's port after lock does not change `link_status`, and RTL still reaches sysid 1.

### 9. MEDIUM: board lifecycle and report gating are unspecified (sections 16, 17, 13)
- The companion "resends for the agent's lifetime", and nothing restricts when `ingest` accepts reports. Leftover reports from a rehearsal flight, or from before Start (LOADED/READY/COUNTDOWN), create CONFIRMED survivors. At RUNNING the DeliveryManager assigns them, and kits are dropped on stale positions.
- The `MissionBoard` is passed into the `Orchestrator` constructor. Nothing says it is reset when a new mission is loaded from COMPLETE.
Fix:
- `MissionBoard.reset(now)` is called on every `load` that creates a new session (from IDLE/COMPLETE). `BoardView` gets `reset`; `EmptyBoard.reset` is a no-op.
- `on_report` passes the current mission state, and `ingest` accepts reports only in RUNNING or RECALLING. Otherwise the outcome is "ignored" (counter `ignored` in `/api/state.reports`, INFO once per 10 s), and no survivor is created.
- OPERATIONS.md: restart the companion agent before each official run.
- Test: a confirmed report injected in READY creates no survivor; the same report in RUNNING creates S1.

### 10. MEDIUM: the 3-instance SITL procedure shares one `eeprom.bin` (sections 16, 25, 28; `tools/sitl_fleet.sh`)
`AP_HAL_SITL/Storage.cpp` uses the fixed file name `eeprom.bin` in the working directory. Three `sim_vehicle.py -I{i}` processes started from the same directory share that one parameter store. The GCS writes different RTL_ALT/FENCE/stream params per drone, and they overwrite each other. That invalidates the G6 hover-at-25 m check and the TESTING.md rehearsal.
Fix: `tools/sitl_fleet.sh` starts each instance with `--use-dir="$HOME/rsw_sitl/inst{i}"`. The option exists in the checkout's sim_vehicle.py. Add `-w` on the first run only (`--wipe` flag of the script). TESTING.md explains why.

### 11. NIT: lock-ordering statement contradicts the RPC design (section 4)
"No code holds two of these at once" cannot hold: an RPC holds `_rpc_lock` while it sends under `_send_lock`. Replace it with: "Lock order: `_rpc_lock` → `_send_lock`; `_state_lock` is a leaf; listeners and waiters are invoked after `_state_lock` is released; the board lock is never taken while any VehicleLink lock is held."

### 12. NIT: firmware labels for the option bits (sections 12, 16, 28)
`Copter-4.7.1` defines MAVn_OPTIONS bits 0–3 only. UNICAST (bit 4) exists only on master (4.8.0-dev). The check `& (2 | 16)` is harmless on 4.7, because bit 4 is unused there. HARDWARE_SETUP.md should say "bit 4 UNICAST (4.8+)" rather than attributing it to 4.7. MAV_SYSID, MAV_GCS_SYSID, MAVn_*, RTL_ALT_M, WP_SPD and PARAM_ERROR are correctly attributed to 4.7 (verified on 4.7.1).

### 13. NIT: Prepare is slow on ≤ 4.6 because new names are tried first (section 12)
On silent firmware, each absent candidate costs `(retries + 1) × 1.5 s` = 4.5 s. The scout has about 12 absent new-style names (RTL_ALT_M, RTL_ALT_FINAL_M, RTL_CLIMB_MIN_M, WP_SPD, MAV_GCS_SYSID, MAV_SYSID, 4 × MAV3_*, 2 × MAVn_OPTIONS), so about 54 s inside a 5-minute setup.
Fix: order candidates by `param_error_capable`: True → new names first; False → old names first. The fail-safe argument still holds: a lost reply for an existing old name falls through to an absent new name, which resolves `absent` and fails.

### 14. NIT: operator-API timeout outcome unspecified (section 4, 13, 23)
"Wait ≤ 3 s for the result" does not say what HTTP returns on timeout. A large KML plus Router build can exceed 3 s.
Fix: on timeout, return `202 {"pending": true, "op_id": …}`. The command stays queued and is executed. Its result appears in `/api/state.operator_log` with that `op_id`. Abort and recall are never dropped.

### 15. NIT: request size limits conflict (section 23)
"JSON bodies ≤ 64 KB" and "multipart ≤ 5 MB" need a concrete mechanism.
Fix: set `app.config["MAX_CONTENT_LENGTH"] = 6 * 1024 * 1024`. JSON routes check `request.content_length ≤ 65536` before parsing (else 413). `/api/mission/load` checks the file part ≤ 5 MB (`FILE_TOO_LARGE`, 400).

### 16. NIT: `rtl_auto_land = true` lands all drones at once on the shared pad (section 10)
With `RTL_ALT_FINAL = 0`, Recall or FS_GCS makes every FC land itself on homes 1–2 m apart, and the landing manager does nothing. Add a warning rule `R14 auto_land_unsequenced` ("recall landings will not be sequenced"), shown on the settings tab and in CONFIG.md.

### 17. NIT: missing validation for some config keys (sections 5, 24)
- `companion_compid` has no rule. Use: int 1..255, ≠ `compid`, default 191.
- `companion_config.json` is "validated at start" without listing rules. Give the rules:
  - `fc.sysid` 1..254;
  - `fc.compid == 191` (fixed, error otherwise);
  - `min_agl_m` 2..100;
  - `overlap.forward` 0..0.9;
  - `detector.name` ∈ REGISTRY;
  - `conf` 0..1;
  - `clusters.radius_m` 0.5..20;
  - `http.port` 1..65535.

### 18. NIT: Prepare re-plan failure path (section 13)
"prepare (settings_ok and plan_ok) → PREPARING; start prepare threads with plan built from current homes" does not say what happens when the home-aware re-plan has errors, e.g. HOME_OUTSIDE_FENCE.
Fix: re-plan with homes first. On errors, stay in LOADED and return 409 with the validation codes. Only a clean plan enters PREPARING.

### 19. NIT: `check_forwarding.py` and the GCS cannot share a COM port (section 16)
On real hardware the tool's `--gcs COMx` needs the GCS process stopped (Windows COM ports are exclusive). State this in HARDWARE_SETUP.md, and make the tool print "port busy: stop python -m gcs first" on `SerialException`.

## Verified assumptions
- pymavlink 2.4.50 (`common` and `ardupilotmega`), DEBUG_FLOAT_ARRAY:
  - id 350, crc_extra 232, wire format `<QH10s58f`, ordered fields `time_usec, array_id, name, data`;
  - `data` is wire-last despite being float, so it is an extension field; there is no target field;
  - an RSURV with 15 used floats packs to a 92-byte MAVLink 2 frame, and parsing restores 58 floats with src (1, 191).
- PARAM_ERROR is id 345 in both dialects. Fields: `target_system, target_component, param_id, param_index, error`. `MAV_PARAM_ERROR_DOES_NOT_EXIST = 1`.
- Constants:

  | constant | value |
  |---|---|
  | MAV_COMP_ID_MISSIONPLANNER | 190 |
  | MAV_COMP_ID_ONBOARD_COMPUTER | 191 |
  | MAV_SYS_STATUS_SENSOR_RC_RECEIVER | 65536 |
  | MAV_TYPE_ONBOARD_CONTROLLER | 18 |
  | MAV_AUTOPILOT_INVALID | 8 |
  | MAV_TYPE_GCS | 6 |
  | MAV_STATE_ACTIVE / STANDBY | 4 / 3 |
  | MAV_CMD_REQUEST_MESSAGE | 512 |
  | MAV_CMD_DO_SET_MISSION_CURRENT | 224 |
  | MAV_CMD_DO_SET_SERVO | 183 |
  | AUTOPILOT_VERSION | 148 |
  | HOME_POSITION | 242 |
  | TUNNEL | 385 |
  | MAV_FRAME_GLOBAL_RELATIVE_ALT_INT | 6 |

  All `POSITION_TARGET_TYPEMASK_*_IGNORE` names exist. `mavlink_connection` accepts `source_system`, `source_component` and `autoreconnect`.
- `Copter-4.6.3` tag:
  - param names: SYSID_THISMAV, SYSID_MYGCS (255), RTL_ALT, RTL_ALT_FINAL, RTL_CLIMB_MIN, WPNAV_SPEED (cm/s), RTL_CONE_SLOPE;
  - stream rates `SR0_`..`SR6_` map to `chan_parameters[n]`, so SRn is MAVLink channel n;
  - `RTL_ALT_FINAL` is used unclamped;
  - `failsafe.radio` forces LAND;
  - no PARAM_ERROR is sent for unknown names (silent).
- `Copter-4.7.1` tag:
  - param names: MAV_SYSID, MAV_GCS_SYSID, MAVn subgroups (`_chan[0]` = "MAV1", so MAVn is channel n−1), RTL_ALT_M, RTL_ALT_FINAL_M, WP_SPD, RTL_CONE_SLOPE;
  - PARAM_ERROR DOES_NOT_EXIST is sent for unknown reads;
  - NO_FORWARD is MAVn_OPTIONS bit 1;
  - `failsafe.radio` forces LAND; `alt_final_m` is unclamped.
- Master (4.8.0-dev):
  - UNICAST is bit 4.
  - `MAVLink_routing.cpp` forwards target-less messages to every learned route on other channels, skipping links without TX space.
  - Heartbeats go to all active non-private, non-UNICAST channels.
  - The loopback drop only matches `(own sysid, own compid)`, so (1, 191) traffic is forwarded.
  - Any message from sysid 255 on SERIAL1 creates the route.
  - Cone slope ≥ RTL_MIN_CONE_SLOPE lowers the return altitude near home; 0 disables it.
- FS_GCS_ENABLE values (1 RTL, 5 Land), FS_GCS_TIMEOUT, and the GCS failsafe keyed on the GCS sysid's last-seen time. FENCE_ENABLE/TYPE/ACTION/ALT_MAX/MARGIN exist. DO_SET_SERVO is accepted on channels with function 0 (`k_none`).
- SITL:
  - `--serial0` is a valid binary option;
  - `UARTDriver` honours `:wait`;
  - sim_vehicle.py has `--use-dir`, `--sysid`, `--no-mavproxy`;
  - storage is a fixed `eeprom.bin` in the working directory (finding 10).
- Leaflet 1.9.4:
  - the npm `dist.integrity` equals the design's pinned `sha512-nxS1…74PA==`;
  - leaflet.js contains exactly two URL strings, `http://www.w3.org/2000/svg` and `https://leafletjs.com`, the latter also as a literal `href=` (finding 3).
- make_mission.py:
  - `rot_pt`, `long_edge_angle`, `lawnmower`, `path_length` and `write_waypoints` are self-contained;
  - `main()` uses the vertex-mean origin, `long_edge_angle(path_poly)`, the variant loop order (reverse outer, flip0 inner, strict `<`) and the estimate formula the design quotes;
  - running it from the repo root puts the root on `sys.path`, so `from gcs.planner import …` works.
- sitl_test_field.json: path margin 6, fence margin 2, alt 15, speed 3, overlap 0.25/0.35, camera 1920×1080 at 80°, home `[-35.363261, 149.165230]`, matching the design's golden parameters.
- mission_io:
  - `fence_items(fence_ll)` and `mission_items(home, path_ll, alt, speed)` are pure builders;
  - item layout is seq 0 home, 1 DO_CHANGE_SPEED, 2..n−2 waypoints, n−1 RTL, which matches `survey_progress_pct` and `MISSION_START` = `set_mission_current(1)`.
- geo.LocalFrame(lat0, lon0) has the exact `to_xy`/`to_ll` inverse pair the survivor decoding relies on. fc.py has the reader, `state_at` and `set_mode` retry logic, and source 255/191. vision.py exports `Grabber`, `Clusters` (ids from 1, monotonic `confirmed`), `tiled_detect` and `load_detector` (returns None on failure, so `YoloDetector.load` must turn None into `DetectorUnavailable`).
- Current fake_autopilot.py: udpout 127.0.0.1:14560, sysid 1, `OVERRIDE` env var, and `os.environ["MAVLINK20"]=`. It is rewritten in G1, so `test_mavlink20.py` is satisfiable. `.gitignore` has `session_*/` and `out/`. requirements.txt is the unpinned Pi list.

## Unverified or wrong assumptions
- **Wrong:** the `debug_float_array_encode(time_usec, array_id, name, data)` argument order (finding 2).
- **Wrong:** "the offline-asset rules pass on the vendored files". leaflet.js has `href="https://leafletjs.com"` (finding 3).
- **Wrong:** "SITL instances are independent". They share `eeprom.bin` without `--use-dir` (finding 10).
- **Inaccurate (harmless):** UNICAST attributed to 4.7. It is 4.8-dev only (finding 12).
- **Incomplete:** the descent permission only holds at grant time for pad landings/takeoffs (finding 1). Settings ranges allow a layer gap ≤ sep_v, which deadlocks the landing (finding 4).
- **Unverified (cannot be checked here):**
  - that `sim_vehicle.py -A "--serial0 tcp:0"` with `--no-mavproxy` actually starts unblocked (the option exists; the run was not attempted);
  - the EOX s2cloudless URL template and whether its CC BY-NC-SA terms fit the competition use;
  - SiK throughput with RSURV at 5 msg/s alongside three-link telemetry;
  - the real FC firmware version on the drones;
  - leaflet.css contents beyond leaflet.js (only leaflet.js was inspected);
  - actual RTL hover at `RTL_ALT_FINAL` > 10 m in flight (verified only at source level for 4.6.3, 4.7.1 and master).
