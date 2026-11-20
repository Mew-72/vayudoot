# RescueSwarm GCS: technical design

Worktree: `d:/rescue_demo_pack/.worktrees/rescueswarm-gcs` (all paths below are relative to it). Requirements and the 16-task plan are in `d:/rescue_demo_pack/.agents/tasks/rescueswarm-gcs/brief.md` and are not re-opened here.

## 1. Overview

One Python process (`python -m gcs`) owns three MAVLink links (one per radio/COM port), a single control loop, a single mission board and a Flask server bound to 127.0.0.1. The browser UI is static HTML/JS with bundled Leaflet, polling `/api/state`. All flight decisions (mission state, scout state, deconfliction, assignment, delivery state machines, settings/plan validation) are pure functions over immutable inputs that return new state plus a list of `Action`s; a per-drone executor thread is the only code that turns actions into MAVLink commands. The companion agent (`python -m companion`) runs on the scout's Pi/Jetson, reads the FC on TELEM2 with sysid = vehicle sysid and compid 191, runs the detector, and sends survivor reports as `DEBUG_FLOAT_ARRAY` messages that the FC forwards to the GCS radio link. The companion can send only HEARTBEAT and DEBUG_FLOAT_ARRAY (enforced allowlist).

### Locked technology stack
- Python 3.11.9, venv `d:/rescue_demo_pack/.venv/Scripts/python.exe`.
- GCS runtime (pinned, `requirements.txt`): `pymavlink==2.4.50`, `shapely==2.2.0`, `numpy==2.4.6`, `Flask==3.1.3`, `Werkzeug==3.1.9`. Stdlib only otherwise (`urllib`, `zlib`, `xml.etree`, `zipfile`, `csv`, `heapq`, `threading`). No cv2/torch/requests imports anywhere under `gcs/` (exception: optional `cv2` import inside `gcs/video.py` RTSP/UDP relay, guarded by try/except).
- Dev (`requirements-dev.txt`): `-r requirements.txt`, `pytest==8.3.5`, `opencv-python==5.0.0.93` (companion unit tests import `vision.py`, which imports `cv2` at module level; already installed in the venv). Companion tests that import `vision` additionally start with `cv2 = pytest.importorskip("cv2")` so a machine without OpenCV skips rather than errors. pip is missing from the venv: bootstrap with `d:/rescue_demo_pack/.venv/Scripts/python.exe -m ensurepip --upgrade` then `-m pip install -r requirements-dev.txt`.
- Companion (`requirements-companion.txt`): `pymavlink==2.4.50`, `numpy==2.4.6`, `Flask==3.1.3`, `ultralytics==8.4.175`, `ncnn==1.0.20260526`; OpenCV from apt on Pi (`python3-opencv`), `opencv-python==5.0.0.93` on dev machines (comment line). The current root `requirements.txt` is the Pi install list; it becomes the GCS list, and the README Pi/companion install section is changed in G1 to `pip install -r requirements-companion.txt` (G6 re-checks it).
- Browser: Leaflet **1.9.4** runtime files vendored at `gcs/static/vendor/leaflet-1.9.4/` (`leaflet.js`, `leaflet.css`, `images/*.png` only). Provenance lives outside the served tree at `third_party/leaflet-1.9.4/` (`LICENSE`, `SOURCE.txt` with the npm tarball URL `https://registry.npmjs.org/leaflet/-/leaflet-1.9.4.tgz`, the tarball's npm `dist.integrity` value, and the SHA256 of each vendored file). Fetched once at development time (G1), never at runtime. G1 procedure: download the tarball with `urllib.request`, verify its SHA-512 against the pinned npm `dist.integrity` `sha512-nxS1ynzJOmOlHp+iL3FyWqK89GtNL8U8rvlMOsQdTTssxZwCXh8N2NB3GDQOL+YR3XnWyZAxwQixURb+FA74PA==` (read from `https://registry.npmjs.org/leaflet/1.9.4` during this design; the same check applies to a user-supplied tarball), extract `package/dist/{leaflet.js,leaflet.css,images/*}`. If the network fetch fails, G1 stops and asks the user (send_message warning) to place `leaflet-1.9.4.tgz` in `third_party/`; it never substitutes another version or a CDN link.
- MAVLink 2 everywhere: DEBUG_FLOAT_ARRAY (id 350) has no MAVLink 1 encoding. Every module that imports pymavlink does `os.environ.setdefault("MAVLINK20", "1")` on the line before its first pymavlink import: `gcs/vehicle.py`, `gcs/preflight.py`, `gcs/executor.py`, `gcs/orchestrator.py`, `gcs/__main__.py`, `survivor_msg.py`, `companion/fc_link.py`, `companion/__main__.py`, `fake_autopilot.py`, `tools/run_fakes.py`, `tools/inject_survivor.py`, `tools/check_forwarding.py`, `tests/conftest.py`. A test (`tests/test_mavlink20.py`) greps every `*.py` under `gcs/`, `companion/`, `tools/` and the root for `from pymavlink`/`import pymavlink` and asserts the setdefault line precedes it. `gcs/__init__.py` stays empty; `gcs/planner.py` imports `mission_io` lazily inside `scout_mission_items()` so `make_mission.py` (which imports `gcs.planner`) never loads pymavlink.

## 2. File layout and reuse

```
gcs/__init__.py            empty (make_mission imports gcs.planner; keep it light)
gcs/__main__.py            CLI: python -m gcs [--config gcs_config.json] [--cli] [--host 127.0.0.1] [--port 8000]
gcs/config.py              gcs_config.json loader + validation -> GcsConfig, DroneConfig
gcs/vehicle.py             VehicleLink (generalised fc.py)
gcs/fleet.py               Fleet (owns links), LocalTrack adapter
gcs/mission_file.py        boundary parsers + validation
gcs/settings.py            schema, validation rules, presets, SettingsStore (lock)
gcs/planner.py             nested areas, lawnmower (moved from make_mission), Router/route_inside, clamp_drop_point, validate_plan
gcs/preflight.py           checks, firmware param resolution, param apply, fence/mission upload, checklist
gcs/executor.py            Action dataclasses + per-drone ActionExecutor threads
gcs/orchestrator.py        mission state machine (pure mission_step) + Orchestrator control loop, override detector, operator API
gcs/scout.py               scout state machine (pure) + RTL-hover landing manager
gcs/deconfliction.py       pad queue, vertical-move permission, separation watchdog (pure) + DeconflictionMonitor
gcs/board.py               MissionBoard (survivors + drone capability)
gcs/assign.py              pure assignment
gcs/delivery.py            pure delivery state machine + DeliveryManager + VisualConfirm hook
gcs/progress.py            coverage / progress / completion maths (pure)
gcs/session_log.py         session folder writer thread
gcs/video.py               VideoSource relays (MJPEG; optional RTSP/UDP via cv2)
gcs/tiles.py               slippy tile maths, tile lookup, grid-fallback PNG
gcs/server.py              Flask app factory create_app(ctx), all routes
gcs/api_state.py           builds /api/state dict from published snapshots
gcs/static/index.html, app.js, app.css, vendor/leaflet-1.9.4/{leaflet.js,leaflet.css,images/*.png}
third_party/leaflet-1.9.4/  LICENSE, SOURCE.txt (provenance + hashes; not served)
gcs/board_view.py          BoardView protocol + EmptyBoard (G3; MissionBoard implements it in G4)
gcs/presets/*.json         built-in presets (default, low_ceiling, high_ceiling)
survivor_msg.py            (repo root, next to geo.py) survivor-report encode/decode; deps: geo.py + pymavlink only
companion/__init__.py, __main__.py, agent.py, fc_link.py (ReadOnlyFCLink), survey.py, reporter.py, http.py,
companion/detectors/__init__.py (Detector protocol, registry), yolo.py, grounding_dino.py (stub), stub.py
companion_config.json      companion settings (camera, detector, overlap, min_agl, http port, fc port)
fake_autopilot.py          (root, extended) FakeAutopilot class + CLI
tools/cache_tiles.py, tools/run_fakes.py, tools/inject_survivor.py, tools/check_forwarding.py, tools/sitl_fleet.sh
gcs_config.json            real radios (COM placeholders);  gcs_config.sitl.json;  gcs_config.fakes.json
tests/conftest.py, tests/test_*.py, tests/fixtures/missions/*, tests/golden/make_mission_sitl/*
docs/CONFIG.md OPERATIONS.md SAFETY.md HARDWARE_SETUP.md TESTING.md
pytest.ini                 [pytest] testpaths = tests ; pythonpath = . ; markers = integration, e2e
.gitattributes             tests/golden/** -text ; *.png binary ; *.kmz binary
.gitignore additions       tiles/  presets_user/  (session_*/ and out/ already ignored)
```

Reuse / move:
- `fc.py` stays unchanged (used by `main_demo.py`). `gcs/vehicle.py` is a rewrite of its ideas (reader thread, snapshot, `state_at` interpolation, set_mode retry loop, param read-back) with: GCS identity sysid 255 / compid 190 (MAV_COMP_ID_MISSIONPLANNER), heartbeat MAV_TYPE_GCS, expected-sysid check, waiter-based request/response instead of a shared clearable queue, HOME_POSITION, extra messages. `companion/fc_link.py` reuses `fc.py`'s reader/`state_at` logic but with source_system = vehicle sysid, source_component = 191 and an outgoing-message allowlist.
- `mission_io.py` stays unchanged. GCS reuses its pure builders `mission_io.fence_items(fence_ll)` and `mission_io.mission_items(home, path_ll, alt, speed)`; the upload handshake (clear, count, serve MISSION_REQUEST(_INT), ACK, read-back count) is re-implemented as `VehicleLink.upload_items/clear_items/count_items` with the same algorithm on the waiter API.
- `make_mission.py`: functions `rot_pt`, `long_edge_angle`, `lawnmower`, `path_length`, `write_waypoints` move verbatim into `gcs/planner.py`; `make_mission.py` deletes its copies and does `from gcs.planner import rot_pt, long_edge_angle, lawnmower, path_length, write_waypoints`. Its `main()` body is untouched, so outputs are byte-identical. Guard: `tests/test_make_mission_golden.py` runs `make_mission.py sitl_test_field.json --out <tmp>` in a subprocess and byte-compares the four files with `tests/golden/make_mission_sitl/` (copy only `fence.poly`, `mission.json`, `mission.waypoints`, `preview.geojson` from `d:/rescue_demo_pack/.agents/tasks/rescueswarm-gcs/baseline-make-mission/`, not `hashes.txt`; SHA256 listed in environment.md and asserted by the test; marked `-text` in .gitattributes so CRLF bytes are preserved). `gcs.planner.plan_scout` uses the same functions and keeps make_mission's variant iteration order exactly (outer loop `reverse` in (False, True), inner `flip0` in (False, True), replace best only on strict `<`). A second test builds `build_areas`/`plan_scout` with the SITL field's own parameters read from `sitl_test_field.json` (path margin 6, fence margin 2, alt 15, speed 3, overlap side 0.25 / forward 0.35, camera from the file, home `[-35.363261, 149.165230]`), not the GCS defaults, and asserts `[list(p) for p in plan.path_ll] == mission_json["path"]` (exact: floats round-trip through JSON repr).
- `vision.py` unchanged; companion imports `Grabber`, `Clusters`, `tiled_detect` from it (no copy). `geotag.py`, `geo.py` reused as-is by companion, planner and `survivor_msg.py`.
- `webui.py`/`ui_assets.py` remain for the legacy single-drone path. New GCS UI is `gcs/static/`. `report.py` is extended (G5) with a multi-drone mode; template `REPORT_GCS_HTML` + `DRAW_MULTI_JS` added to `ui_assets.py` (self-contained canvas, no tiles).
- `main_demo.py` stays; README/docs mark it legacy and warn that `fc.py` uses source_system 255 which masks FS_GCS if run on a companion.

## 3. Conventions

- Positions: WGS84 degrees as Python float (`lat`, `lon`); altitudes in metres relative to the drone's home (ArduPilot relative_alt), `alt_rel_m`; local planar frame `geo.LocalFrame(lat0, lon0)` with x = east m, y = north m. The mission frame origin = mean of boundary vertices (same as make_mission). Speeds m/s, durations s, times `time.monotonic()` seconds internally, ISO-8601 local wall time in logs.
- Drone ids: strings from config (`"scout"`, `"deliveryA"`, `"deliveryB"`). Survivor display ids `"S1"`, `"S2"`… assigned by the board in first-seen order.
- Logging: stdlib `logging`, logger per module (`gcs.vehicle`, …). INFO = state transitions/operator actions; WARNING = recoverable degradation (stale link, rejected report, hold, fallback); ERROR = failed command/upload, illegal transition, exception caught; CRITICAL = global failsafe. Every WARNING+ is also a session event and appears in `/api/state.events`.

## 4. Threading model

| Thread | Count | Does | Never does |
|---|---|---|---|
| link reader | 1 per VehicleLink | `recv_match` loop, updates state under `_state_lock`, resolves waiters, calls listeners | block > 0.5 s, call other links |
| link heartbeat | 1 per VehicleLink | GCS HEARTBEAT 1 Hz (only `_send_lock`) | take `_rpc_lock` (so heartbeats never stall behind an RPC) |
| control | 1 | `Orchestrator.tick()` at 5 Hz: pure decisions, submits actions | blocking I/O |
| executor | 1 per drone | runs actions (RPCs with acks) in priority order | decide policy |
| prepare | 1 per drone, only in PREPARING | checks, params, uploads | run outside PREPARING |
| Flask (werkzeug threaded) | per request | reads published snapshot; operator commands go to control-thread inbox and wait ≤ 3 s for the result | mutate state directly |
| video relay | 1 per configured URL | pull frames, keep latest | — |
| session writer | 1 | drains a queue to files | — |

Single-writer rule: mission/scout/delivery/deconfliction state is mutated only on the control thread. Shared objects with their own locks: `VehicleLink` (`_send_lock`, `_state_lock`, `_rpc_lock`), `MissionBoard._lock` (ingest from scout reader thread, reads from control/Flask), `SettingsStore._lock`, `VideoSource._lock`. No code holds two of these at once. Listeners run on reader threads and must only take the board lock and return (`ingest` never calls the planner; drop points are recomputed on the control thread from `board.stale_drops()`). The control thread publishes an immutable `PublishedState` each tick by reference assignment; Flask reads it lock-free.

## 5. gcs_config.json and gcs/config.py

```json
{
  "gcs":   {"host": "127.0.0.1", "port": 8000, "sysid": 255, "compid": 190, "session_root": ".",
            "link_stale_s": 3.0},
  "tiles": {"dir": "tiles", "default_source": "eox_s2cloudless_2020",
            "sources": {"eox_s2cloudless_2020": {"url": "https://tiles.maps.eox.at/wmts/1.0.0/s2cloudless-2020_3857/default/g/{z}/{y}/{x}.jpg",
                        "ext": "jpg", "max_zoom": 16, "attribution": "Sentinel-2 cloudless 2020 by EOX IT Services GmbH (modified Copernicus Sentinel data 2020), CC BY-NC-SA 4.0"},
                        "custom": {"url": "", "ext": "png", "max_zoom": 20, "attribution": "set me"}}},
  "camera": {"hfov_deg": 80.0, "width": 1920, "height": 1080},
  "drones": [
    {"id": "scout", "name": "Scout", "role": "scout", "connection": "COM5", "baud": 57600, "sysid": 1,
     "color": "#00c853", "companion_compid": 191,
     "video_url": "http://192.168.50.11:8080/video", "detection_url": "http://192.168.50.11:8080/last.jpg"},
    {"id": "deliveryA", "name": "Delivery A", "role": "delivery", "connection": "COM6", "baud": 57600, "sysid": 2,
     "color": "#2979ff", "kit_capacity": 5, "battery_cells": 4,
     "servo": {"channel": 9, "hold_pwm": 1100, "release_pwm": 1900, "kit_channels": null},
     "video_url": null, "detection_url": null},
    {"id": "deliveryB", "...": "same shape, sysid 3, COM7, color #ff6d00"}
  ]
}
```
`gcs_config.sitl.json` uses `tcp:127.0.0.1:5762/5772/5782`; `gcs_config.fakes.json` uses `udpin:127.0.0.1:14551/14552/14553`.

`load_config(path) -> GcsConfig` (frozen dataclasses `GcsConfig(gcs, tiles, camera, drones: tuple[DroneConfig,...])`, `DroneConfig(id, name, role, connection, baud, sysid, color, compid=1, companion_compid=191, kit_capacity=0, battery_cells=0, servo: ServoConfig|None, video_url, detection_url)`, `ServoConfig(channel, hold_pwm, release_pwm, kit_channels: tuple[int,...]|None)`). Validation (fatal `ConfigError` at startup with the JSON path in the message): ids unique `^[A-Za-z][A-Za-z0-9_]{0,15}$`; exactly 1 scout and ≥1 delivery; sysid int 1..254, unique, ≠ gcs.sysid; connection non-empty; baud ∈ {9600,19200,38400,57600,115200,230400,460800,921600}; delivery requires servo with channel 1..16, pwm 800..2200, hold ≠ release, kit_capacity 1..10, `kit_channels` null or length == kit_capacity; battery_cells 0 (unknown, voltage params skipped) or 1..14; URLs null or scheme in {http, https, rtsp, udp}; host string; port 1..65535. If host is not loopback, `__main__` logs WARNING "GCS UI has no authentication; binding to <host> exposes abort/recall to the network".

## 6. gcs/vehicle.py: VehicleLink

```python
class LinkStatus(str, Enum): CONNECTING="connecting"; OK="ok"; STALE="stale"; LOST="lost"; SYSID_MISMATCH="sysid_mismatch"; PORT_ERROR="port_error"

@dataclass(frozen=True)
class VehicleState:
    drone_id: str; role: str; sysid: int
    link_status: LinkStatus; link_age_s: float | None        # since last autopilot HEARTBEAT; None = never
    sysid_seen: int | None                                    # autopilot sysid seen on this port (mismatch diagnostics)
    lat: float | None; lon: float | None; alt_rel_m: float; alt_msl_m: float | None
    vn: float; ve: float; vd: float                           # m/s from GLOBAL_POSITION_INT
    heading_deg: float; groundspeed_mps: float
    pos_age_s: float | None
    mode: str; custom_mode: int | None; armed: bool
    landed_state: str                                         # "undefined"|"on_ground"|"in_air"|"takeoff"|"landing" (EXTENDED_SYS_STATE)
    batt_pct: int; batt_v: float                              # -1 unknown
    gps_fix: int; sats: int; hdop: float
    home: tuple[float, float, float] | None                   # lat, lon, alt_msl from HOME_POSITION
    mission_seq: int | None; mission_reached: int | None
    servo_pwm: tuple[int, ...]                                # SERVO_OUTPUT_RAW ch1..16 (0 unknown)
    fw_version: str | None                                    # "4.6.2" from AUTOPILOT_VERSION
    companion_age_s: float | None                             # last HEARTBEAT from (sysid, companion_compid)
    companion_status: int | None                              # that heartbeat's system_status (MAV_STATE_ACTIVE=4 = companion has fresh FC data, STANDBY=3 = not)
    rc_present: bool | None; rc_healthy: bool | None          # SYS_STATUS bit MAV_SYS_STATUS_SENSOR_RC_RECEIVER (65536) in present / health masks
    statustext: tuple[str, ...]                               # last 10
    t: float                                                  # monotonic time of snapshot

@dataclass(frozen=True)
class CommandResult: accepted: bool; result: int | None; detail: str = ""

class VehicleLink:
    def __init__(self, cfg: DroneConfig, *, gcs_sysid=255, gcs_compid=190, stale_s=3.0,
                 clock=time.monotonic, connect=mavutil.mavlink_connection): ...
    def start(self) -> None                 # non-blocking: spawns reader+heartbeat; reader (re)opens the port
    def wait_connected(self, timeout: float) -> bool
    def close(self) -> None
    def snapshot(self) -> VehicleState
    def state_at(self, t: float) -> tuple | None              # (lat, lon, alt, roll, pitch, yaw) interpolated, like fc.py
    def add_listener(self, msg_type: str, fn: Callable[[Any, float], None]) -> None   # fn(msg, t_mono) on reader thread
    # RPCs: thread-safe, serialised by _rpc_lock, never raise on link problems (return False/None/CommandResult(False))
    def command_long(self, cmd: int, params: Sequence[float] = (), timeout=3.0, retries=1) -> CommandResult
    def set_mode(self, name: str, timeout=5.0) -> bool        # DO_SET_MODE + verify via HEARTBEAT, as fc.py
    def arm(self, timeout=10.0) -> bool;  def disarm(self, force=False) -> bool
    def takeoff(self, alt_m: float) -> CommandResult         # NAV_TAKEOFF param7
    def change_speed(self, mps: float) -> CommandResult       # DO_CHANGE_SPEED [1, mps, -1]
    def goto(self, lat: float, lon: float, alt_rel_m: float) -> None   # SET_POSITION_TARGET_GLOBAL_INT, no ack
    def hold_position(self) -> None                           # goto(current lat, lon, alt)
    def set_servo(self, channel: int, pwm: int, timeout=2.0) -> CommandResult  # DO_SET_SERVO (183)
    def set_mission_current(self, seq: int) -> bool           # MISSION_SET_CURRENT msg, fallback MAV_CMD_DO_SET_MISSION_CURRENT (224); verify MISSION_CURRENT
    def get_param(self, name: str, timeout=1.5, retries=2) -> ParamRead      # tri-state, see below
    def probe_param_errors(self) -> bool | None                # True: FC answers unknown names with PARAM_ERROR; False: silent; None: link down
    def set_param(self, name: str, value: float, timeout=2.0, retries=2) -> bool   # read-back |v - value| < 1e-3*max(1,|value|)
    def set_message_interval(self, msg_id: int, hz: float) -> bool
    def request_message(self, msg_id: int) -> bool            # MAV_CMD_REQUEST_MESSAGE (512)
    def clear_items(self, mission_type: int) -> bool
    def upload_items(self, items: list[dict], mission_type: int, timeout=15.0) -> bool   # items from mission_io builders
    def count_items(self, mission_type: int) -> int | None
```

Connection and identity. The reader opens `connect(cfg.connection, baud=cfg.baud, source_system=255, source_component=190, autoreconnect=True)`; on `SerialException`/`OSError` status = PORT_ERROR, WARNING once per transition, retry every 3 s (recoverable: USB hub/radio replug). Only HEARTBEATs with `autopilot != MAV_AUTOPILOT_INVALID` and `type != MAV_TYPE_GCS` and `compid == cfg.compid` count as the vehicle. If such a heartbeat comes from a sysid other than `cfg.sysid`: status SYSID_MISMATCH, `sysid_seen` set, ERROR logged once, and every RPC/goto returns failure without sending (fatal for that drone until restart; checklist shows it). Messages from `(cfg.sysid, cfg.companion_compid)` are accepted (HEARTBEAT updates `companion_age_s` and `companion_status`; DEBUG_FLOAT_ARRAY goes to listeners). SYS_STATUS sets `rc_present = bool(present & 65536)` and `rc_healthy = bool(health & 65536)`. Messages from other sysids are dropped (counter only).

Link age: `link_age_s = now - last autopilot heartbeat`; status OK if ≤ `stale_s` (gcs_config, 3 s), STALE if ≤ settings `link_lost_s`, else LOST. Orchestrator reads `link_lost_s` from settings and passes it in `Fleet.set_lost_threshold()`.

On first heartbeat and on every LOST/PORT_ERROR → OK transition the reader schedules (on a short helper thread so the reader never blocks) stream setup: SET_MESSAGE_INTERVAL GLOBAL_POSITION_INT 5 Hz, ATTITUDE 4 Hz, GPS_RAW_INT 2, SYS_STATUS 1, VFR_HUD 2, EXTENDED_SYS_STATE 1, MISSION_CURRENT 1, SERVO_OUTPUT_RAW 2 (delivery only), HOME_POSITION 0.5; then REQUEST_MESSAGE for AUTOPILOT_VERSION (148) and HOME_POSITION (242). Failures are WARNING only. HOME_POSITION is also re-requested 2 s after an arm transition (ArduPilot resets home on arming).

Request/response. A waiter is `(types, predicate, Queue)` registered before the send and removed after; the reader offers every message to all waiters. `_rpc_lock` makes each RPC a transaction so concurrent callers cannot steal each other's acks.

Param reads are tri-state:
```python
@dataclass(frozen=True)
class ParamRead: status: str; value: float | None          # status: "ok" | "absent" | "timeout"
```
`get_param(name)` sends PARAM_REQUEST_READ (param_index −1) and waits for either PARAM_VALUE with matching `param_id`, or PARAM_ERROR (id 345 in the installed pymavlink 2.4.50 ardupilotmega/common dialects: `target_system, target_component, param_id char[16], param_index int16, error uint8`) with matching `param_id`. PARAM_VALUE → `ok`. PARAM_ERROR with `error == MAV_PARAM_ERROR_DOES_NOT_EXIST` (1) → `absent` immediately (no retry). Any other PARAM_ERROR code → `timeout`-equivalent failure with detail (logged WARNING). No reply after `retries + 1` attempts → `timeout`. ArduPilot ≤ 4.6 stays silent for unknown names; 4.7-dev answers PARAM_ERROR. `VehicleLink.param_error_capable: bool | None` is set by `probe_param_errors()` (reads the deliberately unknown name `RSW_PROBE_X`): True if PARAM_ERROR came back, False on timeout, cached for the connection. Name resolution in section 12 uses it.

`goto` uses frame MAV_FRAME_GLOBAL_RELATIVE_ALT_INT and type_mask = IGNORE_VX|VY|VZ|AX|AY|AZ|YAW|YAW_RATE built from `mavutil.mavlink.POSITION_TARGET_TYPEMASK_*`. There is no ack; the delivery state machine re-sends its current target every 2 s.

## 7. gcs/fleet.py

```python
class Fleet:
    def __init__(self, config: GcsConfig, *, link_factory=VehicleLink, clock=time.monotonic)
    links: dict[str, VehicleLink]            # by drone id, config order
    def start(self) -> None; def close(self) -> None
    def snapshots(self) -> dict[str, VehicleState]
    def set_lost_threshold(self, seconds: float) -> None
    def scout_id(self) -> str; def delivery_ids(self) -> list[str]
    def cli_table(self) -> str               # used by `python -m gcs --cli` (1 Hz refresh): id role sysid link age mode armed batt gps alt
@dataclass(frozen=True)
class Track:                                # deconfliction/assignment view, local metres
    drone_id: str; role: str; x: float; y: float; alt: float; vx: float; vy: float; vz_up: float
    airborne: bool; pos_age_s: float; commandable: bool; mode: str
def to_track(state: VehicleState, frame: LocalFrame, commandable: bool) -> Track | None   # None if no position
```
`airborne = armed and (landed_state == "in_air" or alt_rel_m > 0.5)`.

## 8. gcs/executor.py

```python
@dataclass(frozen=True) class Action: drone_id: str; kind: str; args: dict; action_id: str; priority: int
# kinds and priority (lower runs first; a priority-0 action flushes the queue):
#  LAND(0) RTL(0)              -> set_mode, up to 5 attempts 2 s apart until mode observed
#  LAUNCH(1) {alt}             -> set_mode GUIDED, arm, takeoff(alt); fails fast at the first failed step
#  SET_MODE(1) {mode}
#  SERVO_CYCLE(1) {drop_id, channel, release_pwm, hold_pwm, dwell_s}
#  CHANGE_SPEED(2) {mps}  MISSION_START(1)  (set_mission_current(1) + set_mode AUTO)
#  GOTO(3) {lat, lon, alt} HOLD(3)  -> coalesced: a newer GOTO/HOLD for a drone replaces a queued one
@dataclass(frozen=True) class ActionResult: action_id: str; drone_id: str; kind: str; ok: bool; detail: str; t: float; data: dict
class ActionExecutor:
    def __init__(self, fleet: Fleet, on_commanded_mode: Callable[[str, str, float], None], clock=time.monotonic, threads: bool = True)
    def process_one(self, drone_id: str) -> bool        # threads=False (tests): run the next queued action synchronously; False if queue empty
    def submit(self, actions: Iterable[Action]) -> None
    def drain_results(self) -> list[ActionResult]       # called by control thread each tick
    def set_commandable(self, drone_id: str, allowed: bool) -> None   # False -> queue cleared, all later submits dropped (logged)
```
Queue, preemption and flush semantics (per drone; one executor thread per drone works its own priority queue):
- Ordering: lowest priority value first, FIFO within a priority. GOTO/HOLD coalesce (a newer one replaces the queued one; the replaced one gets `ActionResult(ok=False, detail="superseded")`).
- Submitting a priority-0 action (RTL/LAND) flushes every queued action of priority ≥ 1 for that drone. Each flushed action produces `ActionResult(ok=False, detail="flushed")`. No action is ever dropped without a result (that includes `set_commandable(False)` clearing, detail "not commandable", and submits rejected while not commandable).
- In-flight actions are not interrupted, with one exception: LAUNCH checks a per-drone `preempt` event between its steps (after set_mode GUIDED, after arm, before takeoff) and returns `ok=False, detail="preempted"` when it is set. A priority-0 submit sets `preempt`; the executor clears it when it dequeues the priority-0 action. SERVO_CYCLE is never preempted: it always completes release and hold, bounded by 3 × 2 s + dwell (≤ 5 s) + 3 × 2 s ≤ 17 s, so a released kit is always followed by the hold PWM and the result is always reported. Mode commands (RTL/LAND/SET_MODE/MISSION_START) and CHANGE_SPEED are short RPCs and finish normally. The priority-0 action runs next.
- A second priority-0 action while one is queued replaces it (the replaced one gets detail "superseded"). An in-flight RTL also checks `preempt` between its retry attempts, so LAND (Abort after Recall) starts within one attempt (≤ 2 s) instead of waiting for all five RTL retries; a LAND in flight is never preempted by RTL (the orchestrator never submits RTL after LAND anyway, EMERGENCY is terminal until COMPLETE).

`on_commanded_mode` is called before each mode command so the override detector knows the expected mode. SERVO_CYCLE: `set_servo(release)` up to 3 tries (DO_SET_SERVO is idempotent at PWM level, re-sending the same PWM does not create a second cycle), sleep `dwell_s`, `set_servo(hold)` up to 3 tries; result data `{release_sent: bool, release_acked, hold_acked, t_release}` (`release_sent` = at least one DO_SET_SERVO with release_pwm was written to the link; `release_acked` = a COMMAND_ACK ACCEPTED for one of them). The executor keeps a set of executed `drop_id`s and rejects (ERROR log, result ok=False detail "duplicate drop_id") any second SERVO_CYCLE with the same id: second layer of the once-per-kit guarantee. Executor exceptions are caught per action → result ok=False, ERROR log.

## 9. gcs/mission_file.py

```python
@dataclass(frozen=True)
class MissionFile: name: str; source_format: str; boundary_ll: tuple[tuple[float, float], ...]
                   home_ll: tuple[float, float] | None; area_m2: float; warnings: tuple[str, ...]
class MissionFileError(ValueError): code: str; detail: str
def parse_mission_file(filename: str, data: bytes) -> MissionFile          # dispatch by extension (case-insensitive)
def parse_waypoints(text) / parse_poly(text) / parse_kml(text) / parse_kmz(data) / parse_geojson(text) / parse_csv(text)
       -> tuple[list[(lat, lon)], home_ll | None, warnings]
def validate_boundary(points, *, max_area_ha=10.0, tolerance=0.15) -> (area_m2, warnings)   # raises MissionFileError
```
Rules: size ≤ 5 MB (`FILE_TOO_LARGE`); extension ∈ {.waypoints, .txt (QGC WPL header), .poly, .kml, .kmz, .geojson, .json, .csv} else `UNSUPPORTED_FORMAT`. `.waypoints`: header must start `QGC WPL`; if any row has command 5001 (fence inclusion vertex) use those rows in order, else all command-16 rows with seq > 0 and non-zero lat/lon; seq 0 non-zero = home_ll. `.poly`: `lat lon` per line, `#` comments. KML: first `Polygon/outerBoundaryIs/LinearRing/coordinates` (`lon,lat[,alt]`), choose the largest if several (warning); KMZ: zip, `doc.kml` else first `*.kml`, reject if total uncompressed > 20 MB. GeoJSON: FeatureCollection/Feature/Polygon/MultiPolygon, largest polygon exterior ring, `[lon, lat]`. CSV: header containing lat/latitude and lon/lng/longitude (any order); no header → columns `lat,lon`, and if any |col0| > 90 swap with warning. Common: drop closing duplicate and consecutive duplicates; lat ∈ [-90,90], lon ∈ [-180,180] (`BAD_COORDINATE`); ≥ 3 distinct vertices (`TOO_FEW_POINTS`); polygon in mission LocalFrame must be `is_valid` (`SELF_INTERSECTING`, detail from `shapely.validation.explain_validity`); area > 10 ha × 1.15 → `AREA_TOO_LARGE` (error); 10–11.5 ha → warning; < 0.2 ha → warning; non-convex → warning (routes use route_inside); > 100 vertices → warning. XML parsed with `xml.etree.ElementTree` (DOCTYPE/ENTITY declarations rejected: `UNSAFE_XML`). Errors are recoverable: HTTP 400 `{error: code, detail}`, state unchanged, operator-log entry, WARNING log.

## 10. gcs/settings.py

```python
@dataclass(frozen=True)
class FieldSpec: key: str; label: str; group: str; unit: str; type: str   # "float"|"int"|"enum"|"bool"|"float_or_null"
                 default: Any; min: float | None; max: float | None; choices: tuple | None; help: str
@dataclass(frozen=True) class Issue: rule: str; keys: tuple[str, ...]; message: str
@dataclass(frozen=True) class ValidationReport: errors: tuple[Issue, ...]; warnings: tuple[Issue, ...]; ok: bool
def build_schema(cfg: GcsConfig) -> dict[str, FieldSpec]                     # global + per-drone fields
def defaults(schema) -> dict[str, Any]
def check_fields(values, schema) -> list[Issue]                               # type/range/choice per field
def cross_check(values, cfg) -> ValidationReport                              # rules below
class SettingsLocked(Exception)
class SettingsStore:
    def __init__(self, cfg, schema, preset_dirs=("gcs/presets", "presets_user"))
    def current(self) -> dict[str, Any]                     # copy
    def report(self) -> ValidationReport
    def update(self, changes: dict) -> ValidationReport      # raises SettingsLocked; field errors -> nothing applied, report has them
    def lock(self) -> None; def unlock(self) -> None; locked: bool
    def list_presets(self) -> dict[str, list[str]]           # {"builtin": [...], "user": [...]}
    def load_preset(self, name) -> ValidationReport          # = update(preset values); unknown keys ignored with warning
    def save_preset(self, name) -> None                      # presets_user/<name>.json, name ^[A-Za-z0-9_-]{1,40}$
    def snapshot_hash(self) -> str                           # sha256 of canonical JSON (used to prove the plan matches locked settings)
```
Cross-check errors do not block saving values (the operator fixes fields one at a time) but block Prepare/Ready. Field-level errors reject the whole update (HTTP 400).

Schema (unit, default, inclusive range). Per-drone keys are `drone.<id>.<field>`; `<i>` is the 0-based index of a delivery drone in config order.

| key | unit | default | range | maps to |
|---|---|---|---|---|
| scout_speed_mps | m/s | 5.0 | 1–12 | scout WP speed, mission DO_CHANGE_SPEED |
| overlap_side | fraction | 0.25 | 0–0.8 | strip spacing |
| overlap_forward | fraction | 0.35 | 0–0.9 | trigger distance (display; companion computes its own) |
| sweep_angle_deg | deg / null | null (auto long edge) | 0–180 | lawnmower angle |
| delivery_speed_mps | m/s | 5.0 | 1–12 | delivery WP speed, DO_CHANGE_SPEED |
| climb_rate_mps | m/s | 2.0 | 0.5–5 | estimates only |
| drop_mode | enum | "hover" | hover, descend | delivery SM |
| drop_alt_m | m | 5.0 | 2–30 | descend-mode release height |
| drop_offset_m | m | 3.0 | 0–10 | drop point offset from survivor (toward pad) |
| drop_dwell_s | s | 1.0 | 0.2–5 | servo held at release PWM |
| max_drop_clamp_m | m | 10.0 | 0–30 | beyond this the survivor is UNREACHABLE |
| arrive_radius_m | m | 1.5 | 0.5–5 | waypoint/target acceptance |
| confirm_timeout_s | s | 5.0 | 0–30 | visual-confirm hook timeout |
| drop_overhead_s | s | 15.0 | 0–120 | estimate: settle+confirm+drop |
| max_delivery_attempts | int | 2 | 1–5 | then FAILED |
| ceiling_m | m | 40.0 | 10–120 | FENCE_ALT_MAX |
| ceiling_margin_m | m | 5.0 | 2–20 | R2 |
| fence_margin_m | m | 2.0 | 0–20 | boundary→fence inset |
| path_margin_m | m | 10.0 | 1–40 | boundary→safe-area inset |
| min_layer_gap_m | m | 5.0 | 3–30 | R1, R5 |
| sep_horizontal_m | m | 8.0 | 3–50 | watchdog |
| sep_vertical_m | m | 4.0 | 2–20 | watchdog, vertical permission band |
| descent_clearance_m | m | 15.0 | 5–100 | vertical-move permission |
| sep_lookahead_s | s | 2.0 | 0–10 | predicted conflicts |
| hold_release_s | s | 2.0 | 0.5–10 | hold hysteresis |
| pad_radius_m | m | 4.0 | 2–20 | pad zone |
| pad_clear_alt_m | m | 8.0 | 3–30 | pad zone ceiling |
| batt_min_start_pct | % | 70 | 20–100 | preflight |
| batt_return_pct | % | 35 | 10–80 | GCS-initiated return |
| batt_reserve_pct | % | 20 | 5–60 | assignment reserve |
| delivery_batt_pct_per_min | %/min | 3.0 | 0.5–15 | assignment energy model |
| batt_low_cell_v | V/cell | 3.5 | 3.2–3.9 | BATT_LOW_VOLT = cells × v |
| batt_crit_cell_v | V/cell | 3.3 | 3.0–3.7 | BATT_CRT_VOLT |
| time_limit_s | s | 1800 | 300–3600 | global limit |
| recall_reserve_s | s | 180 | 30–900 | timer recall at limit − reserve |
| start_countdown_s | s | 5 | 3–15 | countdown |
| fs_gcs_action | enum | "RTL" | RTL(1), LAND(5) | FS_GCS_ENABLE |
| fs_gcs_timeout_s | s | 5.0 | 2–30 | FS_GCS_TIMEOUT |
| link_lost_s | s | 10.0 | 3–60 | GCS dropout threshold |
| rtl_auto_land | bool | false | — | RTL_ALT_FINAL = 0 if true, else = rtl_alt (hover over pad, GCS lands sequentially) |
| min_gps_sats | int | 10 | 4–30 | preflight |
| max_hdop | float | 1.5 | 0.5–5 | preflight |
| require_companion | bool | true | — | scout checklist: companion heartbeat forwarded and reporting fresh FC data |
| survivor_merge_radius_m | m | 3.0 | 1–15 | board spatial merge |
| drone.scout.cruise_alt_m | m | 18.0 | 8–100 | survey altitude |
| drone.<delivery i>.cruise_alt_m | m | 25 + 5·i | 8–100 | travel layer |
| drone.scout.rtl_alt_m | m | 20.0 | 8–100 | RTL_ALT(_M) |
| drone.<delivery i>.rtl_alt_m | m | 25 + 5·i | 8–100 | RTL_ALT(_M) |
| drone.<delivery>.kits | int | kit_capacity | 0–kit_capacity | kits loaded |

Cross-check rules (ids used in tests and docs; all errors unless noted):
- R1 `layer_gap`: sorted cruise altitudes of all drones, adjacent difference ≥ min_layer_gap_m.
- R2 `ceiling`: max(all cruise_alt, all rtl_alt) + ceiling_margin_m < ceiling_m.
- R3 `drop_below_layers`: drop_alt_m < min(delivery cruise_alt); warning if drop_mode = hover ("release from travel layer, accuracy reduced").
- R4 `stopping_margin`: path_margin_m − fence_margin_m ≥ v²/(2·2.5) + 2.0, v = max(scout_speed, delivery_speed) (2.5 m/s² ≈ ArduCopter default WP accel, 2 m GPS error). Defaults: 10 − 2 = 8 ≥ 7.
- R5 `rtl_staggered`: each drone rtl_alt ≥ its cruise_alt; rtl_alt pairwise gap ≥ min_layer_gap_m.
- R6 `pad_below_layers`: pad_clear_alt_m < min(all cruise_alt) − sep_vertical_m.
- R7 `link_vs_fs`: link_lost_s ≥ fs_gcs_timeout_s (GCS reassigns only after the FC has failsafed).
- R8 `battery_order`: batt_reserve_pct < batt_return_pct < batt_min_start_pct; batt_crit_cell_v < batt_low_cell_v.
- R9 `time_budget`: recall_reserve_s < time_limit_s.
- R10 `clearance_vs_sep`: descent_clearance_m ≥ sep_horizontal_m.
- R11 `kits`: kits ≤ kit_capacity (also a field range).
- R12 `margins`: path_margin_m > fence_margin_m.
Built-in presets (`gcs/presets/*.json`, `{name, description, values}`): `default` (table), `low_ceiling` (ceiling 30, scout 12/rtl 13, A 18/18, B 23/23, pad_clear 6), `high_ceiling` (ceiling 60, scout 25/28, A 35/35, B 40/40). Each must pass cross_check (test).

Lock at Start: `Orchestrator` calls `store.lock()` on READY→COUNTDOWN, `unlock()` only on COUNTDOWN cancel or when a new mission is loaded in COMPLETE. While locked `update/load_preset` raise `SettingsLocked` → HTTP 409. `update_settings`, `load_preset` and `save_preset` are all the operator command "settings" (section 13) and are gated by `ALLOWED_ACTIONS` before the store is touched: preset save is therefore rejected with 409 from COUNTDOWN through COMPLETE (it is not one of the four in-mission operator inputs), and allowed in IDLE/LOADED/READY. The store's own lock is the second layer. The locked values are written to the session as `settings_locked.json`.

## 11. gcs/planner.py

```python
@dataclass(frozen=True) class CameraSpec: hfov_deg: float; width: int; height: int
@dataclass(frozen=True)
class Areas: frame: LocalFrame; boundary: Polygon; fence: Polygon; safe: Polygon      # local metres
             boundary_ll: tuple; fence_ll: tuple; safe_ll: tuple; area_m2: float
@dataclass(frozen=True)
class ScoutPlan: path_xy: tuple; path_ll: tuple; alt_m: float; speed_mps: float; swath_m: float; spacing_m: float
                 trigger_m: float; angle_deg: float; length_m: float; est_time_s: float; est_photos: int
@dataclass(frozen=True) class Route: points_xy: tuple[tuple[float, float], ...]; length_m: float; adjusted_ends: bool
@dataclass(frozen=True) class DropPoint: xy: tuple[float, float]; ll: tuple[float, float]; clamped: bool; clamp_dist_m: float; reachable: bool; reason: str | None
@dataclass(frozen=True) class MissionPlan: areas: Areas; scout: ScoutPlan; pad_ll: tuple | None; pad_xy: tuple | None
                 homes_ll: dict[str, tuple]; router: "Router"; validation: ValidationReport; settings_hash: str
class PlanError(ValueError): code: str
# moved verbatim from make_mission.py:
def rot_pt(p, ang_deg, origin); def long_edge_angle(poly); def lawnmower(poly, spacing, angle_deg, reverse=False, flip0=False)
def path_length(pts); def write_waypoints(path, home, wps, alt, speed)
# new:
def build_areas(boundary_ll, fence_margin_m, path_margin_m) -> Areas
def camera_footprint(alt_m, cam: CameraSpec) -> tuple[float, float]           # (swath, along) as make_mission
def plan_scout(areas, alt_m, speed_mps, cam, overlap_side, overlap_fwd, sweep_angle_deg, home_ll) -> ScoutPlan
class Router:
    def __init__(self, safe: Polygon, frame: LocalFrame, fence: Polygon, clearance_m=0.5)
    def route(self, a_xy, b_xy) -> Route | None
    def route_length(self, a_xy, b_xy) -> float | None
def route_inside(a_xy, b_xy, safe: Polygon) -> Route | None                  # convenience; builds/caches a Router
def clamp_drop_point(survivor_xy, offset_m, toward_xy, safe, frame, max_clamp_m, inner_clearance_m=0.5) -> DropPoint
def validate_plan(areas, scout: ScoutPlan, homes_ll: dict, pad_ll, settings) -> ValidationReport
def build_plan(mission: MissionFile, settings: dict, cam: CameraSpec, homes_ll: dict[str, tuple] | None) -> MissionPlan
def scout_mission_items(plan) -> list[dict]       # imports mission_io inside the function; mission_io.mission_items(home_of_scout, path_ll, alt, speed)
```
- `build_areas`: frame origin = mean of boundary vertices (`LocalFrame(mean_lat, mean_lon)`); `fence = boundary.buffer(-fence_margin, join_style=2)`, `safe = boundary.buffer(-path_margin, join_style=2)` (same calls as make_mission). `fence_ll` = `fence.simplify(0.05)` exterior; if > 60 vertices, simplify with tolerance 0.25, 0.5, 1.0 m until ≤ 60, accepting a tolerance only if `boundary.contains(simplified)`; otherwise error `FENCE_TOO_COMPLEX`. Errors: `FENCE_EMPTY`, `SAFE_EMPTY`, `SAFE_SPLIT` (safe area is a MultiPolygon: "reduce path margin").
- `plan_scout` reproduces make_mission maths exactly: swath = 2h·tan(hfov/2), along = swath·H/W, spacing = swath(1−side), trigger = along(1−fwd), angle = sweep or `long_edge_angle(safe)`, best of the four (reverse, flip0) variants by distance from home to first point, `est_time = 15 + L/v + 3·turns + 25`, photos = int(L/trigger)+1. Called again whenever scout alt/speed/overlap changes (recompute on height change).
- `Router`: nodes = exterior vertices of `safe.buffer(-clearance)` (+ hole vertices if any); edges where `safe.covers(LineString)`; visibility precomputed at construction (O(n²), n ≤ ~100). `route(a,b)`: if direct segment covered → 2-point route; else Dijkstra (heapq) over nodes + a + b. If a or b lies outside `safe` but inside `fence` (pad near the edge), connect it to `nearest_points(safe_inner, p)` and set `adjusted_ends=True`; outside fence → None. Returns None if no path.
- `clamp_drop_point`: candidate = survivor + offset_m along the unit vector survivor→toward_xy (toward the pad; if offset 0 or toward == survivor use survivor). If candidate is inside `safe.buffer(-inner_clearance)` → unclamped. Else project to nearest point on `safe.buffer(-inner_clearance)`, `clamped=True`, `clamp_dist_m` = distance candidate→projection. If distance survivor→drop point > max_clamp_m + offset_m → `reachable=False`, reason `"survivor {d:.0f} m outside safe area"`.
- `validate_plan` codes: errors `SEGMENT_OUTSIDE` (any scout segment not covered by `safe.buffer(0.01)`), `HOME_OUTSIDE_FENCE` (any drone home/position), `ESTIMATE_OVER_LIMIT` (scout est_time > time_limit − recall_reserve), plus area errors; warnings `HOME_OUTSIDE_SAFE`, `DRONE_FAR_FROM_PAD` (> pad_radius from pad centre), `NON_CONVEX`.
- Pad: `pad_ll` = mean of all drones' homes (HOME_POSITION, else current position) at Prepare. Before Prepare `homes_ll=None`, plan is drawn without pad/home checks.

## 12. gcs/preflight.py and firmware params

```python
@dataclass(frozen=True) class CheckItem: id: str; label: str; status: str; detail: str   # status: pass|fail|warn|pending|skip
@dataclass(frozen=True) class DroneChecklist: drone_id: str; items: tuple[CheckItem, ...]; passed: bool
PARAM_ALIASES: dict[str, list[tuple[str, float]]] = {      # logical name -> [(param name template, scale from metres/m·s⁻¹)]
  "rtl_alt":         [("RTL_ALT_M", 1.0), ("RTL_ALT", 100.0)],
  "rtl_alt_final":   [("RTL_ALT_FINAL_M", 1.0), ("RTL_ALT_FINAL", 100.0)],
  "rtl_climb_min":   [("RTL_CLIMB_MIN_M", 1.0), ("RTL_CLIMB_MIN", 100.0)],
  "wp_speed":        [("WP_SPD", 1.0), ("WPNAV_SPEED", 100.0)],
  "gcs_sysid":       [("MAV_GCS_SYSID", 1.0), ("SYSID_MYGCS", 1.0)],
  "this_sysid":      [("MAV_SYSID", 1.0), ("SYSID_THISMAV", 1.0)],                 # read-only check
  # companion stream rates (scout only). {c} = MAVLink channel of SERIAL2 (≤4.6 SRn_ naming), {c1} = c + 1 (4.7 MAVn_ naming)
  "stream_position": [("MAV{c1}_POSITION", 1.0), ("SR{c}_POSITION", 1.0)],
  "stream_extra1":   [("MAV{c1}_EXTRA1", 1.0),   ("SR{c}_EXTRA1", 1.0)],
  "stream_ext_stat": [("MAV{c1}_EXT_STAT", 1.0), ("SR{c}_EXT_STAT", 1.0)],
  "stream_extra3":   [("MAV{c1}_EXTRA3", 1.0),   ("SR{c}_EXTRA3", 1.0)],
  # forwarding options (scout only, read-only). {k} = serial port number, {ch1} = that port's channel + 1
  "fwd_options":     [("MAV{ch1}_OPTIONS", 1.0), ("SERIAL{k}_OPTIONS", 1.0)],
}
@dataclass(frozen=True) class Resolved: logical: str; name: str | None; scale: float; status: str; value: float | None   # status ok|absent|timeout
def mavlink_channel_of(serial_protocols: dict[int, float], port: int) -> int | None   # pure: count of SERIALk (k < port) with PROTOCOL in {1, 2}; None if port itself is not MAVLink
def resolve_param_names(link, logical: Iterable[str], subst: dict[str, int]) -> dict[str, Resolved]
def compute_params(drone: DroneConfig, settings: dict, resolved: dict) -> tuple[dict[str, float], list[CheckItem]]   # pure
def check_state(snap: VehicleState, drone, settings, plan) -> list[CheckItem]                                    # pure
def prepare_drone(link, drone, settings, plan) -> DroneChecklist     # runs on a prepare thread
def prepare_fleet(fleet, cfg, settings, plan, on_progress) -> dict[str, DroneChecklist]   # parallel, joins all
```
Param-name selection is by presence on the connected FC (authoritative), not by version string; AUTOPILOT_VERSION is only displayed/logged.

Resolution algorithm (`resolve_param_names`, runs on the prepare thread):
1. `link.probe_param_errors()` once per Prepare. None (link down) → the whole step fails "link down".
2. Channel substitution (scout): read `SERIAL0_PROTOCOL`, `SERIAL1_PROTOCOL`, `SERIAL2_PROTOCOL` (plain names, present on all supported firmware). `c = mavlink_channel_of(protocols, 2)`; with the default USB (SERIAL0) + radio (SERIAL1) + companion (SERIAL2), c = 2, so 4.7 names are `MAV3_*` and ≤4.6 names are `SR2_*`. `ch1` for the radio port = `mavlink_channel_of(protocols, 1) + 1`. If SERIAL2 is not MAVLink, the `forwarding` item fails (see below) and the stream params are skipped.
3. For each logical name, try the candidates in order: `ok` → resolved. `absent` → next candidate. `timeout`: if `param_error_capable` is True, a timeout is a lost reply, never absence: retry that candidate once more, then the logical name resolves to status `timeout` and its checklist item fails "param read timed out: <name>" (operator re-runs Prepare). If `param_error_capable` is False (≤4.6, silent for unknown names), a timeout is treated as absent and resolution moves on; a candidate that really exists but lost three replies then makes the logical name end up `absent`, which fails safe ("not found"), because `compute_params` never writes a value whose name is not resolved `ok`.
4. If every candidate is `absent` → `absent`. For a required logical name (rtl_alt, rtl_alt_final, wp_speed, gcs_sysid; the four stream params and fwd_options on the scout) → checklist `fail` "param RTL_ALT_M/RTL_ALT not found". rtl_climb_min absent → `warn`. Values sent are `metres × scale` (RTL_ALT 25 m → 2500 cm on ≤4.6). Names in the table beyond those already used by `main_demo.py` (RTL_ALT_M, RTL_ALT_FINAL_M, WP_SPD) must be checked against the target firmware's parameter list during HARDWARE_SETUP (docs say so); presence detection keeps a wrong guess from writing a bad param.

`compute_params` (all drones):
- FENCE_ENABLE=1, FENCE_TYPE=5 (alt max + polygon), FENCE_ACTION=1 (RTL or land), FENCE_ALT_MAX=ceiling_m, FENCE_MARGIN=2.0.
- wp_speed = scout_speed_mps or delivery_speed_mps by role.
- rtl_alt = `drone.<id>.rtl_alt_m`; rtl_alt_final = 0 if rtl_auto_land else the same rtl_alt (drone hovers above its own home at its own staggered return layer; GCS lands drones one at a time, lowest first, see 15). ArduCopter does not clamp RTL_ALT_FINAL above its documented 0–10 m range (`mode_rtl.cpp` uses `alt_final_m` directly), so hovering at e.g. 25 m is valid.
- `RTL_CONE_SLOPE = 0` (same name on ≤4.6 and 4.7): with the default 3, ArduCopter lowers the return altitude near home to `max(dist·3, current alt)`, so a drone recalled from a low descend-mode drop close to the pad would return below its staggered layer. rtl_climb_min = 0.
- Radio failsafe interaction: ArduCopter RTL goes to LAND instead of FINAL_DESCENT when RC radio failsafe is active (`mode_rtl.cpp`: `rtl_path.land || copter.failsafe.radio`), which would land all drones at once outside the GCS's sequenced landing. The GCS does not change RC failsafe params; it detects the condition (`rc_failsafe` check below) and docs require each drone's RC transmitter to be on and bound (or radio failsafe configured so it is not active on the ground).
- FS_GCS_ENABLE = 1 (RTL) or 5 (LAND) from fs_gcs_action; FS_GCS_TIMEOUT = fs_gcs_timeout_s (if absent: `warn` "firmware uses fixed GCS timeout"); gcs_sysid = 255 (so FS_GCS tracks our heartbeat, not the companion's).
- BATT_FS_LOW_ACT=2 (RTL), BATT_FS_CRT_ACT=1 (LAND); if battery_cells > 0: BATT_LOW_VOLT = cells × batt_low_cell_v, BATT_CRT_VOLT = cells × batt_crit_cell_v; if 0: `warn` "voltage thresholds left unchanged".
- Delivery servo defaults for each used channel n: SERVOn_FUNCTION=0, SERVOn_MIN=min(hold,release)−50 clamped ≥ 800, SERVOn_MAX=max(...)+50 clamped ≤ 2200, SERVOn_TRIM=hold_pwm. Then `set_servo(n, hold_pwm)` and verify SERVO_OUTPUT_RAW reads hold ±10 within 3 s.
- Scout only (companion streams on SERIAL2, resolved per step 2 above): stream_position = 10, stream_extra1 = 10, stream_ext_stat = 2, stream_extra3 = 2 (Hz; written to `MAV3_*` on 4.7 or `SR2_*` on ≤4.6 with the default port layout). These take effect without reboot. If none of a stream param's candidates resolves → `fail` (not warn): without them the companion receives no GLOBAL_POSITION_INT/ATTITUDE, cannot geotag and reports no survivors. The companion never requests streams itself (it is read-only).
Before writing, original values are read and saved in the session as `params_before.json`.

`check_state` items: `link` (OK and sysid matches), `gps` (fix ≥ 3, sats ≥ min_gps_sats, hdop ≤ max_hdop), `battery` (pct ≥ batt_min_start_pct; −1 → fail "battery monitor not configured"), `disarmed`, `home` (HOME_POSITION known), `in_fence` (position inside fence polygon), `near_pad` (warn), `rc_failsafe` (if `rc_present` and not `rc_healthy`: `fail` when rtl_auto_land is false, else `warn`, detail "RC failsafe active: RTL will land instead of hovering; landing will not be sequenced"; `rc_present` False/None → `pass` with detail "no RC receiver reported"), `companion` (scout only: pass iff `companion_age_s ≤ 3` and `companion_status == MAV_STATE_ACTIVE`; detail distinguishes "no companion heartbeat forwarded" from "companion has no FC data (stream rates?)"; fail if require_companion else warn). Because stream params are written during Prepare, the `companion` item is evaluated last, after params are applied, waiting up to 5 s for the companion status to become ACTIVE.

`forwarding` (scout only, read-only; the GCS never writes these because they need a reboot): reads, via `resolve_param_names`, `SERIAL1_PROTOCOL` ∈ {1, 2} and `SERIAL2_PROTOCOL` ∈ {1, 2}, then the forwarding options for the radio port (1) and companion port (2): on 4.7 `MAV{ch1}_OPTIONS & (2 | 16) == 0` (bit 1 NO_FORWARD, bit 4 UNICAST: ArduPilot drops broadcasts to/from a UNICAST link, which would silently block RSURV), on ≤4.6 `SERIAL{k}_OPTIONS & 1024 == 0` (bit 10 "don't forward MAVLink to/from"). Fails with the offending param name and value; docs give the fix. `this_sysid` (MAV_SYSID/SYSID_THISMAV) is read on every drone and must equal the configured sysid (cross-check of the heartbeat sysid).

`prepare_drone` order: check_state (all but companion) → probe + resolve names → forwarding (scout) → apply params (each read back) → upload fence (`mission_io.fence_items`, type 1, count verified) → scout: upload survey mission (type 0, count verified) → delivery: servo hold verify (`set_servo(hold)`, SERVO_OUTPUT_RAW reads hold ±10 within 3 s; the fake supports this from G3) → scout: companion. Each step is a CheckItem; first `fail` in params/upload stops that drone's remaining steps (`skip`). Any exception → `fail` with exception text, ERROR log. Fleet passes only when every item on every drone is pass/warn/skip-not-caused-by-fail.

## 13. gcs/orchestrator.py

```python
class MissionState(str, Enum): IDLE; LOADED; PREPARING; READY; COUNTDOWN; RUNNING; RECALLING; EMERGENCY; COMPLETE
@dataclass(frozen=True) class MissionCtx: state; since: float; reason: str | None; start_t: float | None
                        countdown_end: float | None; settings_hash: str | None; recall_sent: frozenset; land_sent: frozenset
@dataclass(frozen=True) class Event: level: str; source: str; message: str; data: dict     # level: "INFO"|"WARNING"|"ERROR"|"CRITICAL"; defined in gcs/events.py (G3), used by every pure step
@dataclass(frozen=True) class MissionInputs: now; command: str | None   # "load"|"settings"|"prepare"|"start"|"abort"|"recall"|None
                        # update_settings, load_preset and save_preset all arrive as command "settings"
                        load_ok: bool; prepare_done: bool | None; prepare_ok: bool; settings_ok: bool; plan_ok: bool
                        start_precheck_ok: bool; all_down: bool; scout_finished: bool; work_remaining: bool
                        internal_error: bool; time_limit_s: float; recall_reserve_s: float
def mission_step(ctx: MissionCtx, inp: MissionInputs) -> tuple[MissionCtx, list[str], list[Event]]   # pure; list[str] = fleet-wide intents: "RTL_ALL"|"LAND_ALL"|"LAUNCH_SCOUT"|"LOCK"|"UNLOCK"
ALLOWED_ACTIONS = {IDLE: {"load","settings"}, LOADED: {"load","settings","prepare"}, PREPARING: set(),
                   READY: {"load","settings","prepare","start"}, COUNTDOWN: {"abort","recall"}, RUNNING: {"abort","recall"},
                   RECALLING: {"abort"}, EMERGENCY: set(), COMPLETE: {"load"}}
```
Transitions:
| from | trigger | to | side effects |
|---|---|---|---|
| IDLE/LOADED/READY/COMPLETE | load ok | LOADED | build plan (no homes), new session folder if from COMPLETE/IDLE, UNLOCK if from COMPLETE |
| IDLE | settings (update/preset load/preset save) | IDLE | – (no mission to re-plan) |
| LOADED/READY | settings change (update or preset load) | LOADED (READY invalidated) | re-plan |
| LOADED/READY | preset save | unchanged | – (active settings unchanged) |
| LOADED/READY | prepare (settings_ok and plan_ok) | PREPARING | start prepare threads with plan built from current homes |
| PREPARING | all checklists passed | READY | record settings_hash |
| PREPARING | any failed | LOADED | checklist kept for display |
| READY | start and precheck ok (links OK, all disarmed, in fence, settings_hash unchanged) | COUNTDOWN | LOCK, write settings_locked.json |
| COUNTDOWN | abort or recall | READY | UNLOCK; nothing was armed |
| COUNTDOWN | countdown_end reached | RUNNING | start_t = now; LAUNCH_SCOUT |
| RUNNING | recall | RECALLING | RTL_ALL |
| RUNNING | now − start_t ≥ time_limit − recall_reserve | RECALLING (reason "time") | RTL_ALL |
| RUNNING | internal_error (3 consecutive tick exceptions) | RECALLING (reason "gcs_internal_error", CRITICAL) | RTL_ALL |
| RUNNING/RECALLING | abort | EMERGENCY | LAND_ALL |
| RUNNING | all_down and scout_finished and not work_remaining | COMPLETE | `board.finalize("mission ended")`, write summary |
| RECALLING/EMERGENCY | all_down | COMPLETE | `board.finalize("mission ended")`, write summary |
Any other command → rejected (`OpResult(ok=False, code=409)`), operator-logged. Test: in RUNNING, every POST route except abort/recall returns 409 and appears in the operator log. `all_down` = every drone disarmed, or link LOST ≥ 120 s (listed as "unaccounted" in progress/summary). `scout_finished` = scout phase ∈ {LANDED, OUT}. `work_remaining` = `board.work_remaining(capable_ids)`: survivors in ASSIGNED/EN_ROUTE/HOLDING/DROPPING, or CONFIRMED survivors and at least one capable delivery drone (capable ids come from the previous tick's DeliveryManager; empty with NullDeliveryManager).

RTL_ALL / LAND_ALL: priority-0 actions to every drone that is armed and commandable (overridden drones are skipped and logged "pilot has control"); executor retries 5 × 2 s; failures ERROR. In RECALLING the delivery and scout state machines are frozen (phase RECALLED) except the landing manager; in EMERGENCY everything except LAND retries is frozen.

```python
class Orchestrator:
    def __init__(self, cfg, fleet, store: SettingsStore, board: BoardView, session: SessionLog, *,
                 executor: ActionExecutor | None = None, confirm_hook: VisualConfirm = PassThroughConfirm(),
                 clock=time.monotonic, tick_hz=5.0)
    def start(self) -> None; def stop(self) -> None          # control thread
    def tick(self, now: float | None = None) -> None         # one iteration (tests call directly, no thread)
    # operator API, any thread; enqueued to the control inbox, result awaited ≤ 3 s:
    def load_mission(self, filename: str, data: bytes) -> OpResult
    def update_settings(self, changes: dict) -> OpResult; def load_preset(self, name) -> OpResult; def save_preset(self, name) -> OpResult
    def prepare(self) -> OpResult; def start_mission(self) -> OpResult; def abort(self) -> OpResult; def recall(self) -> OpResult
    def published(self) -> PublishedState                   # immutable, swapped each tick
@dataclass(frozen=True) class OpResult: ok: bool; code: int; message: str; data: dict

# gcs/board_view.py (G3). MissionBoard (G4) implements it; G3 ships EmptyBoard so the orchestrator is complete and testable before G4.
class BoardView(Protocol):
    def work_remaining(self, capable: set[str]) -> bool      # survivors ASSIGNED/EN_ROUTE/HOLDING/DROPPING, or CONFIRMED and capable non-empty
    def release(self, drone_id: str, reason: str, now: float) -> list[str]
    def finalize(self, reason: str, now: float) -> None      # COMPLETE rule of section 17
    def stats(self) -> dict                                  # {"found", "confirmed", "delivered", "by_status": {...}, "reports": {...}}
class EmptyBoard:  work_remaining -> False; release -> []; finalize -> None; stats -> zeros

# gcs/api_state.py builds /api/state only from this (Flask threads never touch live objects)
@dataclass(frozen=True)
class PublishedState: t: float; wall: str; mission: MissionCtx; mission_file: MissionFile | None; snaps: dict[str, VehicleState]
                      scout: ScoutState; delivery: dict[str, DeliveryState]; deconf: DeconflictionResult | None
                      plan: MissionPlan | None; progress: dict; checklists: dict[str, DroneChecklist]
                      health: dict[str, str]            # drone -> "ok"|"stale"|"lost"|"override"|"failsafe"|"out"
                      commandable: dict[str, bool]; trails: dict[str, tuple]; survivors: tuple[Survivor, ...]
                      board_drones: dict[str, DroneCapability]; board_stats: dict; deliveries: tuple[dict, ...]
                      operator_log: tuple[dict, ...]; events: tuple[dict, ...]; settings_locked: bool; allowed_actions: tuple[str, ...]
```
Before G5, `delivery` is `{}` and `deliveries` is `()`; before G4, `survivors` is `()` (EmptyBoard). `api_state.build(pub, cfg, videos) -> dict` is a pure function and is unit-tested on hand-built PublishedState values.

Tick pipeline (fixed order): drain executor results (routed by drone id) → snapshots + tracks → override/health classification → `mission_step` → fleet intents (RTL_ALL/LAND_ALL submitted; LAUNCH_SCOUT sets `launch_requested=True` for this tick's `scout_step`) → deconfliction `evaluate` (uses previous tick's intents) → `scout_step` → `DeliveryManager.step` (G5; no-op stub `NullDeliveryManager` in G3) → `landing_step` → submit actions → progress → publish → session tracks (2 Hz).

LAUNCH_SCOUT handoff: the orchestrator does not launch the scout directly. `scout_step` receives `launch_requested=True` in the RUNNING-entry tick and moves ON_PAD → WAIT_TAKEOFF, returning `Intent(target_alt=scout cruise, pad_request="takeoff")`; it emits LAUNCH only once deconfliction grants the pad (normally the next tick, since delivery drones are on the ground). The orchestrator keeps `launch_requested` latched until the scout leaves ON_PAD. Exceptions inside tick: caught, logged ERROR with traceback, counted; 3 consecutive → `internal_error`.

Override detector (pure, `classify_mode_change(prev, new, expected, expected_t, now, role, mission_done) -> "expected"|"failsafe"|"mission_end"|"override"`): expected if `new == expected` and commanded within 5 s; RTL/LAND/SMART_RTL/BRAKE not commanded → "failsafe" (scout AUTO→RTL with mission_seq at the last item → "mission_end"); anything else (manual modes, uncommanded GUIDED/AUTO, uncommanded disarm in air) → "override". On override: `executor.set_commandable(id, False)` for the rest of the run, health "override", jobs released, WARNING, operator-visible. On failsafe: health "failsafe", jobs released, no further GUIDED commands; landing manager may still land it from RTL hover; LAND on Abort is still sent. A drone that went OUT never rejoins the job pool in the same run.

Operator log: every operator API call → `session.operator(action, ok, code, message, args_summary)` and the last 50 in `/api/state.operator_log`.

## 14. gcs/scout.py

```python
class ScoutPhase(str, Enum): ON_PAD; WAIT_TAKEOFF; TAKING_OFF; SURVEY; RETURNING; WAIT_LAND; LANDING; LANDED; RECALLED; OUT
@dataclass(frozen=True)
class ScoutState: phase: ScoutPhase; since: float; launch_attempts: int; out_reason: str | None; return_reason: str | None
@dataclass(frozen=True)
class Permissions: pad_granted: bool; vertical_ok: bool; vertical_blocker: str | None    # this drone's slice of DeconflictionResult
def permissions_for(deconf: DeconflictionResult | None, drone_id: str) -> Permissions     # None (first tick) -> all False
def scout_step(s: ScoutState, snap: VehicleState, perm: Permissions, mission_state: str, launch_requested: bool,
               results: tuple[ActionResult, ...], settings: dict, now: float) -> tuple[ScoutState, list[Action], Intent, list[Event]]
@dataclass(frozen=True) class LandingState: hover_since: dict[str, float]; landing: frozenset[str]
def landing_step(ls: LandingState, snaps: dict[str, VehicleState], homes_xy: dict[str, tuple], frame: LocalFrame,
                 deconf: DeconflictionResult | None, eligible: set[str], settings: dict, now: float
                 ) -> tuple[LandingState, list[Action], dict[str, Intent]]
```
Phases: ON_PAD → WAIT_TAKEOFF (on `launch_requested`; Intent pad "takeoff", target scout cruise alt) → TAKING_OFF (on `pad_granted and vertical_ok`: LAUNCH alt=scout cruise) → SURVEY (at ≥ 0.9·alt: MISSION_START) → RETURNING (mode RTL: mission end, battery < batt_return_pct → GCS sends RTL, or failsafe) → WAIT_LAND (hovering over home, see landing manager) → LANDING → LANDED; OUT(reason) on override/lost/launch failure (LAUNCH result ok=False → retried once after 5 s, `launch_attempts` ≤ 2; a "preempted" result is not counted). In RECALLING the phase becomes RECALLED (no scout actions; landing manager lands it). `scout_step` results are the ActionResults for the scout's own actions. Scout is never held by deconfliction (right of way). The scout's Intent goes into the next tick's `evaluate` like every other drone's.

Landing manager (`landing_step`, pure, in scout.py): `eligible` = drones whose mode is RTL and that are commandable (not overridden, link not LOST), plus the scout in RETURNING/RECALLED and delivery drones in RECALLED. A drone is "RTL-hovering" when mode RTL, horizontal distance to its home ≤ pad_radius_m, |alt − rtl_alt| ≤ 2 m and groundspeed < 0.7 m/s continuously for 2 s (`hover_since`). It then gets `Intent(target_alt=0, pad_request="land")`; on `pad_granted` and `vertical_ok` → LAND action, drone added to `landing` (no further intents for it once disarmed). Delivery drones in normal returns use the same pad queue from their own WAIT_LAND phase (delivery.py emits that intent; the landing manager ignores drones not in `eligible`). Intents from `landing_step` override the scout/delivery intent for the same drone. With rtl_auto_land=true the manager does nothing (FC lands itself).

## 15. gcs/deconfliction.py

```python
@dataclass(frozen=True) class Intent: target_alt: float | None; pad_request: str | None   # "takeoff"|"land"|None
@dataclass(frozen=True) class PadState: holder: str | None; holder_kind: str | None; queue: tuple[tuple[str, str, float], ...]  # (drone, kind, t_requested)
@dataclass(frozen=True) class Conflict: a: str; b: str; horiz_m: float; vert_m: float; predicted: bool; yielder: str | None
@dataclass(frozen=True) class DeconflictionResult: pad: PadState; pad_grants: frozenset[str]; vertical_ok: dict[str, bool]
                        vertical_blocker: dict[str, str]; holds: dict[str, str]; conflicts: tuple[Conflict, ...]; warnings: tuple[str, ...]
def in_pad_zone(t: Track, pad_xy, s) -> bool              # airborne, horiz ≤ pad_radius_m, alt < pad_clear_alt_m
def pad_step(pad: PadState, requests: dict[str, str], tracks: dict[str, Track], landed: set[str], now, s) -> PadState
def vertical_move_permitted(mover: Track, target_alt: float, others: Iterable[Track], s) -> tuple[bool, str | None]
def find_conflicts(tracks: dict[str, Track], s, now) -> list[Conflict]
def choose_yielder(a: Track, b: Track, pad_holder: str | None) -> str | None
class DeconflictionMonitor:
    def __init__(self, pad_xy, settings, clock)
    def evaluate(self, tracks, intents: dict[str, Intent], landed: set[str], now) -> DeconflictionResult   # keeps pad + hold timers
```
- Pad queue: one holder at a time. Grant goes to the head of the queue only when no other airborne drone is in the pad zone and `vertical_move_permitted(requester, target)` holds. Queue order: all "land" requests before "takeoff"; lands sorted by current altitude ascending (lowest hover first, so no lander descends through an occupied layer) then battery ascending; takeoffs FIFO. Holder released when: takeoff → alt ≥ pad_clear_alt_m or outside pad radius; land → disarmed; or holder's request withdrawn / drone OUT / link LOST. EMERGENCY bypasses the pad (LAND in place).
- Vertical-move permission (descend-to-drop, climb after drop, takeoff climb, landing descent): band = [min(alt, target) − sep_vertical_m, max(alt, target) + sep_vertical_m]; denied if any other airborne track with alt in band has horizontal distance < descent_clearance_m (the scout is the usual blocker; applies to other delivery drones too). For stale tracks (pos_age_s > 2) the horizontal distance is reduced by min(pos_age_s × 12 m/s, 50 m) (conservative inflation) and a warning is emitted.
- Separation watchdog (every tick, 5 Hz): pair conflicts when both airborne and horiz < sep_horizontal_m and vert < sep_vertical_m, either now or at the predicted positions after sep_lookahead_s (constant velocity). Yielder: the lower-priority commandable drone where priority is scout > pad holder > delivery in config order (deliveryA > deliveryB); a drone in RTL/LAND/AUTO or not commandable cannot yield. If neither can yield → warning only, logged. Yielder gets `holds[id] = "separation with <other>"` → HOLD action (GUIDED position hold at current position) and its state machine freezes; release when the pair has been clear (horiz ≥ 1.2·sep_h or vert ≥ sep_v + 1) for hold_release_s. During RECALLING, conflicts are logged only (RTL drones cannot be held); staggered RTL layers are the barrier.
- Every new conflict and hold start/end → session `conflicts.jsonl` + WARNING event; active conflicts drawn as red lines on the map. Docs state this is deconfliction (layering + sequencing + hold), not certified collision avoidance.

## 16. Survivor-report MAVLink encoding (survivor_msg.py)

Message: `DEBUG_FLOAT_ARRAY` (id 350, common.xml). Checked in the installed pymavlink 2.4.50: wire order `time_usec uint64, array_id uint16, name char[10], data float[58]` (`<QH10s58f`), `data` is a MAVLink-2 extension field, crc_extra 232, no target_system field. With 15 used floats, MAVLink 2 trailing-zero truncation gives a 92-byte frame (measured). common.xml says "do not use in production code"; it is accepted here because it is the only common message with a float array and no target field, which makes ArduPilot treat it as broadcast and forward it. Fallback if a firmware ever drops it: `TUNNEL` (id 385, payload_type 32768+, target_system 255) carrying the same 15 values packed as little-endian float32; not implemented now, noted in docs.

Header fields:
- `name` = `b"RSURV"` (NUL-padded to 10). `array_id` = survivor id (1..65535). `time_usec` = companion monotonic microseconds since agent start (informational, never used for ordering; the Pi has no RTC offline).
- Source: `srcSystem` = the vehicle's SYSID_THISMAV (1 for the scout), `srcComponent` = 191 (MAV_COMP_ID_ONBOARD_COMPUTER). Never 255.

`data[]` layout (protocol version 1; all integers are exact in float32 because they are < 2²⁴):
| idx | field | type / range | meaning |
|---|---|---|---|
| 0 | version | 1 | reject other values |
| 1 | session | int 1..16777215 | random per companion agent start |
| 2 | survivor_id | int 1..65535 | must equal `array_id` |
| 3 | rev | int 1..16777215 | +1 on every change of this survivor |
| 4 | east_m | float, abs ≤ 5000 | offset from reference point |
| 5 | north_m | float, abs ≤ 5000 | offset from reference point |
| 6 | conf | 0..1 | best detector confidence |
| 7 | hits | int ≥ 1 | merged sightings |
| 8 | confirmed | 0 or 1 | companion Clusters confirmation |
| 9 | ref_lat_hi | int | `ref_lat_e7 >> 16` (arithmetic) |
| 10 | ref_lat_lo | int 0..65535 | `ref_lat_e7 & 0xFFFF` |
| 11 | ref_lon_hi | int | `ref_lon_e7 >> 16` |
| 12 | ref_lon_lo | int 0..65535 | `ref_lon_e7 & 0xFFFF` |
| 13 | ref_source | 0 or 1 | 0 = HOME_POSITION, 1 = position latched at arming |
| 14 | known_count | int ≥ 0 | survivors the companion currently knows (GCS shows "missing reports" if it has fewer) |
| 15..57 | 0 | — | truncated on the wire |

Reference point. The companion uses the FC's HOME_POSITION when it has received one (it does not request it: that would be a command). If none has arrived by the arm transition, it latches the GLOBAL_POSITION_INT at arming (ArduPilot sets home there). The reference used for the first report is kept for the whole session. Because the reference itself travels exactly (int32 split into two exact float halves), the GCS reconstructs `lat, lon = LocalFrame(ref_lat, ref_lon).to_ll(east, north)`, the exact inverse of the companion's `LocalFrame(ref).to_xy(lat, lon)`; float32 only limits east/north resolution (≤ 0.5 mm at 5 km). The GCS compares the reference with the scout's HOME_POSITION and emits a WARNING if they differ by > 5 m (informational; decoding stays exact).

API:
```python
MSG_NAME = b"RSURV"; PROTO_VERSION = 1; COMPANION_COMPID = 191
@dataclass(frozen=True)
class SurvivorReport: session: int; survivor_id: int; rev: int; east_m: float; north_m: float; conf: float; hits: int
                      confirmed: bool; ref_lat_e7: int; ref_lon_e7: int; ref_source: int; known_count: int
class ReportRejected(ValueError): reason: str
def split_e7(v: int) -> tuple[int, int]; def join_e7(hi: int, lo: int) -> int
def make_report(session, sid, rev, lat, lon, conf, hits, confirmed, ref_lat, ref_lon, ref_source, known_count) -> SurvivorReport
def encode(r: SurvivorReport) -> tuple[bytes, int, list[float]]          # (name, array_id, data[58])
def build(mav, r: SurvivorReport, time_usec: int) -> "MAVLink_debug_float_array_message"   # mav.debug_float_array_encode(time_usec, array_id, name, data); no I/O
def send(mav, r: SurvivorReport, time_usec: int) -> None                  # mav.send(build(...)); for tools/inject_survivor.py and check_forwarding.py ONLY
                                                                          # the companion never calls send(); it uses ReadOnlyFCLink.send_survivor (section 24)
def is_survivor_msg(msg) -> bool                                          # type DEBUG_FLOAT_ARRAY and name.rstrip("\0") == "RSURV"
def decode(msg) -> SurvivorReport                                         # raises ReportRejected
def report_latlon(r: SurvivorReport) -> tuple[float, float]
```
`decode` rejects (reason string) when: version ≠ 1; any integer field not finite or |x − round(x)| > 1e-3; survivor_id ≠ array_id or outside 1..65535; session/rev outside range; conf outside [0,1]; hits < 1; |east|,|north| > 5000; reconstructed ref outside lat/lon range; NaN anywhere.

Companion send policy (`companion/reporter.py`, `Reporter`): a survivor is sent immediately when created or its rev changes; every confirmed survivor is resent every 2 s, unconfirmed every 10 s, round-robin; global cap 5 messages/s (~460 B/s, ≈10% of a 57.6 kbit SiK link); rev increments when position moves > 0.5 m, hits change, conf changes > 0.01, or confirmed flips to 1. Resending continues for the agent's lifetime. No acks (the companion has no receive path from the GCS).

GCS decode path: `Orchestrator` registers `scout_link.add_listener("DEBUG_FLOAT_ARRAY", on_report)`. The listener (reader thread) checks `srcSystem == scout sysid`, `srcComponent == companion_compid`, `is_survivor_msg`, then `decode` → `board.ingest(report, src_sysid, now)`. Rejections: WARNING rate-limited to 1 per 10 s per source, counter in `/api/state`. Only the scout link is subscribed.

Idempotency and ordering (enforced in `MissionBoard.ingest`, the owner, because it is the single place every report passes):
- Key = `(src_sysid, session, survivor_id)`. The board keeps `revs: dict[key, int]` with one entry per key, including alias keys, and `key_to_sid: dict[key, str]`. Rev ordering is evaluated per key only, so a restarted companion (new session, rev starting at 1) is never "stale" against the old session's rev 7.
- Unknown key → new survivor (DETECTED, then CONFIRMED in the same call if `confirmed=1`), unless any existing survivor (any status, including DELIVERED, so a delivered person is never served twice) lies within survivor_merge_radius_m: then the key becomes an alias of it (`aliases` += key), outcome "merged". This prevents duplicate deliveries after a companion restart or two report ids for one person.
- Known key: rev > `revs[key]` → outcome "updated": `revs[key] = rev`; position taken from this report (whichever key last produced "updated" sets the position); `hits = max(hits, new)`, `conf = max(conf, new)`, `confirmed |= new` (monotonic; a later 0 is ignored with WARNING). rev == stored → "duplicate", only `last_heard_t` updated. rev < stored → "stale", ignored. Counters `accepted/duplicate/stale/rejected` are kept per key and summed for `/api/state.reports`.
- `ingest` never computes drop points (it runs on the scout link's reader thread and must not touch the Router or settings). When an update moves a survivor > 2 m from the position its current `drop` was computed for, and status ∉ {DROPPING, DELIVERED, FAILED, UNREACHABLE}, it sets `Survivor.drop_stale = True`. `DeliveryManager.step` (control thread) recomputes those with `clamp_drop_point` and calls `board.set_drop(sid, drop)`, which clears the flag. Newly CONFIRMED survivors have `drop=None, drop_stale=True` and get their first drop point the same way before they enter assignment.
- Tests: an alias key at rev 1 after the original key at rev 7 is accepted ("merged", then "updated" at rev 2); duplicate/stale counters are per key; out-of-order revs 3, 2, 4 → updated, stale, updated; a moved survivor sets drop_stale and ingest makes no planner calls.

FC forwarding requirement: ArduPilot forwards MAVLink messages without a target_system to every other MAVLink channel on which it has learned a route (`MAVLink_routing.cpp`); HEARTBEATs propagate to all channels. Forwarding is silently skipped when the out-link lacks TX space, which is why reports are resent periodically. Required FC setup on the scout (operator sets these once, reboot needed; the GCS only checks them, `forwarding` item in section 12):
- SERIAL2_PROTOCOL = 2 (MAVLink2), SERIAL2_BAUD = 921 (companion UART), SERIAL1_PROTOCOL = 2 (radio).
- ArduCopter ≤ 4.6: SERIAL1_OPTIONS and SERIAL2_OPTIONS bit 10 (value 1024, "don't forward MAVLink to/from") cleared.
- ArduCopter 4.7: the old option is migrated to `MAVn_OPTIONS` bit 1 (value 2, NO_FORWARD); bit 4 (value 16, UNICAST) must also be clear on both the radio and companion MAVLink instances, because a UNICAST link drops broadcasts. n = MAVLink channel + 1 (MAV2 = SERIAL1 radio, MAV3 = SERIAL2 companion with the default layout).
- Vehicle sysid param is SYSID_THISMAV (≤4.6) or MAV_SYSID (4.7); companion stream rates are SRn_* (≤4.6) or MAVn_* (4.7); the GCS writes the stream rates itself.
The GCS heartbeat (1 Hz on SERIAL1) gives ArduPilot a route on the radio channel. Verification:
1. Live: scout card shows `companion_age_s` and `companion_status` (companion HEARTBEAT forwarded and reporting fresh FC data) and the checklist items `forwarding` and `companion`.
2. `tools/check_forwarding.py --gcs <conn> --companion <conn> --sysid 1`: opens the GCS-side connection (sysid 255 heartbeats) and a companion-side connection (sysid 1, compid 191), sends a test RSURV with session 1, survivor_id 65535, and passes if it decodes on the GCS side within 5 s. Exit code 0/1.
3. SITL (available in WSL per environment.md): instance I exposes SERIAL1 on tcp 5762+10·I and SERIAL2 on tcp 5763+10·I. SITL's SERIAL0 defaults to `tcp:0:wait`, which blocks the vehicle until something connects to 5760+10·I; `tools/sitl_fleet.sh` therefore passes `-A "--serial0 tcp:0"` (no `:wait`) to each `sim_vehicle.py --no-mavproxy` instance. If that flag is rejected by the installed build, the documented fallback is to connect a throwaway `mavutil` reader to 5760+10·I first. Then run step 2 with `--gcs tcp:127.0.0.1:5762 --companion tcp:127.0.0.1:5763`. G6 attempts this; if it cannot run, the final report says so and docs keep the procedure.
4. The fake autopilot emulates forwarding (`--companion-port`) by writing the raw received bytes (`msg.get_msgbuf()`) to the GCS link, so source ids (1, 191), seq and CRC are preserved; tests cover the GCS path. It does not prove ArduPilot's behaviour.

## 17. gcs/board.py

```python
class SurvivorStatus(str, Enum): DETECTED; CONFIRMED; ASSIGNED; EN_ROUTE; HOLDING; DROPPING; DELIVERED; FAILED; UNREACHABLE
ALLOWED = {DETECTED:  {CONFIRMED, FAILED},
           CONFIRMED: {ASSIGNED, UNREACHABLE, FAILED},
           ASSIGNED:  {EN_ROUTE, CONFIRMED, UNREACHABLE, FAILED},
           EN_ROUTE:  {HOLDING, DROPPING, CONFIRMED, UNREACHABLE, FAILED},
           HOLDING:   {EN_ROUTE, DROPPING, CONFIRMED, UNREACHABLE, FAILED},
           DROPPING:  {DELIVERED, CONFIRMED, FAILED},
           DELIVERED: set(), FAILED: set(), UNREACHABLE: set()}
# Who uses which edge: ingest DETECTED->CONFIRMED; assignment CONFIRMED->ASSIGNED, CONFIRMED->UNREACHABLE; delivery ASSIGNED->EN_ROUTE
# (takeoff or CLIMBING->TRANSIT next job), EN_ROUTE<->HOLDING, EN_ROUTE/HOLDING->DROPPING, DROPPING->DELIVERED, *->CONFIRMED (release/retry),
# EN_ROUTE/HOLDING->UNREACHABLE (route None in TRANSIT), EN_ROUTE/HOLDING->FAILED (confirm rejected/timeout at max attempts),
# DROPPING->FAILED (release not acked at max attempts); finalize: every non-terminal except DETECTED -> FAILED.
@dataclass(frozen=True)
class Survivor: sid: str; key: tuple; aliases: tuple; lat: float; lon: float; conf: float; hits: int; confirmed: bool; rev: int
                status: SurvivorStatus; assigned_drone: str | None; drop: DropPoint | None; drop_stale: bool; drop_src_ll: tuple | None
                attempts: int; reason: str | None                     # drop_src_ll = survivor position the current drop was computed from
                first_seen_t: float; confirmed_t: float | None; last_heard_t: float; delivered_t: float | None
@dataclass(frozen=True)
class DroneCapability: drone_id: str; role: str; kits_total: int; kits_left: int; batt_pct: int; link: str
                       health: str; phase: str; job: str | None; queue: tuple[str, ...]; commandable: bool
@dataclass(frozen=True) class IngestResult: outcome: str; sid: str | None    # "new"|"merged"|"updated"|"duplicate"|"stale"
class BoardError(Exception)
class MissionBoard:
    def __init__(self, merge_radius_m: float, clock=time.monotonic, on_event: Callable[[dict], None] | None = None)
    def ingest(self, r: SurvivorReport, src_sysid: int, now: float) -> IngestResult
    def set_status(self, sid: str, status, *, drone: str | None = None, reason: str | None = None, now: float) -> None   # BoardError on illegal
    def set_drop(self, sid: str, drop: DropPoint, src_ll: tuple) -> None      # clears drop_stale
    def stale_drops(self) -> list[Survivor]                                    # drop_stale and status not DROPPING/terminal
    def work_remaining(self, capable: set[str]) -> bool; def finalize(self, reason: str, now: float) -> None   # BoardView
    def release(self, drone_id: str, reason: str, now) -> list[str]    # all non-terminal jobs of drone -> CONFIRMED, attempts unchanged
    def update_drone(self, cap: DroneCapability) -> None
    def survivors(self) -> list[Survivor]; def get(self, sid) -> Survivor; def pool(self) -> list[Survivor]   # CONFIRMED, oldest confirmed_t first
    def drones(self) -> dict[str, DroneCapability]; def stats(self) -> dict
```
DETECTED→CONFIRMED happens inside `ingest` when a report has confirmed=1 (a new survivor reported confirmed is created DETECTED then immediately CONFIRMED, two history entries). Illegal transitions raise BoardError; the caller logs ERROR and keeps the old status. Every transition is appended to history and passed to `on_event` (session `board_history.jsonl`). `finalize` (called at COMPLETE): every non-terminal survivor except DETECTED (CONFIRMED, ASSIGNED, EN_ROUTE, HOLDING, DROPPING) becomes FAILED with reason "mission ended"; DETECTED survivors stay DETECTED and are reported in the summary as "unconfirmed". Board writes are guarded by `_lock`; readers get copies. Test: `tests/test_board_delivery_edges.py` walks every board transition the delivery table (section 19) and `finalize` perform and asserts each is in `ALLOWED`.

## 18. gcs/assign.py (pure)

```python
@dataclass(frozen=True) class Job: sid: str; drop_xy: tuple[float, float]; confirmed_t: float; attempts: int
@dataclass(frozen=True)
class DroneCap: drone_id: str; xy: tuple; alt: float; home_xy: tuple; on_pad: bool; layer_alt: float; speed: float
                kits_left: int; batt_pct: int; link_ok: bool; out: bool; returning: bool
                queue: tuple[str, ...]; active: str | None          # active = job already started (not re-orderable)
@dataclass(frozen=True)
class AssignParams: now: float; deadline_t: float           # start_t + time_limit_s − recall_reserve_s
                    climb_rate: float; drop_overhead_s: float; descend: bool; drop_alt: float
                    pct_per_min: float; reserve_pct: float
@dataclass(frozen=True) class QueueEstimate: finish_t: dict[str, float]; home_t: float; batt_needed_pct: float; feasible: bool; reason: str | None
@dataclass(frozen=True) class AssignResult: queues: dict[str, tuple[str, ...]]; waiting: dict[str, str]; unreachable: dict[str, str]
Router = Callable[[tuple, tuple], float | None]             # planner.Router.route_length
def capability(d: DroneCap, p: AssignParams) -> tuple[bool, list[str]]
def estimate_queue(d: DroneCap, jobs: Sequence[Job], route: Router, p: AssignParams) -> QueueEstimate
def assign(pool: Sequence[Job], drones: Sequence[DroneCap], jobs_by_sid: dict[str, Job], route: Router, p: AssignParams) -> AssignResult
def reachable_from_pad(job: Job, pad_xy, route: Router) -> str | None     # reason if unreachable
```
- Capable: kits_left − len(queue) ≥ 1, link_ok, not out, not returning (battery/no-kits return), and `estimate_queue` of its current queue is feasible. Reasons are strings ("no kits", "link", "battery", "time", "out of service").
- Leg time: `route_len / speed` (+ takeoff `layer_alt / climb_rate` if on_pad) + `drop_overhead_s` + (descend: `2·(layer_alt − drop_alt)/climb_rate`) ; return = route_len(last drop → home)/speed + `layer_alt/climb_rate`. Battery needed = total minutes × pct_per_min; feasible iff `batt_pct − needed ≥ reserve_pct` and `home_t ≤ deadline_t`.
- Greedy insertion: pool processed oldest confirmed first. For each job, for every capable drone and every insertion index after `active`, compute `estimate_queue`; keep feasible candidates; choose minimal drone makespan (`home_t`), tie → earlier finish of the new job, then fewer queued jobs, then config order. No feasible candidate → `waiting[sid] = "; ".join(reasons)` (stays CONFIRMED, re-evaluated every tick). `route` returning None from the pad → `unreachable[sid]` (board → UNREACHABLE, permanent), as does a DropPoint with reachable=False.
- Assignments are sticky: `assign` only adds pool jobs; it never moves a job between healthy drones. Dropout (lost/override/failsafe/launch failure/battery return before DROPPING) → `board.release(drone)` → jobs return to the pool and are picked up in the same or next tick.
- `DeliveryManager` (in delivery.py) runs assignment when the pool is non-empty or a capability changed, at most 2 Hz. Before assignment in each step it recomputes every `board.stale_drops()` entry with `clamp_drop_point(survivor_xy, drop_offset_m, toward=pad_xy, ...)` and `set_drop`; pool jobs with `drop=None` are not assignable. A drop point that changes for a job already in TRANSIT updates that drone's route target on the same tick (re-route from the current position); once AT_TARGET or later the old drop point is kept.

## 19. gcs/delivery.py

```python
class Phase(str, Enum): ON_PAD; WAIT_TAKEOFF; TAKING_OFF; TRANSIT; AT_TARGET; DESCENDING; CONFIRMING; DROPPING; CLIMBING
                        RETURNING; WAIT_LAND; LANDING; RECALLED; ABORTED; OUT
@dataclass(frozen=True) class DropRecord: drop_id: str; sid: str; issued_t: float; release_acked: bool | None; t_release: float | None
@dataclass(frozen=True)
class DeliveryState: drone_id: str; phase: Phase; since: float; job: str | None; route: tuple; target: tuple | None   # (lat, lon, alt)
                     held: str | None; kits_used: int; drop: DropRecord | None; issued_drop_ids: frozenset[str]
                     last_goto_t: float; return_reason: str | None; out_reason: str | None; retries: int
@dataclass(frozen=True)
class DeliveryInputs: now: float; snap: VehicleState; track: Track | None; mission_state: str; health: str
                      job_view: JobView | None; next_job: JobView | None; kits_left: int; settings: dict
                      pad_granted: bool; vertical_ok: bool; hold: str | None; results: tuple[ActionResult, ...]
                      confirm: ConfirmStatus | None; route: Callable; servo: ServoConfig; home_ll: tuple; frame: LocalFrame
@dataclass(frozen=True) class JobView: sid: str; drop_ll: tuple; survivor_ll: tuple
@dataclass(frozen=True) class BoardOp: sid: str; status: SurvivorStatus; reason: str | None; attempts_delta: int   # applied in order by DeliveryManager via board.set_status
# delivery accuracy rows are emitted as Event(source="delivery", message="drop", data={row}) and written by DeliveryManager
def step(s: DeliveryState, i: DeliveryInputs) -> tuple[DeliveryState, list[Action], Intent, list[Event], list[BoardOp]]   # pure; board effects returned, not applied
class ConfirmStatus(str, Enum): PENDING; CONFIRMED; REJECTED
class VisualConfirm(Protocol):
    def begin(self, drone_id: str, sid: str, drop_ll: tuple, survivor_ll: tuple) -> None
    def poll(self, drone_id: str, now: float) -> ConfirmStatus          # non-blocking, control thread
class PassThroughConfirm: begin -> no-op; poll -> CONFIRMED
class DeliveryManager:                                                   # plugs into Orchestrator.tick (G5)
    def __init__(self, cfg, board, plan: MissionPlan, settings, confirm: VisualConfirm, session, clock)
    def step(self, now, snaps, tracks, deconf: DeconflictionResult, results, mission_state) -> tuple[list[Action], dict[str, Intent]]
```
Step 0, always first and in every phase including RECALLED/ABORTED/OUT: process `results` for this drone's DropRecord (`drop_id` match). SERVO_CYCLE result with `release_sent` → `kits_used + 1`; if `release_acked` → survivor DELIVERED, `delivered_t`, accuracy row, `deliveries.jsonl`; if sent but not acked → ERROR, accuracy row with `release_acked=false`, survivor → CONFIRMED (attempts+1) or FAILED at max_delivery_attempts (the kit is counted used: it may have fallen). Result `ok=False` with detail "flushed"/"not commandable"/"duplicate drop_id" (nothing written to the servo) → kits_used unchanged, survivor → CONFIRMED (job released). The DropRecord is cleared once its result is processed. Board updates are applied even if the mission is RECALLING/EMERGENCY, so a drop completing during Recall is still recorded. LAUNCH results update `retries`. Other results are informational.

Priority after step 0 (first match wins): mission EMERGENCY → ABORTED (no actions; LAND is fleet-wide) · RECALLING → RECALLED (job released unless a DropRecord is outstanding; then released when its result arrives) · health override/failsafe/lost or LAUNCH failed twice → OUT (same release rule) · battery < batt_return_pct while airborne and not DROPPING → abandon job (release) → RETURNING · `hold` set → emit HOLD once, freeze phase, survivor HOLDING (EN_ROUTE→HOLDING; back to EN_ROUTE on release) · normal transitions. A DROPPING drone that gets a hold keeps waiting for its SERVO_CYCLE result (the executor finishes it) and holds position meanwhile.

| phase | condition | next | actions / board |
|---|---|---|---|
| ON_PAD | job queued, mission RUNNING | WAIT_TAKEOFF | intent pad "takeoff", target layer |
| WAIT_TAKEOFF | pad_granted and vertical_ok | TAKING_OFF | LAUNCH(layer); survivor EN_ROUTE |
| TAKING_OFF | alt ≥ layer − 1 | TRANSIT | CHANGE_SPEED(delivery_speed); route = Router.route(here, drop) ; GOTO(first wp, layer) |
| TAKING_OFF | 60 s timeout | RETURNING | release job, WARNING |
| TRANSIT | within arrive_radius of wp | (next wp) / AT_TARGET at last | GOTO next; re-send current GOTO every 2 s; route None → job UNREACHABLE (EN_ROUTE→UNREACHABLE), then next job or RETURNING |
| AT_TARGET | within arrive radius, groundspeed < 0.5 for 1 s, hover mode | CONFIRMING | – |
| AT_TARGET | same, descend mode, vertical_ok | DESCENDING | intent target drop_alt; on entry GOTO(drop, drop_alt), re-sent every 2 s while in DESCENDING |
| AT_TARGET | same, descend mode, not vertical_ok | (stay) | intent target drop_alt; HOLD; survivor HOLDING, reason "descent denied: <blocker>"; back to EN_ROUTE when granted |
| DESCENDING | |alt − drop_alt| < 0.5 | CONFIRMING | – ; permission revoked mid-way → HOLD at current alt (survivor HOLDING) until granted, then GOTO(drop, drop_alt) again |
| CONFIRMING | confirm CONFIRMED | DROPPING | `confirm.begin` on entry |
| CONFIRMING | REJECTED or confirm_timeout_s | CLIMBING | attempts+1; job → CONFIRMED (released), or FAILED at max_delivery_attempts (from EN_ROUTE/HOLDING) |
| DROPPING | entry, drop_id not in issued_drop_ids | (stay) | drop_id = f"{drone}-k{kits_used+1}"; add to issued_drop_ids **before** emitting SERVO_CYCLE(channel = kit_channels[kits_used] or channel); survivor DROPPING |
| DROPPING | DropRecord result processed in step 0 | CLIMBING | (board/kit effects done in step 0) |
| CLIMBING | hover mode | TRANSIT (next job) / RETURNING | no climb needed (already at layer) |
| CLIMBING | descend mode, on entry | (stay) | intent target layer; GOTO(drop, layer) once `vertical_ok`, re-sent every 2 s; HOLD while denied |
| CLIMBING | descend mode, alt ≥ layer − 1 | TRANSIT (next job) / RETURNING | – |
| CLIMBING → TRANSIT | next job exists, kits_left ≥ 1, no return_reason | TRANSIT | next job ASSIGNED → EN_ROUTE in this transition; route = Router.route(here, next drop); GOTO first wp |
| CLIMBING → RETURNING | no next job, kits_left 0, or return_reason | RETURNING | – |
| RETURNING | at home overhead (arrive radius, settled) | WAIT_LAND | route to home at layer |
| WAIT_LAND | pad_granted and vertical_ok | LANDING | intent pad "land"; SET_MODE LAND |
| LANDING | disarmed | ON_PAD | pad released; may relaunch for new jobs if capable |

Once-per-kit guarantee: the state machine is the owner (a drop_id is added to `issued_drop_ids` in the same transition that emits the SERVO_CYCLE, and DROPPING never re-emits), the executor is the backstop (rejects duplicate drop_id). No code path outside DROPPING creates SERVO_CYCLE actions; there is no HTTP route for it. Tests (G5): Recall during the SERVO_CYCLE dwell → the fake still receives the hold PWM after the release PWM, the delivery is recorded DELIVERED and the accuracy row written although the drone is RECALLED; Recall while the SERVO_CYCLE is still queued (executor built with `threads=False`, the test calls `process_one` only after submitting RTL) → result "flushed", the fake's servo_log has no release PWM, kits unchanged, survivor back to CONFIRMED (then FAILED at COMPLETE).

Drop accuracy log (session `drop_accuracy.csv`, also `/api/state.deliveries`): `t_wall, drop_id, drone, sid, mode, survivor_lat, survivor_lon, drop_lat, drop_lon, drone_lat, drone_lon, drone_alt_m, err_to_survivor_m, err_to_drop_point_m, release_acked` with drone position = `link.state_at(t_release)` (fallback: snapshot at result time).

Per-drone display status (UI): phase + held reason + kits left/total + current job; per-survivor statuses map to the brief's Assigned / En route / Holding / Dropping / Delivered / Failed (+ Detected, Confirmed (waiting: reason), Unreachable).

## 20. gcs/progress.py, gcs/session_log.py, report.py

```python
def survey_progress_pct(mission_seq: int | None, n_items: int, finished: bool) -> float   # items 2..n−2 are survey wps
class CoverageTracker:            # footprint union, updated ≤ 1 Hz on the control thread
    def __init__(self, areas: Areas, swath_fn: Callable[[float], float], min_alt_m: float)
    def add(self, x, y, alt, mode, t) -> None      # only AUTO and alt ≥ min_alt; segment buffered by swath/2 (cap_style flat)
    def coverage_pct(self) -> float                # area(union ∩ boundary) / area(boundary) × 100
def progress_summary(board_stats, coverage, survey_pct, elapsed_s, limit_s, kits_left_total, unaccounted) -> dict
def is_complete(...)  # thin wrapper of the mission_step completion rule, tested separately
class SessionLog:
    def __init__(self, root: str, name: str | None = None)   # creates <root>/session_gcs_YYYYmmdd_HHMMSS/
    path: str
    def event(self, level, source, message, **data); def operator(self, action, ok, code, message, args=None)
    def track(self, drone_id, snap, phase); def board(self, entry); def delivery(self, rec); def conflict(self, c)
    def drop_accuracy(self, row); def write_json(self, name, obj); def close(self)
    recent_events(n=50) -> list; recent_operator(n=50) -> list; write_errors: int
```
Files: `events.jsonl`, `operator_log.jsonl`, `tracks.csv` (t_wall, t_mono, drone, lat, lon, alt_rel_m, mode, armed, batt_pct, sats, phase; 2 Hz), `board_history.jsonl`, `deliveries.jsonl`, `conflicts.jsonl`, `drop_accuracy.csv`, `mission.json` (boundary, fence, safe, scout path, estimates), `settings_locked.json`, `checklist.json`, `params_before.json`, `summary.json` (at COMPLETE: elapsed, coverage, survivors by status, deliveries, accuracy stats, unaccounted drones). Writer thread drains a queue and flushes every 1 s; an OSError increments `write_errors`, logs ERROR once per file and adds a global warning; never fatal. The folder name matches the existing `session_*/` gitignore. G3 implements event/operator/write_json; G5 the rest.

`report.py`: unchanged two-argument legacy usage; new `python report.py <session_gcs_dir>` (one argument, detected by `summary.json` or `tracks.csv` with a `drone` column) writes `report.html` using `REPORT_GCS_HTML` + `DRAW_MULTI_JS` (boundary/fence/safe, per-drone tracks in config colours, survivors coloured by status, drop points and release positions, tables for deliveries and accuracy).

## 21. gcs/video.py

```python
class VideoSource:
    def __init__(self, drone_id, url: str | None, detection_url: str | None, clock=time.monotonic, opener=urllib.request.urlopen)
    def start(self); def stop(self)
    def latest(self) -> tuple[bytes | None, float]          # JPEG, monotonic time
    def detection(self) -> bytes | None                     # fetched from detection_url at most every 2 s while clients ask
    def status(self) -> dict                                # {"configured", "status": "none"|"connecting"|"connected"|"stale"|"dead", "last_frame_age_s", "error", "has_detection"}
    def frames(self, max_fps=10) -> Iterator[bytes]         # multipart chunks for one browser client
```
http(s) URLs: a reader thread opens the URL (timeout 5 s), extracts JPEGs by scanning for SOI `FFD8` / EOI `FFD9` (works with any multipart boundary or a single-JPEG endpoint polled at 2 Hz), keeps only the newest frame (max 2 MB per frame, else drop + error). Status: connected if last frame ≤ 2 s old, stale ≤ 5 s, dead after that or on connect error; reconnect with backoff 1, 2, 5 s (DEBUG per retry, WARNING once on transition to dead). `rtsp://`/`udp://`: if `cv2` imports, a relay thread uses `cv2.VideoCapture(url)` and re-encodes JPEG at ≤ 10 fps; otherwise status dead with error "install opencv-python or use an MJPEG URL". Clients are fully decoupled from the source, so a dead source never blocks a Flask thread for more than one frame interval.

## 22. gcs/tiles.py and tools/cache_tiles.py

```python
def deg2tile(lat, lon, z) -> tuple[int, int]; def tile2deg(x, y, z) -> tuple[float, float]   # NW corner
def tiles_for_bbox(south, west, north, east, z) -> Iterator[tuple[int, int]]
def count_tiles(bbox, zmin, zmax) -> int
def find_tile(tiles_dir, z, x, y) -> str | None           # tiles/{z}/{x}/{y}.jpg|.png
def grid_png() -> bytes                                    # 256x256 grid PNG built with zlib/struct, cached
def tile_info(tiles_dir) -> dict                           # from tiles/source.json + zoom levels present
```
`tools/cache_tiles.py --source <name> (--bbox S,W,N,E | --mission <file>) [--buffer-m 300] --zoom 14-19 [--out tiles] [--max-tiles 4000] [--rate 4]`: uses the template from gcs_config tiles.sources, `urllib.request` with User-Agent `RescueSwarm-tilecache/1.0`, ≤ rate req/s, 3 retries, skips existing, atomic writes, refuses if `count_tiles > max-tiles`, writes `tiles/source.json` {source, url, attribution, licence note, fetched_at, zooms}. Tile source decision: default `eox_s2cloudless_2020` (EOX Sentinel-2 cloudless, CC BY-NC-SA 4.0: copying and offline use permitted with attribution for non-commercial use; native resolution ≈ 10 m, so useful to about z16). For field-detail imagery (z17–20) the documented path is the team's own orthophoto converted to XYZ tiles (e.g. gdal2tiles `--xyz`) dropped into `tiles/`, or a `custom` URL whose licence the team has confirmed allows offline caching. OSM public tile servers, Google, Bing and Esri World Imagery are explicitly not to be used (their terms forbid bulk/offline caching). The EOX URL template must be confirmed working when caching (G1 verifies or adjusts it; it is config, not code). `tiles/` is gitignored.

## 23. gcs/server.py and /api/state

`create_app(ctx: AppContext) -> Flask` where `AppContext(cfg, orchestrator, store, fleet, board, videos: dict[str, VideoSource], tiles_dir)`. `__main__` serves it with `werkzeug.serving.make_server(host, port, app, threaded=True)` (shutdown-able in tests). Every response from `/api/*` has `Cache-Control: no-store`. Every POST requires header `X-RescueSwarm: 1` and must pass `_origin_ok`; otherwise 403 (blocks cross-site form posts from other pages in the same browser and DNS-rebinding Host values). Origin is compared with the request's own Host, so the UI works whether the operator opens `http://127.0.0.1:8000` or `http://localhost:8000`:
```python
LOOPBACK = {"127.0.0.1", "localhost", "[::1]"}
def _origin_ok(req, cfg) -> bool:
    host = req.host                                   # Host header, e.g. "localhost:8000"
    name, _, port = host.rpartition(":")
    if not port.isdigit() or int(port) != cfg.gcs.port:
        return False
    bound_loopback = cfg.gcs.host in LOOPBACK
    if bound_loopback and name not in LOOPBACK:       # loopback bind: only loopback Host names
        return False
    if not bound_loopback and cfg.gcs.host not in ("0.0.0.0", "::") and name not in LOOPBACK | {cfg.gcs.host}:
        return False                                  # specific-IP bind: that IP or loopback
    origin = req.headers.get("Origin")
    return origin is None or origin == f"http://{host}"
```
With a `0.0.0.0` bind any Host name is accepted (that mode is already flagged as unauthenticated). `__main__` prints the URL to open as `http://127.0.0.1:<port>/`. Tests: POSTs with `Origin: http://localhost:8000` and `http://127.0.0.1:8000` (matching Host) succeed; `Origin: http://evil.example` → 403; `Host: evil.example:8000` on a loopback bind → 403; missing `X-RescueSwarm` → 403; an `abort` POST in RUNNING with the localhost origin → 202. JSON bodies ≤ 64 KB, `Content-Type: application/json`, unknown keys → 400.

| method | route | behaviour |
|---|---|---|
| GET | `/` | `gcs/static/index.html` |
| GET | `/static/<path>` | Flask static |
| GET | `/api/health` | `{"ok": true}` |
| GET | `/api/state` | schema below (UI polls every 500 ms; polling chosen over SSE: no long-lived threads, survives reloads) |
| GET | `/api/settings` | `{schema: [FieldSpec…], values, validation: {errors, warnings}, locked, presets: {builtin, user}}` |
| POST | `/api/settings` | `{"values": {key: value}}` → 200 `{values, validation}` / 400 field errors / 409 locked |
| POST | `/api/settings/preset/load` | `{"name"}` → 200 / 404 / 409 |
| POST | `/api/settings/preset/save` | `{"name"}` → 201 / 400 bad name |
| POST | `/api/mission/load` | multipart field `file` (≤ 5 MB) → 200 `{mission, plan}` / 400 `{error, detail}` / 409 wrong state |
| POST | `/api/mission/prepare` | 202 / 409 (state or settings/plan errors listed) |
| POST | `/api/mission/start` | `{"confirm": true}` → 202 / 409 |
| POST | `/api/mission/abort` | 202 in COUNTDOWN/RUNNING/RECALLING else 409 |
| POST | `/api/mission/recall` | 202 in COUNTDOWN/RUNNING else 409 |
| GET | `/tiles/<int:z>/<int:x>/<int:y>` | cached tile (Cache-Control max-age=86400) or grid PNG with `X-Tile-Fallback: 1`; z 0–22 and 0 ≤ x,y < 2^z else 404 |
| GET | `/api/tiles/info` | `tile_info()` |
| GET | `/video/<drone_id>` | multipart/x-mixed-replace relay; 404 unknown drone; 503 no source/no frame yet |
| GET | `/video/<drone_id>/frame.jpg` | latest frame or 204 |
| GET | `/video/<drone_id>/detection.jpg` | latest detection thumbnail or 204 |

There are no per-drone command routes, no servo route, no waypoint/survivor editing route. `tests/test_routes.py` asserts `{(rule.rule, method)}` of `app.url_map` (excluding HEAD/OPTIONS) equals `EXPECTED_ROUTES`; each group extends that constant with the routes it adds (G1: `/`, `/static`, `/api/health`, `/api/state`, `/tiles`, `/api/tiles/info`; G2: settings + mission load; G3: prepare/start/abort/recall; G4: the three video routes), and after G4 it equals this table exactly. Operator actions available to the UI: load file, settings/presets/prepare (pre-Start only), Start, Abort, Recall.

`/api/state` (schema 1; `null` where unknown):
```json
{"schema": 1, "t": 0.0, "wall": "ISO",
 "mission": {"state": "RUNNING", "since_s": 0, "reason": null, "elapsed_s": 0, "time_limit_s": 1800, "recall_at_s": 1620,
             "countdown_s": null, "settings_locked": true, "session_dir": "…", "allowed_actions": ["abort","recall"],
             "file": {"name": "", "format": "kml", "area_m2": 0, "warnings": []}},
 "plan": {"boundary": [[0,0]], "fence": [], "safe": [], "scout_path": [], "pad": [0,0],
          "estimates": {"scout_time_s": 0, "path_m": 0, "swath_m": 0, "spacing_m": 0, "trigger_m": 0, "photos": 0},
          "validation": {"errors": [{"code": "", "message": ""}], "warnings": []}},
 "drones": [{"id": "scout", "name": "Scout", "role": "scout", "sysid": 1, "color": "#00c853",
   "link": {"status": "ok", "age_s": 0.4, "connection": "COM5", "sysid_seen": 1, "stale": false, "companion_age_s": 0.8, "companion_status": "active"},
   "rc": {"present": true, "healthy": true},
   "pos": {"lat": 0, "lon": 0, "alt_rel_m": 0, "heading_deg": 0, "groundspeed_mps": 0, "age_s": 0}, "home": [0,0],
   "mode": "AUTO", "armed": true, "landed_state": "in_air", "fw": "4.6.2",
   "battery": {"pct": 82, "volt": 15.8}, "gps": {"fix": 3, "sats": 14, "hdop": 0.8},
   "phase": "SURVEY", "health": "ok", "commandable": true, "hold": null,
   "kits": {"total": 5, "left": 3}, "job": "S3", "queue": ["S5"],
   "warnings": [], "trail": [[0,0]], "checklist": [{"id": "gps", "label": "", "status": "pass", "detail": ""}],
   "video": {"configured": true, "status": "connected", "last_frame_age_s": 0.2, "has_detection": true}}],
 "survivors": [{"id": "S1", "lat": 0, "lon": 0, "conf": 0.8, "hits": 4, "confirmed": true, "status": "EN_ROUTE",
   "assigned_drone": "deliveryA", "drop_point": [0,0], "drop_clamped": false, "reason": null, "attempts": 0,
   "first_seen_s": 0, "confirmed_s": 0, "delivered_s": null, "last_heard_age_s": 1.2}],
 "deliveries": [{"drop_id": "deliveryA-k1", "drone": "deliveryA", "survivor": "S1", "t_s": 0, "mode": "hover",
   "release_acked": true, "err_to_survivor_m": 2.9, "err_to_drop_point_m": 0.4}],
 "pad": {"holder": null, "holder_kind": null, "queue": [{"drone": "", "kind": "takeoff", "wait_s": 0}]},
 "conflicts": {"active": [{"a": "", "b": "", "horiz_m": 0, "vert_m": 0, "yielder": ""}], "recent": []},
 "progress": {"coverage_pct": 0, "survey_progress_pct": 0, "found": 0, "confirmed": 0, "delivered": 0,
              "kits_left": 0, "complete": false, "unaccounted": []},
 "reports": {"accepted": 0, "duplicate": 0, "stale": 0, "rejected": 0, "known_count_remote": 0},
 "operator_log": [{"t_wall": "", "action": "", "ok": true, "message": ""}],
 "events": [{"t_wall": "", "level": "WARNING", "source": "", "message": ""}],
 "warnings": []}
```
`trail` = last 120 positions at 1 Hz. `link.stale` = status not "ok". `link.companion_status` = "active" (MAV_STATE_ACTIVE), "standby" (any other value) or null (no companion heartbeat; always null for delivery drones). `rc` mirrors `rc_present`/`rc_healthy`. Sections not yet implemented by an earlier group are present with empty values (G1 delivers the full skeleton), so the schema test never changes shape.

UI (`gcs/static/`): Leaflet map (`L.tileLayer('/tiles/{z}/{x}/{y}', {maxNativeZoom: info.max_zoom, maxZoom: 21})`, attribution text from `/api/tiles/info`, Leaflet attribution prefix set to the local string "Leaflet"), boundary (yellow), fence (red dashed), safe area (blue dashed), scout path, pad circle, role-coloured rotated triangle markers + trails, survivors coloured by status with drop points, conflict lines. Side panel: mission bar (state, timer elapsed/limit, file name+area, buttons Load / Prepare / Start / Recall All / Abort, enabled from `allowed_actions`; Start, Recall and Abort use a two-click confirm within 3 s), fleet cards, checklist, survivor/board list, kit status per drone, progress bars, video panel (`<img src="/video/<id>">`, reloaded on status change; detection thumbnail), settings tab generated from `/api/settings` schema (read-only when locked), operator log + events. Offline-asset rule. Exact allowlist `ALLOWED_URL_STRINGS = {"http://www.w3.org/2000/svg", "https://leafletjs.com"}`: leaflet.js 1.9.4 contains the SVG namespace URI (used by `createElementNS` and the inline flag SVG in the attribution prefix; a namespace identifier, never fetched) and `https://leafletjs.com` (in the `@preserve` header and the default attribution link; the prefix override keeps it off the page). Provenance files with other URLs live in `third_party/` and are not served. `tests/test_offline_assets.py` fetches `/` and every `/static/...` file referenced by index.html (and every file under `gcs/static/` directly) through the Flask test client, asserts every `https?://[^\s"')<>]+` match is in `ALLOWED_URL_STRINGS`, and asserts no `src=`, `href=`, `url(`, `import`, or `fetch(` value starts with `http` or `//`. Our own files (`index.html`, `app.js`, `app.css`) contain no URL strings at all. If the verified Leaflet files turn out to contain any other URL string, G1 reports it in its step output and does not widen the allowlist on its own.

## 24. Companion package

`python -m companion --config companion_config.json [--fc /dev/serial0] [--baud 921600] [--sysid 1] [--detector yolo] [--http-host 0.0.0.0] [--http-port 8080]`

`companion_config.json`: `fc {connection, baud, sysid, compid: 191}`, `camera` (same keys as demo_config camera), `overlap {forward}`, `min_agl_m` (default 6), `detector {name: "yolo"|"grounding_dino"|"stub", weights, conf, tile, tile_overlap, person_class, prompt}`, `clusters {radius_m: 3, confirm_hits: 2, confirm_conf: 0.6}`, `http {host, port}`, `session_root`. Validated at start (fatal on error).

```python
# companion/fc_link.py
ALLOWED_TX = {"HEARTBEAT", "DEBUG_FLOAT_ARRAY"}
class ReadOnlyViolation(RuntimeError)
class ReadOnlyFCLink:
    def __init__(self, connection, baud, sysid: int, compid=191, connect=mavutil.mavlink_connection)
    # source_system = sysid, source_component = 191. Waits for the autopilot heartbeat; if its sysid != configured sysid -> fatal.
    def start(self); def close(self)
    def snapshot(self) -> dict          # same keys as fc.FC.snapshot() + "home": (lat, lon) | None, "home_source"
    def state_at(self, t) -> tuple | None
    gps: tuple; armed: bool
    def send_survivor(self, report: SurvivorReport) -> None        # self._send(survivor_msg.build(self.m.mav, report, t_usec)); the only outward API besides the heartbeat
    def _send(self, msg) -> None        # checks msg.get_type() in ALLOWED_TX else raises ReadOnlyViolation; then self.m.mav.send(msg) under _send_lock.
                                        # All writes go through here; no *_send() convenience method of pymavlink is called anywhere in companion/.
    fc_data_fresh(now) -> bool          # GLOBAL_POSITION_INT and ATTITUDE from the FC both < 1 s old
# companion/detectors/__init__.py
@dataclass(frozen=True) class Detection: x1: float; y1: float; x2: float; y2: float; conf: float; label: str = "person"
class DetectorUnavailable(RuntimeError)
class Detector(Protocol):
    name: str
    def load(self) -> None                          # may raise DetectorUnavailable
    def detect(self, image_bgr: "np.ndarray") -> list[Detection]
    def close(self) -> None
REGISTRY: dict[str, type] = {"yolo": YoloDetector, "grounding_dino": GroundingDinoDetector, "stub": StubDetector}
def create_detector(cfg: dict) -> Detector
# yolo.py: wraps vision.load_detector + vision.tiled_detect.  grounding_dino.py: load() raises DetectorUnavailable("not implemented yet") (agent keeps logging photos).
# stub.py: StubDetector(script: dict[int, list[Detection]] | callable) returns scripted detections per frame index (tests, rehearsals).
# companion/survey.py
def trigger_distance(agl_m, cam, overlap_forward) -> float      # along-track footprint × (1 − fwd), ≥ 1 m
def should_trigger(mode, armed, agl, min_agl, dist_since_last, trigger_m, frame_age_s) -> bool
      # True iff mode == "AUTO" and armed and agl >= min_agl and dist_since_last >= trigger_m and frame_age_s <= 0.5
class CompanionSurvey:   # adapted from vision.Survey: trigger/worker/track threads, uses Detector, vision.Clusters, geotag
    def __init__(self, link, cfg, detector, grabber, out_dir, reporter, clock=time.monotonic)
# companion/reporter.py: Reporter(link, session_id, clock) — rev bookkeeping + send policy of section 16
# companion/http.py: Flask on cfg.http: /video (live MJPEG), /annotated (MJPEG of last annotated), /last.jpg, /status.json
```
Session folder `session_companion_YYYYmmdd_HHMMSS/`: `photos/`, `annotated/`, `track.csv`, `survivors.json`, `detections.geojson`, `reports_sent.jsonl`. HTTP on the companion binds 0.0.0.0 by default (it serves video to the GCS over the team network); docs flag that it has no auth and must only be on the team's own network. The companion never sends commands, never requests streams; it depends on the stream-rate params (SR2_* on ≤4.6, MAV3_* on 4.7 with the default port layout) written by the GCS (section 12).

Companion heartbeat: 1 Hz `HEARTBEAT(type=MAV_TYPE_ONBOARD_CONTROLLER (18), autopilot=MAV_AUTOPILOT_INVALID (8), base_mode=0, custom_mode=0, system_status=MAV_STATE_ACTIVE (4) if fc_data_fresh() else MAV_STATE_STANDBY (3))`, built with `mav.heartbeat_encode` and sent through `_send`. The GCS vehicle filter relies on `autopilot == INVALID` so the companion heartbeat (same sysid as the FC) is never mistaken for the autopilot, and the scout `companion` checklist item relies on `system_status`.

Read-only test (byte level, G4): wrap `link.m.write` with a capture function, run the agent with the StubDetector for N frames against a fake FC (including trigger, geotag, reporter resend cycles), parse every captured byte with a fresh `pymavlink.dialects.v20.ardupilotmega.MAVLink` parser and assert the set of message ids ⊆ {0 (HEARTBEAT), 350 (DEBUG_FLOAT_ARRAY)} and every frame's (srcSystem, srcComponent) == (sysid, 191). A second test asserts `_send` raises ReadOnlyViolation for a COMMAND_LONG. A source grep test asserts no `_send(` pymavlink convenience call (`\.\w+_send\(`) appears under `companion/`.

## 25. Fake autopilot and test harness

`fake_autopilot.py` becomes `class FakeAutopilot` + `main()`; default CLI behaviour stays compatible with the existing README rehearsal (sysid 1, `udpout:127.0.0.1:14560`).
```python
class FakeAutopilot:
    def __init__(self, sysid=1, port=14560, *, host="127.0.0.1", home=(-35.363261, 149.165230), fw="4.6",
                 companion_port: int | None = None, time_scale=1.0, batt_drain_pct_per_min=2.0, record: str | None = None)
    def start(self); def stop(self)                  # stop = stop sending everything (link-loss simulation)
    def pause(self); def resume(self)
    received: list[dict]        # every received message as {"t", "type", fields...}, thread-safe (lock), also JSONL if record
    servo_log: list[tuple[float, int, int]]          # (t, channel, pwm) per DO_SET_SERVO
    commands: list[tuple[float, int, tuple]]         # every COMMAND_LONG (cmd, params)
    state: dict                                      # mode, armed, lat, lon, alt, batt, home, mission
    def set_mode_external(self, mode: int)           # simulate pilot override / failsafe in tests
```
CLI flags: `--sysid --port --host --home LAT,LON --fw {4.6,4.7} --companion-port --time-scale --batt-drain --record PATH --override-after S` (replaces the OVERRIDE env var). Behaviour (G1 base, G3 and G5 extend as marked):
- G1: HEARTBEAT 1 Hz (type QUADROTOR, autopilot ARDUPILOTMEGA) from (sysid, 1); GLOBAL_POSITION_INT/ATTITUDE/GPS_RAW_INT/SYS_STATUS/VFR_HUD/EXTENDED_SYS_STATE at 5 Hz; COMMAND_ACK for every COMMAND_LONG; SET_MESSAGE_INTERVAL/REQUEST_MESSAGE acks; HOME_POSITION and AUTOPILOT_VERSION on request; recording.
- G3: param store seeded per `--fw`:
  - 4.6: RTL_ALT (cm), RTL_ALT_FINAL (cm), RTL_CLIMB_MIN (cm), WPNAV_SPEED (cm/s), SYSID_MYGCS, SYSID_THISMAV, SR0..SR3_{POSITION,EXTRA1,EXT_STAT,EXTRA3}, SERIAL0..2_OPTIONS (0). PARAM_REQUEST_READ of an unknown name: no reply.
  - 4.7: RTL_ALT_M, RTL_ALT_FINAL_M, RTL_CLIMB_MIN_M, WP_SPD, MAV_GCS_SYSID, MAV_SYSID, MAV1..MAV3_{POSITION,EXTRA1,EXT_STAT,EXTRA3,OPTIONS} (no SR*). Unknown name: PARAM_ERROR(error=MAV_PARAM_ERROR_DOES_NOT_EXIST) addressed to the requester.
  - both: SERIAL0..2_PROTOCOL (2), SERIAL2_BAUD, FENCE_*, FS_GCS_ENABLE, FS_GCS_TIMEOUT, BATT_*, RTL_CONE_SLOPE (3), SERVO9..13_*.
  - `--param NAME=VALUE` (repeatable) overrides a seed (tests: NO_FORWARD/UNICAST bits, SERIAL2_PROTOCOL 0); `--drop-param-replies N` drops the first N replies to PARAM_REQUEST_READ (lossy-link test of the tri-state resolution); `--rc-failsafe` reports RC_RECEIVER present but unhealthy in SYS_STATUS (default: present and healthy).
  - DO_SET_SERVO recording into `servo_log` and SERVO_OUTPUT_RAW (2 Hz) reflecting the last PWM per channel (moved here from G5 because G3 preflight verifies the hold PWM).
  - PARAM_SET updates; mission/fence protocol as today; arming refused if outside uploaded fence; NAV_TAKEOFF climb 2 m/s; AUTO follows uploaded waypoints at mission speed and emits MISSION_CURRENT/MISSION_ITEM_REACHED, final RTL item → RTL; RTL climbs to rtl alt, flies home, descends to final (0 → land and disarm); LAND 1 m/s then disarm; battery drain.
- G4: `--companion-port`: binds `udpin` on that port; every message received there (RSURV DEBUG_FLOAT_ARRAY and the companion HEARTBEAT alike) is forwarded byte-for-byte with `gcs_conn.write(bytes(msg.get_msgbuf()))` (original header, src (sysid, 191), seq and CRC kept). Re-sending a parsed message with `mav.send(msg)` is wrong: `pack()` rewrites the source to the fake's own (sysid, 1), verified with pymavlink 2.4.50. The fake also streams GLOBAL_POSITION_INT/ATTITUDE/HEARTBEAT to the companion port's peer (the companion's FC data), so `companion_status` becomes ACTIVE. Unit test: a (1, 191) RSURV sent to the companion port arrives at the GCS side with `srcSystem == 1` and `srcComponent == 191`.
- G5: GUIDED SET_POSITION_TARGET_GLOBAL_INT movement at the DO_CHANGE_SPEED speed (default 5 m/s horizontal, 2 m/s vertical).

Servo counting rule (G5 tests and G6 E2E): count entries in `servo_log` with `pwm == release_pwm` on the configured channel(s) whose time is after Start, collapsing consecutive identical (channel, pwm) entries into one transition (executor retries resend the same PWM). That count must equal the number of DELIVERED survivors plus the number of drops with `release_sent and not release_acked`. Hold PWMs from Prepare and from each cycle are not counted.

All simulated motion uses `dt × time_scale`.

Harness (`tests/conftest.py`): sets MAVLINK20; `free_udp_port()`; `fake_fleet(n=3, time_scale=…)` fixture starting FakeAutopilots with sysids 1..3 and returning `(fakes, GcsConfig)` built from `gcs_config.fakes.json` with ports substituted; `fleet` fixture (started Fleet, waits ≤ 10 s for OK); `FakeClock`; `default_settings`; fixture paths. Fixture mission files in `tests/fixtures/missions/`: `square.waypoints`, `square_fence.waypoints`, `square.poly`, `square.kml`, `square.geojson`, `square.csv`, `square_noheader.csv`, `L_shape.geojson`, `bowtie.geojson` (self-intersecting), `too_big.kml` (~20 ha), `two_points.csv`; the KMZ is generated in a fixture by zipping `square.kml` (no binary in git). Square field = sitl_test_field boundary (≈ 0.65 ha, default SITL home inside). Tools: `tools/run_fakes.py --config gcs_config.fakes.json [--time-scale]` (spawns one process per drone, companion ports 14561 for the scout), `tools/inject_survivor.py --to udpout:127.0.0.1:14561 --sysid 1 --id N --lat --lon [--conf --hits --confirmed --rev --ref LAT,LON]`, `tools/check_forwarding.py`, `tools/sitl_fleet.sh` (WSL: three `sim_vehicle.py -v ArduCopter -I{i} --sysid {i+1} --no-mavproxy -A "--serial0 tcp:0" --custom-location=LAT0,LON_i,ALT0,0` instances, i = 0, 1, 2, with `LON_i = LON0 + i*1.2/(111320*cos(radians(LAT0)))` (homes 1.2 m apart east–west; same lat, alt, heading 0), LAT0/LON0/ALT0 defaulting to the sitl_test_field home `-35.363261, 149.165230, 584`; GCS uses `gcs_config.sitl.json`). The script computes LON_i with `python3 -c`.

Test split: unit (pure, no sockets): mission_file, settings rules, planner, assign, delivery `step`, deconfliction, mission_step/override classifier, survivor_msg, board, progress, tiles maths, companion trigger/should_trigger/reporter with fake link. Integration (fakes over UDP, `@pytest.mark.integration`, still run by default, ≤ ~90 s total): VehicleLink/Fleet (connect, mismatch, link age), preflight with both `--fw` variants, executor servo dedupe, orchestrator start/recall/abort, delivery end-to-end with GUIDED fake, video proxy against a local MJPEG test server, Flask test_client for every route. `@pytest.mark.e2e`: `tests/test_e2e.py` full stack in-process (3 fakes, companion forwarding, injected reports, time_scale 10).

## 26. Failure handling summary

| failure | detection | recoverable? | behaviour | log |
|---|---|---|---|---|
| COM port missing/unplugged | open/read raises | yes | PORT_ERROR, reopen every 3 s, checklist fail | WARNING on transition |
| wrong drone on a radio | autopilot sysid ≠ expected | no (until restart) | SYSID_MISMATCH, never commanded, Prepare fails | ERROR once |
| link stale (> 3 s) | heartbeat age | yes | card warning; vertical moves near it treated conservatively | WARNING on transition |
| link lost (> link_lost_s) | heartbeat age | drone OUT for the run | jobs released + reassigned; FC's FS_GCS RTLs it; still counted for completion (unaccounted after 120 s) | WARNING |
| command not acked | RPC result | per action policy | mode cmds retried by executor; LAUNCH retried once then OUT; GOTO resent every 2 s | ERROR after final failure |
| pilot override | override classifier | no | stop commanding that drone, release jobs | WARNING |
| FC failsafe (RTL/LAND/fence/battery) | classifier | no | release jobs, landing manager may land from RTL hover | WARNING |
| stale/missing position | pos_age_s > 2 | yes | deconfliction inflation, assignment marks link not ok | WARNING |
| servo release not acked | SERVO_CYCLE result | yes | kit counted used, survivor back to pool (attempt+1) | ERROR |
| bad survivor report | decode | yes | rejected, counted | WARNING (rate-limited) |
| mission file invalid | parser | yes | 400, state unchanged | WARNING |
| settings invalid | schema/rules | yes | 400 or Prepare blocked | INFO |
| param missing on FC | resolve_param_names (`absent`) | no for that Prepare | checklist fail with param name | ERROR |
| param read lost on radio | `timeout` on a PARAM_ERROR-capable FC | yes (Prepare again) | checklist fail "param read timed out", never falls through to another alias | WARNING |
| scout forwarding misconfigured | `forwarding` item (protocol / NO_FORWARD / UNICAST bits) | yes (operator sets param, reboots FC) | Prepare fails with the param name | ERROR |
| companion blind (no FC data) | companion heartbeat `system_status` STANDBY | yes | `companion` item fails (or warns if not required); live card warning | WARNING |
| RC radio failsafe active | SYS_STATUS RC_RECEIVER present, not healthy | yes (turn transmitter on) | `rc_failsafe` item fails (RTL would land unsequenced) | WARNING |
| upload failed | count mismatch / no ACK | yes (Prepare again) | checklist fail, state LOADED | ERROR |
| video source dead | relay | yes | status dead, reconnect backoff, 503 to clients | WARNING once |
| tile missing | find_tile | yes | grid fallback | none |
| session write error | OSError | yes | global warning, continue | ERROR once per file |
| control-loop exception | tick try/except | 3 in a row → global recall | RECALLING | ERROR / CRITICAL |
| GCS process dies | FC FS_GCS | — | each FC RTLs to its staggered layer (RTL_CONE_SLOPE = 0 keeps the layer near home) and hovers over its home at RTL_ALT_FINAL = rtl_alt (or lands if rtl_auto_land); if RC radio failsafe is active, ArduCopter RTL lands instead of hovering (unsequenced, documented); critical battery → LAND | docs |

Invariant ownership: settings ranges/rules → settings.py (single source; server and orchestrator only call it). Containment of every planned or routed segment → planner (Router only returns covered segments; validate_plan for the scout path). One airborne drone in the pad zone → deconfliction pad queue. Survivor status legality and report idempotency → board. Once-per-kit release → delivery state machine, backstopped by executor. Only GCS commands FCs → companion `_send` allowlist (byte-level TX capture test). Survivor-status legality across delivery and finalize → board `ALLOWED` (edge-walk test). Every executor action yields exactly one ActionResult → executor (flush/supersede/preempt tests). Operator input limits → server url_map (tested) + orchestrator `ALLOWED_ACTIONS`.

## 27. Implementation groups

| group | tasks | delivers | interfaces later groups rely on |
|---|---|---|---|
| G1 | 1–3 | pytest setup (ensurepip, requirements*.txt pins incl. opencv in dev, README Pi section → requirements-companion.txt, pytest.ini, .gitattributes, .gitignore `tiles/`, `presets_user/`), `gcs/config.py`, `vehicle.py` (full public API of section 6, including goto/servo/tri-state get_param/probe_param_errors/upload methods, companion_status and rc fields), `fleet.py`, `executor.py` skeleton with Action/ActionResult types, fake autopilot G1 features, `__main__ --cli`, `server.py` with `/`, `/static`, `/api/health`, `/api/state` full skeleton (section 23), `/tiles`, `/api/tiles/info`, `_origin_ok`, `api_state.py`, `tiles.py`, `tools/cache_tiles.py`, Leaflet 1.9.4 vendored with integrity check (stop and ask the user for the tarball if the fetch fails) + `third_party/` provenance + `test_offline_assets.py`, `tests/test_routes.py` with G1 `EXPECTED_ROUTES`, `test_mavlink20.py`, UI map + fleet cards, gcs_config*.json, `tools/run_fakes.py`, `tools/sitl_fleet.sh` (with `--serial0 tcp:0` and the LON_i formula) | VehicleState fields, VehicleLink methods, Fleet, Track/to_track, AppContext + route registration, api_state section builders, FakeAutopilot class API |
| G2 | 4–6 | `mission_file.py`, `settings.py` (+ presets), `planner.py` (+ make_mission import refactor, golden test), `/api/mission/load`, `/api/settings*`, UI load button, boundaries/estimates, settings tab | MissionFile, SettingsStore (lock/unlock/snapshot_hash), build_plan/MissionPlan, Router.route/route_length, clamp_drop_point |
| G3 | 7–9 | `preflight.py` (aliases incl. stream/forwarding/cone/climb, tri-state resolution, `forwarding`, `rc_failsafe`, `companion` items), executor complete (flush/supersede/preempt semantics, `threads=False` test mode), `events.py` (Event), `board_view.py` (BoardView + EmptyBoard), `orchestrator.py` (mission_step, override, operator log, lock, PublishedState), `scout.py` (ScoutState/Permissions/scout_step, LandingState/landing_step), `deconfliction.py`, `session_log.py` (events/operator/json), `/api/mission/prepare|start|abort|recall`, checklist UI, fake G3 features (both `--fw` param seeds, PARAM_ERROR, `--param`, `--drop-param-replies`, `--rc-failsafe`, DO_SET_SERVO + SERVO_OUTPUT_RAW) | Orchestrator tick pipeline with `DeliveryManager` slot (`NullDeliveryManager`), BoardView protocol, Event, PublishedState, DeconflictionResult/Intent/Permissions, SessionLog, `on_report` listener hook point |
| G4 | 10–12 | `survivor_msg.py` (build/send split), `companion/` package (heartbeat with FC-data status, `_send`-only TX, byte-level TX test), `board.py` (MissionBoard implementing BoardView, per-key revs, drop_stale, finalize, edge-walk test with the section 19 transition list), `video.py` + video routes (`EXPECTED_ROUTES` final), survivor markers/board panel/video panel, fake `--companion-port` (raw-bytes forwarding), `tools/inject_survivor.py`, `tools/check_forwarding.py` | MissionBoard API (incl. stale_drops/set_drop), SurvivorReport, VideoSource |
| G5 | 13–15 | `assign.py`, `delivery.py` (pure step with step-0 result processing and BoardOps; DeliveryManager replaces the null one and owns drop-point recompute), `progress.py`, session_log remaining files, `report.py` multi-drone, fake GUIDED movement, servo counting rule in tests, UI deliveries/progress | — |
| G6 | 16 + e2e | `docs/*.md`, README update (GCS primary, localhost bind + 0.0.0.0 security note, run commands), `tests/test_e2e.py`, manual e2e run with processes, external-URL grep, make_mission check, SITL forwarding attempt, final report | — |

Dependency direction is strictly backward: G3 uses only G1/G2 modules plus its own `BoardView`/`EmptyBoard` and the fake's servo features; G4 plugs MissionBoard into the orchestrator constructor (`gcs/__main__.py` switches from EmptyBoard) and registers `on_report`; G5 replaces NullDeliveryManager. G6 SITL check additionally verifies one instance hovers at RTL_ALT_FINAL = 25 m after RTL (no RC failsafe in SITL by default) if SITL runs.

Each group runs `d:/rescue_demo_pack/.venv/Scripts/python.exe -m pytest` in the worktree before committing. G6 end-to-end procedure: `tools/run_fakes.py --config gcs_config.fakes.json --time-scale 5`; `python -m gcs --config gcs_config.fakes.json`; POST load `tests/fixtures/missions/square.kml`, prepare, start (with the `X-RescueSwarm` header); `tools/inject_survivor.py` × 3 confirmed reports; poll `/api/state` until survivors DELIVERED and check fake `servo_log` release transitions after Start (servo counting rule, section 25) equal DELIVERED + release-not-acked drops; second run: recall mid-delivery (all RTL) and abort (all LAND); check session folder files; `curl /` and static files grepped for `https?://`; `make_mission.py sitl_test_field.json --out <tmp>` byte-compare with golden.

## 28. Documentation content (G6)

- `docs/CONFIG.md`: every key of section 10 (meaning, unit, default, safe range, effect, FC param it writes, interacting rules R1–R12), gcs_config.json and companion_config.json keys, presets.
- `docs/OPERATIONS.md`: 5-minute setup checklist (power order, radios on hub, `python -m gcs`, load file, check boundary/area, Prepare, read checklist, Start), what Start/Recall/Abort do (RTL all at staggered layers + sequenced landing / LAND in place), what counts as manual intervention (anything other than load/start/abort/recall), pilot-override behaviour.
- `docs/SAFETY.md`: boundary → fence → safe area, altitude layers and RTL staggering with RTL_ALT_FINAL hover and lowest-first landing (why RTL_CONE_SLOPE = 0; RC radio failsafe makes RTL land instead of hover, so each drone's RC transmitter must be on and bound or radio failsafe configured not to be active on the ground), pad sequencing, descent permission, separation watchdog and its limits ("deconfliction, not certified collision avoidance"), every failsafe and who owns it (FC vs GCS), GCS-crash behaviour, settings lock.
- `docs/HARDWARE_SETUP.md`: vehicle sysid 1/2/3 (SYSID_THISMAV on ≤4.6, MAV_SYSID on 4.7), unique radio NETIDs, COM mapping (Device Manager, editing gcs_config.json), FC params (section 12, RTL_ALT vs RTL_ALT_M, RTL_CONE_SLOPE, FS_GCS, battery, servo), RC transmitter/radio-failsafe requirement, scout SERIAL2 for the companion with both name sets side by side: protocol/baud, forwarding (SERIALn_OPTIONS bit 10 = 1024 on ≤4.6; MAVn_OPTIONS bit 1 = 2 NO_FORWARD and bit 4 = 16 UNICAST on 4.7, n = channel + 1), stream rates (SR2_* on ≤4.6, MAV3_* on 4.7, written by the GCS), and how to read the `forwarding`/`companion` checklist items, companion wiring and `python -m companion`, video network options (team Wi-Fi MJPEG now, WFB-ng later via rtsp/udp URL), forwarding verification (section 16).
- `docs/TESTING.md`: pytest commands, fake autopilot usage (`--fw`, `--param`, `--rc-failsafe`, `--companion-port`), `tools/run_fakes.py` + injection walkthrough, 3-instance SITL in WSL (`tools/sitl_fleet.sh`, `-A "--serial0 tcp:0"` and why, the fallback reader on 5760+10·I, home offset formula, ports 5762/5772/5782, SERIAL2 5763…), check_forwarding, what fakes do not prove.
- README: GCS as primary path, run commands, localhost default bind and the no-auth implication of `--host 0.0.0.0`, tile licensing note, legacy single-drone section kept.

## Review responses

Revision 2, responding to `design-review.md` (first pass, CHANGES_REQUESTED). All 24 findings are addressed; none backlogged or ignored.

| # | sev | response | where |
|---|---|---|---|
| 1 | HIGH | Addressed. Stream params added to `PARAM_ALIASES` as `MAV{c1}_*` / `SR{c}_*`, channel computed from SERIALk_PROTOCOL by `mavlink_channel_of`; missing → `fail`. Companion heartbeat `system_status` ACTIVE only with fresh FC data; `VehicleState.companion_status`; `companion` item requires ACTIVE and runs after params are applied. Fake seeds 4.7 `MAV1..3_*` with no SR*, tests cover both. | 6, 12, 24, 25 |
| 2 | HIGH | Addressed. `_origin_ok` compares Origin with the request Host plus a loopback allowlist (the reviewer's code), tests for localhost/127.0.0.1/evil origin/evil Host, `__main__` prints the 127.0.0.1 URL. | 23 |
| 3 | MED | Addressed. Read-only scout `forwarding` item for SERIAL1/2 protocol and NO_FORWARD/UNICAST (4.7) or bit 10 (≤4.6); `this_sysid` alias; HARDWARE_SETUP lists both name sets. | 12, 16, 28 |
| 4 | MED | Addressed. `get_param -> ParamRead` tri-state with PARAM_ERROR (checked in pymavlink 2.4.50: id 345, `error` field, MAV_PARAM_ERROR_DOES_NOT_EXIST = 1). I used an explicit probe (`probe_param_errors`, reading an unknown name) instead of inferring capability from replies during resolution: it decides deterministically whether a timeout may mean "absent", so on PARAM_ERROR-capable firmware a timeout never falls through to another alias. Fake `--fw 4.7` replies PARAM_ERROR, 4.6 stays silent, `--drop-param-replies` tests loss. | 6, 12, 25 |
| 5 | MED | Addressed. `-A "--serial0 tcp:0"` in sitl_fleet.sh, fallback reader documented. | 16, 25, 28 |
| 6 | MED | Addressed. Fake forwards raw `get_msgbuf()` bytes; unit test asserts srcComponent 191 at the GCS. | 16, 25 |
| 7 | MED | Addressed. `survivor_msg.build()`; `send()` for tools only; `send_survivor` goes through `_send`; byte-level TX capture test plus a source grep. | 16, 24 |
| 8 | MED | Addressed. The reviewer's `ALLOWED` table, edge-usage comment, `finalize` rule (DETECTED stays, reported unconfirmed), CLIMBING→TRANSIT sets the next job EN_ROUTE, edge-walk test. | 17, 19 |
| 9 | MED | Addressed. Per-key `revs`, position from the last "updated" key, max hits/conf, `drop_stale` set in ingest and recomputed by DeliveryManager on the control thread via `stale_drops`/`set_drop`. | 16, 17, 18 |
| 10 | MED | Addressed. Explicit flush/supersede/preempt rules, every action yields one result, LAUNCH and RTL check `preempt`, SERVO_CYCLE always completes (≤ 17 s), delivery step 0 processes DropRecord results in every phase, `release_sent` distinguishes "kit may have fallen" from "flushed". Tests for both recall cases. | 8, 19 |
| 11 | MED | Addressed. Event, PublishedState, ScoutPhase/ScoutState, Permissions + `permissions_for`, full `scout_step`/`landing_step` signatures, LandingState, `eligible`, LAUNCH_SCOUT → `launch_requested` → WAIT_TAKEOFF handoff, delivery `step` now also returns BoardOps. | 13, 14, 19 |
| 12 | MED | Addressed. `command` includes "settings"; update/preset load/preset save all map to it; preset save rejected from COUNTDOWN through COMPLETE; IDLE + settings row; RUNNING 409 test. | 10, 13 |
| 13 | MED | Addressed. `BoardView` + `EmptyBoard` in G3; DO_SET_SERVO + SERVO_OUTPUT_RAW moved to G3 fake; `EXPECTED_ROUTES` grows per group and is final after G4. | 2, 13, 25, 27 |
| 14 | MED | Addressed. Exact allowlist of the two strings, provenance moved to `third_party/`, `test_offline_assets.py` spec. | 1, 2, 23 |
| 15 | MED | Addressed. `RTL_CONE_SLOPE = 0`, `rtl_climb_min = 0` (alias), `rc_failsafe` item, `rc_present`/`rc_healthy` in VehicleState and /api/state, docs, G6 SITL hover check. | 6, 12, 26, 27, 28 |
| 16 | NIT | Fixed: `LocalFrame(lat0, lon0)`. | 3, 11 |
| 17 | NIT | Fixed: explicit module list, `test_mavlink20.py`, lazy `mission_io` import in planner. | 1, 11 |
| 18 | NIT | Fixed: four files only (no hashes.txt), SITL field params, exact path equality, variant order. | 2 |
| 19 | NIT | Fixed: servo counting rule. | 25, 27 |
| 20 | NIT | Fixed: DESCENDING GOTO on entry + 2 s resend; CLIMBING GOTO/HOLD rows. | 19 |
| 21 | NIT | Fixed: SHA-512 check against npm `dist.integrity`; stop and ask the user if the fetch fails. | 1, 27 |
| 22 | NIT | Fixed: companion HEARTBEAT fields. | 24 |
| 23 | NIT | Fixed: README Pi section → requirements-companion.txt; opencv in dev requirements plus `importorskip`. | 1, 27 |
| 24 | NIT | Fixed: `LON_i = LON0 + i*1.2/(111320*cos(radians(LAT0)))`. | 25 |



## Open review findings (rev 2) — MUST be applied during planning/implementation

The user chose to end the design loop with the second review still at CHANGES_REQUESTED. The planner and coders must treat every finding in `d:/rescue_demo_pack/.agents/tasks/rescueswarm-gcs/design-review.md` (revision 2: 1 HIGH, 9 MEDIUM, 9 NIT) as part of this design and implement each one's "Fix" as written there. They override any conflicting text above. Fold them into the plan in the right group:

- #1 HIGH pad-column continuous vertical permission, FC-driven RTL grant precondition, RTL_ALL not reversing pad traffic (+ tests)
- #2 `debug_float_array_encode` keyword arguments
- #3 offline-asset test rules vs vendored leaflet.js
- #4 rule R13 `min_layer_gap_m > sep_vertical_m`
- #5 `drops_issued` drop_id scheme + step-0 result rules
- #6 move PublishedState/minimal Orchestrator to G1 and load/settings/SessionLog to G2
- #7 DeliveryManagerProto/DeliveryFactory contract
- #8 sysid identity lock (foreign heartbeats after lock are dropped and counted)
- #9 board reset on load; ingest only in RUNNING/RECALLING
- #10 SITL `--use-dir` per instance
- #11–#19 NITs (lock order doc, UNICAST label, param candidate ordering, 202 pending op, size limits, R14 warning, config key validation, prepare re-plan failure → 409, COM port busy message)
