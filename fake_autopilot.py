"""Fake ArduCopter: just enough MAVLink to rehearse the GCS (and main_demo.py) on a laptop WITHOUT SITL.

NOT a flight simulator. Positions follow a trivial kinematic model:
- GUIDED: NAV_TAKEOFF climbs at 2 m/s; otherwise position hold (GUIDED goto movement arrives in G5).
- AUTO: follows the uploaded mission (DO_CHANGE_SPEED sets the speed, waypoints flown in straight lines,
  MISSION_CURRENT / MISSION_ITEM_REACHED emitted, a final RETURN_TO_LAUNCH item switches to RTL). Without an
  uploaded mission it keeps the legacy behaviour (fly east 8 s, then RTL).
- RTL: climbs to the RTL altitude (RTL_ALT cm on 4.6, RTL_ALT_M on 4.7), flies home at WP speed, then descends to
  RTL_ALT_FINAL(_M): 0 lands and disarms, anything else hovers there (RC failsafe forces a landing, as ArduCopter).
- LAND: 1 m/s down, disarm on touchdown.
Use ArduPilot SITL for the proper rehearsal (tools/sitl_fleet.sh).

Parameters (G3): a store seeded per --fw. 4.6 answers nothing for unknown names; 4.7 answers PARAM_ERROR
(DOES_NOT_EXIST). --param NAME=VALUE overrides/adds a seed, --drop-param-replies N drops the first N replies to
PARAM_REQUEST_READ (lossy radio), --rc-failsafe reports the RC receiver present but unhealthy.
DO_SET_SERVO goes to servo_log and is reflected in SERVO_OUTPUT_RAW (2 Hz). Arming is refused outside an
uploaded fence polygon.

Single fake (legacy rehearsal, unchanged defaults):
    python fake_autopilot.py                     # sysid 1 -> udpout:127.0.0.1:14560
    python main_demo.py --master udpin:127.0.0.1:14560 ...
Three fakes for the GCS:
    python tools/run_fakes.py --config gcs_config.fakes.json
    (or: python fake_autopilot.py --sysid 2 --port 14552   etc.)

The fake sends from an ephemeral local UDP port to host:port, where the GCS listens with udpin.
(pymavlink's own udpout binds the destination port on Windows, which breaks loopback replies.)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink2  # noqa: E402

mv = mavlink2
MODE_STABILIZE, MODE_AUTO, MODE_GUIDED, MODE_LOITER, MODE_RTL, MODE_LAND = 0, 3, 4, 5, 6, 9
RC_RECEIVER_BIT = 65536            # MAV_SYS_STATUS_SENSOR_RC_RECEIVER
SENSORS = RC_RECEIVER_BIT | 0x2F   # gyro, accel, mag, abs pressure, gps + rc receiver
FW_VERSIONS = {"4.6": (4, 6, 2), "4.7": (4, 7, 1)}
HOME_ALT_MSL_M = 584.0
M_PER_DEG = 111320.0
CLIMB_MPS, DESCENT_MPS, LAND_MPS, TAKEOFF_MPS = 2.5, 1.5, 1.0, 2.0
NAV_CMDS = {mv.MAV_CMD_NAV_WAYPOINT, mv.MAV_CMD_NAV_RETURN_TO_LAUNCH, mv.MAV_CMD_NAV_LAND, mv.MAV_CMD_NAV_TAKEOFF}


def seed_params(fw: str, sysid: int) -> dict[str, float]:
    """Parameter names the fake knows, per firmware family (design section 25)."""
    p: dict[str, float] = {}
    if fw == "4.6":
        p.update(RTL_ALT=1500.0, RTL_ALT_FINAL=0.0, RTL_CLIMB_MIN=0.0, WPNAV_SPEED=500.0, SYSID_MYGCS=255.0,
                 SYSID_THISMAV=float(sysid))
        for n in range(4):
            for s in ("POSITION", "EXTRA1", "EXT_STAT", "EXTRA3"):
                p[f"SR{n}_{s}"] = 0.0
        for n in range(3):
            p[f"SERIAL{n}_OPTIONS"] = 0.0
    else:
        p.update(RTL_ALT_M=15.0, RTL_ALT_FINAL_M=0.0, RTL_CLIMB_MIN_M=0.0, WP_SPD=5.0, MAV_GCS_SYSID=255.0,
                 MAV_SYSID=float(sysid))
        for n in (1, 2, 3):
            for s in ("POSITION", "EXTRA1", "EXT_STAT", "EXTRA3", "OPTIONS"):
                p[f"MAV{n}_{s}"] = 0.0
    for n in range(3):
        p[f"SERIAL{n}_PROTOCOL"] = 2.0
    p.update(SERIAL2_BAUD=921.0, FENCE_ENABLE=0.0, FENCE_TYPE=7.0, FENCE_ACTION=1.0, FENCE_ALT_MAX=100.0,
             FENCE_MARGIN=2.0, FENCE_RADIUS=300.0, FS_GCS_ENABLE=0.0, FS_GCS_TIMEOUT=5.0, BATT_MONITOR=4.0,
             BATT_FS_LOW_ACT=0.0, BATT_FS_CRT_ACT=0.0, BATT_LOW_VOLT=10.5, BATT_CRT_VOLT=0.0, RTL_CONE_SLOPE=3.0)
    for n in range(9, 14):
        p.update({f"SERVO{n}_FUNCTION": 0.0, f"SERVO{n}_MIN": 1100.0, f"SERVO{n}_MAX": 1900.0,
                  f"SERVO{n}_TRIM": 1500.0})
    return p


def _text(v) -> str:
    if isinstance(v, str):
        return v.rstrip("\x00")
    return bytes(v).decode(errors="ignore").rstrip("\x00")


def _point_in_poly(lat: float, lon: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        y1, x1 = poly[i]
        y2, x2 = poly[(i + 1) % n]
        if (y1 > lat) != (y2 > lat):
            if lon < (x2 - x1) * (lat - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside


class _UdpWriter:
    """File-like object for pymavlink's MAVLink encoder: every write is one datagram to the GCS."""

    def __init__(self, sock: socket.socket, dest: tuple[str, int]):
        self.sock, self.dest = sock, dest

    def write(self, buf: bytes) -> None:
        try:
            self.sock.sendto(bytes(buf), self.dest)
        except OSError:
            pass          # GCS not listening yet / gone: like a radio with nobody on the other end


class FakeAutopilot:
    def __init__(self, sysid: int = 1, port: int = 14560, *, host: str = "127.0.0.1",
                 home: tuple[float, float] = (-35.363261, 149.165230), fw: str = "4.6",
                 companion_port: int | None = None, fake_companion_id: int | None = None,
                 time_scale: float = 1.0,
                 batt_drain_pct_per_min: float = 2.0, record: str | None = None,
                 override_after_s: float | None = None, verbose: bool = False,
                 params: dict[str, float] | None = None, drop_param_replies: int = 0, rc_failsafe: bool = False):
        if fw not in FW_VERSIONS:
            raise ValueError(f"fw must be one of {sorted(FW_VERSIONS)}")
        if fake_companion_id is not None and (host != "127.0.0.1" or not 2 <= fake_companion_id <= 255):
            raise ValueError("fake companion requires 127.0.0.1 and a component ID between 2 and 255")
        self.sysid, self.port, self.host = sysid, port, host
        self.home = (float(home[0]), float(home[1]))
        self.fw = fw
        self.companion_port = companion_port     # companion forwarding is added in G4; accepted now
        self.time_scale = float(time_scale)
        self.batt_drain = float(batt_drain_pct_per_min)
        self.override_after_s = override_after_s
        self.verbose = verbose
        self.record_path = record
        self.params: dict[str, float] = seed_params(fw, sysid)
        self.params.update({k: float(v) for k, v in (params or {}).items()})
        self.drop_param_replies = int(drop_param_replies)
        self.rc_failsafe = bool(rc_failsafe)

        self.received: list[dict] = []
        self.servo_log: list[tuple[float, int, int]] = []
        self.commands: list[tuple[float, int, tuple]] = []
        self.servo = [0] * 16
        self.state = {"mode": MODE_STABILIZE, "armed": False, "lat": self.home[0], "lon": self.home[1],
                      "alt": 0.0, "target_alt": 0.0, "batt": 95.0, "home": self.home,
                      "mission": {0: [], 1: []}, "vn": 0.0, "ve": 0.0, "vd": 0.0, "heading": 0.0,
                      "mission_seq": 0}
        self._lock = threading.Lock()          # received / commands / servo_log / state / params
        self._send_lock = threading.Lock()     # MAVLink encoder (sequence numbers) + socket
        self._stop = threading.Event()
        self._paused = threading.Event()
        self._threads: list[threading.Thread] = []
        self._pending: dict[int, tuple[int, list]] = {}
        self._auto_t: float | None = None      # sim time AUTO started
        self._ov_t: float | None = None        # sim time of simulated pilot override
        self._sim_t = 0.0
        self._boot = time.monotonic()
        self._record_f = None
        self._prev_mode = MODE_STABILIZE
        self._rtl_stage = "climb"
        self._auto_speed: float | None = None
        self._rtl_wait = False
        self._outbox: list[tuple] = []         # (msg name, args) queued by _step, sent after the lock is released
        self._tick = 0

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):           # Windows: ICMP port-unreachable must not kill recv
            self._sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        self._sock.bind(("", 0))
        self._sock.settimeout(0.2)
        writer = _UdpWriter(self._sock, (host, port))
        self.mav = mavlink2.MAVLink(writer, srcSystem=sysid, srcComponent=1)
        # Independent sequence numbers on the same simulated link.
        self._companion = (mavlink2.MAVLink(writer, srcSystem=sysid, srcComponent=fake_companion_id)
                           if fake_companion_id is not None else None)
        self.mav.robust_parsing = True

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> "FakeAutopilot":
        if self.record_path:
            self._record_f = open(self.record_path, "a", encoding="utf-8")
        for fn in (self._sim_loop, self._hb_loop, self._rx_loop):
            t = threading.Thread(target=fn, daemon=True, name=f"fake{self.sysid}-{fn.__name__}")
            t.start()
            self._threads.append(t)
        return self

    def stop(self) -> None:
        """Stop sending everything and shut down (link-loss simulation that does not come back)."""
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2.0)
        self._threads.clear()
        try:
            self._sock.close()
        except OSError:
            pass
        if self._record_f:
            self._record_f.close()
            self._record_f = None

    def pause(self) -> None:
        """Radio out of range: no output, incoming messages are not heard."""
        self._paused.set()

    def resume(self) -> None:
        self._paused.clear()

    def set_mode_external(self, mode: int) -> None:
        """Mode change the GCS did not command (pilot override / FC failsafe)."""
        with self._lock:
            self.state["mode"] = int(mode)

    def commands_of(self, cmd: int) -> list[tuple]:
        """Params of every received COMMAND_LONG with this command id (tests)."""
        with self._lock:
            return [p for _, c, p in self.commands if c == cmd]

    def modes_commanded(self) -> list[int]:
        """custom_mode of every DO_SET_MODE / SET_MODE received, in order (tests, live checks)."""
        with self._lock:
            out = []
            for r in self.received:
                if r["type"] == "COMMAND_LONG" and r.get("command") == mv.MAV_CMD_DO_SET_MODE:
                    out.append(int(r["param2"]))
                elif r["type"] == "SET_MODE":
                    out.append(int(r["custom_mode"]))
            return out

    # ------------------------------------------------------------------ helpers
    def _send(self, name: str, *args, **kw) -> None:
        if self._paused.is_set() or self._stop.is_set():
            return
        with self._send_lock:
            getattr(self.mav, name + "_send")(*args, **kw)

    def _ms(self) -> int:
        return int((time.monotonic() - self._boot) * 1000) & 0xFFFFFFFF

    def _log(self, *a) -> None:
        if self.verbose:
            print(f"FAKE{self.sysid}", *a, flush=True)

    def _record(self, msg) -> dict:
        d = msg.to_dict()
        d["type"] = d.pop("mavpackettype", msg.get_type())
        d["t"] = time.time()
        d["src"] = [msg.get_srcSystem(), msg.get_srcComponent()]
        with self._lock:
            self.received.append(d)
            if self._record_f:
                self._record_f.write(json.dumps(d, default=str) + "\n")
                self._record_f.flush()
        return d

    # param values in metres / m/s, whichever firmware naming is in use (caller holds _lock)
    def _p_m(self, new: str, old: str, default: float) -> float:
        if new in self.params:
            return self.params[new]
        if old in self.params:
            return self.params[old] / 100.0
        return default

    def _rtl_alt(self) -> float:
        return self._p_m("RTL_ALT_M", "RTL_ALT", 15.0)

    def _rtl_final(self) -> float:
        return self._p_m("RTL_ALT_FINAL_M", "RTL_ALT_FINAL", 0.0)

    def _wp_speed(self) -> float:
        return max(0.5, self._p_m("WP_SPD", "WPNAV_SPEED", 5.0))

    def _fence_poly(self) -> list[tuple[float, float]]:
        return [(it.x / 1e7, it.y / 1e7) for it in self.state["mission"][1]
                if it.command == mv.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION]

    # ------------------------------------------------------------------ output threads
    def _hb_loop(self) -> None:
        while not self._stop.is_set():
            self._send_heartbeat()
            if self._companion and not self._paused.is_set() and not self._stop.is_set():
                self._companion.heartbeat_send(mv.MAV_TYPE_ONBOARD_CONTROLLER, mv.MAV_AUTOPILOT_INVALID,
                                               0, 0, mv.MAV_STATE_ACTIVE)
            self._stop.wait(1.0)

    def _send_heartbeat(self) -> None:
        with self._lock:
            armed, mode = self.state["armed"], self.state["mode"]
        base = mv.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mv.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
        status = mv.MAV_STATE_ACTIVE if armed else mv.MAV_STATE_STANDBY
        self._send("heartbeat", mv.MAV_TYPE_QUADROTOR, mv.MAV_AUTOPILOT_ARDUPILOTMEGA, base, mode, status)

    def _sim_loop(self) -> None:
        dt_real = 0.2                                      # 5 Hz streams
        while not self._stop.wait(dt_real):
            self._step(dt_real * self.time_scale)
            with self._lock:
                out, self._outbox = self._outbox, []
            for name, args in out:
                self._send(name, *args)
            self._send_streams()

    # ------------------------------------------------------------------ simulation
    def _move_toward(self, s: dict, lat: float, lon: float, speed: float, dt: float) -> float:
        """Horizontal straight-line move; returns the remaining distance (m). Caller holds _lock."""
        k = M_PER_DEG * math.cos(math.radians(s["lat"]))
        dn, de = (lat - s["lat"]) * M_PER_DEG, (lon - s["lon"]) * k
        d = math.hypot(dn, de)
        step = speed * dt
        if d < 1e-6:
            return 0.0
        s["heading"] = math.degrees(math.atan2(de, dn)) % 360.0
        if d <= step:
            s["lat"], s["lon"] = lat, lon
            if dt > 0:
                s["vn"], s["ve"] = dn / dt, de / dt
            return 0.0
        s["lat"] += dn / d * step / M_PER_DEG
        s["lon"] += de / d * step / k
        s["vn"], s["ve"] = dn / d * speed, de / d * speed
        return d - step

    def _vertical_toward(self, s: dict, alt: float, dt: float, up: float = CLIMB_MPS, down: float = DESCENT_MPS
                         ) -> float:
        da = alt - s["alt"]
        if da > 0:
            step = min(da, up * dt)
            s["vd"] = -up if da > up * dt else 0.0
        else:
            step = max(da, -down * dt)
            s["vd"] = down if -da > down * dt else 0.0
        s["alt"] += step
        return abs(alt - s["alt"])

    def _land(self, s: dict, dt: float) -> None:
        s["alt"] = max(0.0, s["alt"] - LAND_MPS * dt)
        s["vd"] = LAND_MPS if s["alt"] > 0 else 0.0
        if s["alt"] <= 0.0:
            s["armed"] = False
            s["target_alt"] = 0.0

    def _step(self, dt: float) -> None:
        with self._lock:
            s = self.state
            self._sim_t += dt
            self._tick += 1
            s["vn"] = s["ve"] = s["vd"] = 0.0
            if s["mode"] != self._prev_mode:                # mode entry
                self._rtl_stage = "climb"
                self._rtl_wait = False
                if s["mode"] != MODE_AUTO:
                    self._auto_t = None
                self._prev_mode = s["mode"]
            if s["armed"] and s["mode"] == MODE_GUIDED and s["target_alt"] > s["alt"]:
                s["alt"] = min(s["target_alt"], s["alt"] + TAKEOFF_MPS * dt)
                s["vd"] = -TAKEOFF_MPS
            if s["armed"] and s["mode"] == MODE_AUTO:
                if self._auto_t is None:
                    self._auto_t = self._sim_t
                in_auto = self._sim_t - self._auto_t
                if self.override_after_s is not None and in_auto > self.override_after_s:
                    s["mode"], self._ov_t = MODE_LOITER, self._sim_t
                elif s["mission"][0]:
                    self._auto_step(s, dt)
                else:                                     # legacy: fly east at 3 m/s for 8 s then RTL
                    s["lon"] += 3.0 * dt / (M_PER_DEG * math.cos(math.radians(s["lat"])))
                    s["ve"], s["heading"] = 3.0, 90.0
                    if in_auto > 8.0:
                        s["mode"] = MODE_RTL
            if s["armed"] and s["mode"] == MODE_LOITER and self._ov_t is not None and self._sim_t - self._ov_t > 6.0:
                s["armed"], self._ov_t = False, None
            if s["armed"] and s["mode"] == MODE_RTL:
                self._rtl_step(s, dt)
            if s["armed"] and s["mode"] == MODE_LAND:
                self._land(s, dt)
            if s["armed"]:
                s["batt"] = max(0.0, s["batt"] - self.batt_drain * dt / 60.0)

    def _auto_step(self, s: dict, dt: float) -> None:
        items = s["mission"][0]
        if self._rtl_wait:                           # MISSION_CURRENT for the RTL item went out last tick
            s["mode"] = MODE_RTL
            return
        seq = max(1, s["mission_seq"])
        while seq < len(items) and items[seq].command not in NAV_CMDS:
            it = items[seq]
            if it.command == mv.MAV_CMD_DO_CHANGE_SPEED and it.param2 > 0:
                self._auto_speed = float(it.param2)
            seq += 1
        s["mission_seq"] = seq
        if seq >= len(items):
            return                                   # mission finished without RTL: hover in AUTO
        it = items[seq]
        if it.command == mv.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            self._rtl_wait = True
            return
        if it.command == mv.MAV_CMD_NAV_LAND:
            s["mode"] = MODE_LAND
            return
        speed = self._auto_speed or self._wp_speed()
        if it.command == mv.MAV_CMD_NAV_TAKEOFF:
            rem_h, tgt_alt = 0.0, float(it.z)
        else:
            rem_h = self._move_toward(s, it.x / 1e7, it.y / 1e7, speed, dt)
            tgt_alt = float(it.z)
        rem_v = self._vertical_toward(s, tgt_alt, dt)
        if rem_h < 1.0 and rem_v < 0.5:
            self._outbox.append(("mission_item_reached", (seq,)))
            s["mission_seq"] = seq + 1

    def _rtl_step(self, s: dict, dt: float) -> None:
        rtl, final = self._rtl_alt(), self._rtl_final()
        if self._rtl_stage == "climb":
            if s["alt"] < rtl - 0.1:
                self._vertical_toward(s, rtl, dt)
                return
            self._rtl_stage = "return"
        if self._rtl_stage == "return":
            if self._move_toward(s, s["home"][0], s["home"][1], self._wp_speed(), dt) > 0.3:
                return
            self._rtl_stage = "final"
        if final <= 0.0 or self.rc_failsafe:          # ArduCopter: radio failsafe makes RTL land
            self._land(s, dt)
        else:
            self._vertical_toward(s, final, dt)

    def _send_streams(self) -> None:
        with self._lock:
            s = dict(self.state)
            n_items = len(s["mission"][0])
            servo = list(self.servo)
            rc_bad = self.rc_failsafe
        ms = self._ms()
        lat, lon = int(round(s["lat"] * 1e7)), int(round(s["lon"] * 1e7))
        hdg = int(s["heading"] * 100) % 36000
        self._send("attitude", ms, 0.0, 0.0, math.radians(s["heading"]), 0.0, 0.0, 0.0)
        self._send("global_position_int", ms, lat, lon, int((HOME_ALT_MSL_M + s["alt"]) * 1000), int(s["alt"] * 1000),
                   int(s["vn"] * 100), int(s["ve"] * 100), int(s["vd"] * 100), hdg)
        self._send("gps_raw_int", ms * 1000, 3, lat, lon, int((HOME_ALT_MSL_M + s["alt"]) * 1000), 80, 100,
                   int(math.hypot(s["vn"], s["ve"]) * 100), hdg, 14)
        volt = int((14.0 + 2.8 * s["batt"] / 100.0) * 1000)
        health = SENSORS & ~RC_RECEIVER_BIT if rc_bad else SENSORS
        self._send("sys_status", SENSORS, SENSORS, health, 500, volt, 1200 if s["armed"] else 50,
                   int(s["batt"]), 0, 0, 0, 0, 0, 0)
        self._send("vfr_hud", 0.0, math.hypot(s["vn"], s["ve"]), int(s["heading"]) % 360, 40 if s["armed"] else 0,
                   s["alt"], -s["vd"])
        if not s["armed"]:
            landed = mv.MAV_LANDED_STATE_ON_GROUND
        else:
            landed = mv.MAV_LANDED_STATE_IN_AIR if s["alt"] > 0.3 else mv.MAV_LANDED_STATE_ON_GROUND
        self._send("extended_sys_state", mv.MAV_VTOL_STATE_UNDEFINED, landed)
        self._send("mission_current", int(s["mission_seq"]), n_items)
        if self._tick % 2 == 0:                                      # 2.5 Hz
            self._send("servo_output_raw", ms * 1000, 0, *servo)

    def _send_home(self) -> None:
        h = self.home
        self._send("home_position", int(round(h[0] * 1e7)), int(round(h[1] * 1e7)), int(HOME_ALT_MSL_M * 1000),
                   0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)

    def _send_version(self) -> None:
        major, minor, patch = FW_VERSIONS[self.fw]
        ver = (major << 24) | (minor << 16) | (patch << 8) | 255     # 255 = FIRMWARE_VERSION_TYPE_OFFICIAL
        self._send("autopilot_version", 0, ver, 0, 0, 0, [0] * 8, [0] * 8, [0] * 8, 0, 0, self.sysid)

    def _send_param(self, name: str, value: float) -> None:
        with self._lock:
            names = sorted(self.params)
        idx = names.index(name) if name in names else 65535
        self._send("param_value", name.encode(), value, mv.MAV_PARAM_TYPE_REAL32, len(names), idx)

    # ------------------------------------------------------------------ input
    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                data, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.05)
                continue
            if self._paused.is_set():
                continue
            try:
                msgs = self.mav.parse_buffer(data) or []
            except Exception:                       # malformed datagram: ignore like a real FC
                continue
            for msg in msgs:
                if msg.get_type() == "BAD_DATA":
                    continue
                tgt = getattr(msg, "target_system", 0)
                if tgt not in (0, self.sysid):       # addressed to another vehicle sharing the GCS port
                    continue
                self._record(msg)
                try:
                    self._handle(msg)
                except Exception as e:              # a fake must never die on odd input
                    self._log("handler error", e)

    def _handle(self, msg) -> None:
        k = msg.get_type()
        src_s, src_c = msg.get_srcSystem(), msg.get_srcComponent()
        if k == "COMMAND_LONG":
            self._command(msg, src_s, src_c)
        elif k == "SET_MODE":
            with self._lock:
                self.state["mode"] = int(msg.custom_mode)
        elif k == "PARAM_REQUEST_READ":
            self._param_read(msg, src_s, src_c)
        elif k == "PARAM_SET":
            pid = _text(msg.param_id)
            with self._lock:
                known = pid in self.params
                if known:
                    self.params[pid] = float(msg.param_value)
            if known:
                self._send_param(pid, float(msg.param_value))
            else:      # legacy echo (main_demo.py rehearsal); a real FC ignores unknown names
                self._send("param_value", pid.encode(), msg.param_value, mv.MAV_PARAM_TYPE_REAL32, 1, 0)
        elif k == "MISSION_SET_CURRENT":
            with self._lock:
                self.state["mission_seq"] = int(msg.seq)
                n = len(self.state["mission"][0])
            self._send("mission_current", int(msg.seq), n)
        elif k == "MISSION_COUNT":
            t = msg.mission_type
            self._pending[t] = (msg.count, [])
            if msg.count:
                self._send("mission_request_int", src_s, src_c, 0, t)
            else:
                with self._lock:
                    self.state["mission"][t] = []
                self._send("mission_ack", src_s, src_c, 0, t)
        elif k == "MISSION_ITEM_INT":
            t = msg.mission_type
            if t not in self._pending:
                return
            cnt, items = self._pending[t]
            if msg.seq != len(items):                # duplicate/out of order: re-request the one we need
                self._send("mission_request_int", src_s, src_c, len(items), t)
                return
            items.append(msg)
            if len(items) < cnt:
                self._send("mission_request_int", src_s, src_c, len(items), t)
            else:
                with self._lock:
                    self.state["mission"][t] = items
                    if t == 0:
                        self.state["mission_seq"] = 0
                del self._pending[t]
                self._send("mission_ack", src_s, src_c, 0, t)
                self._log("stored", len(items), "items of type", t)
        elif k == "MISSION_CLEAR_ALL":
            with self._lock:
                self.state["mission"][msg.mission_type] = []
            self._send("mission_ack", src_s, src_c, 0, msg.mission_type)
        elif k == "MISSION_REQUEST_LIST":
            with self._lock:
                n = len(self.state["mission"].get(msg.mission_type, []))
            self._send("mission_count", src_s, src_c, n, msg.mission_type)

    def _param_read(self, msg, src_s: int, src_c: int) -> None:
        name = _text(msg.param_id)
        with self._lock:
            if name == "" and msg.param_index >= 0:
                names = sorted(self.params)
                name = names[msg.param_index] if msg.param_index < len(names) else ""
            if self.drop_param_replies > 0:          # lossy radio: the reply never arrives
                self.drop_param_replies -= 1
                return
            value = self.params.get(name)
        if value is not None:
            self._send_param(name, value)
        elif self.fw != "4.6":                       # 4.7+: PARAM_ERROR; 4.6 stays silent
            self._send("param_error", src_s, src_c, name.encode(), -1, mv.MAV_PARAM_ERROR_DOES_NOT_EXIST)

    def _command(self, msg, src_s: int, src_c: int) -> None:
        c = int(msg.command)
        p = (msg.param1, msg.param2, msg.param3, msg.param4, msg.param5, msg.param6, msg.param7)
        with self._lock:
            self.commands.append((time.time(), c, p))
        self._log("cmd", c, p)
        result = mv.MAV_RESULT_ACCEPTED
        after = None
        with self._lock:
            s = self.state
            if c == mv.MAV_CMD_DO_SET_MODE:
                s["mode"] = int(p[1])
            elif c == mv.MAV_CMD_COMPONENT_ARM_DISARM:
                if p[0] == 1:
                    fence = self._fence_poly()
                    if fence and not _point_in_poly(s["lat"], s["lon"], fence):
                        result = mv.MAV_RESULT_FAILED                 # PreArm: outside fence
                    else:
                        s["armed"] = True
                elif s["alt"] < 0.5 or int(p[1]) == 21196:
                    s["armed"] = False
                    s["target_alt"] = 0.0
                else:
                    result = mv.MAV_RESULT_FAILED                     # refuse to disarm in the air
            elif c == mv.MAV_CMD_NAV_TAKEOFF:
                if s["armed"] and s["mode"] == MODE_GUIDED:
                    s["target_alt"] = float(p[6])
                else:
                    result = mv.MAV_RESULT_FAILED
            elif c == mv.MAV_CMD_DO_SET_SERVO:
                ch, pwm = int(p[0]), int(p[1])
                self.servo_log.append((time.time(), ch, pwm))
                if 1 <= ch <= 16:
                    self.servo[ch - 1] = pwm
            elif c == mv.MAV_CMD_DO_SET_MISSION_CURRENT:
                s["mission_seq"] = int(p[0])
                after = ("mission_current", int(p[0]), len(s["mission"][0]))
            elif c == mv.MAV_CMD_DO_CHANGE_SPEED:
                if p[1] > 0:
                    self._auto_speed = float(p[1])
            elif c == mv.MAV_CMD_REQUEST_MESSAGE:
                after = int(p[0])
        self._send("command_ack", c, result, 0, 0, src_s, src_c)
        if after == mv.MAVLINK_MSG_ID_HOME_POSITION:
            self._send_home()
        elif after == mv.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            self._send_version()
        elif isinstance(after, tuple):
            self._send(after[0], *after[1:])


# ---------------------------------------------------------------------------------------------- CLI
def _latlon(text: str) -> tuple[float, float]:
    try:
        lat, lon = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("expected LAT,LON")
    return lat, lon


def _param_kv(text: str) -> tuple[str, float]:
    name, sep, value = text.partition("=")
    try:
        if not sep or not name:
            raise ValueError
        return name.strip().upper(), float(value)
    except ValueError:
        raise argparse.ArgumentTypeError("expected NAME=VALUE")


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Protocol-only ArduCopter stand-in (not a simulator)")
    ap.add_argument("--sysid", type=int, default=1, help="SYSID_THISMAV of this fake (default 1)")
    ap.add_argument("--port", type=int, default=14560, help="UDP port the GCS listens on (udpin)")
    ap.add_argument("--host", default="127.0.0.1", help="GCS host (default 127.0.0.1)")
    ap.add_argument("--home", type=_latlon, default=(-35.363261, 149.165230),
                    help="home LAT,LON (write --home=-35.36,149.16 when LAT is negative)")
    ap.add_argument("--fw", choices=sorted(FW_VERSIONS), default="4.6", help="firmware family to imitate")
    ap.add_argument("--fake-companion-id", type=int, help="local test heartbeat component ID (2..255)")
    ap.add_argument("--companion-port", type=int, default=None, help="companion forwarding port (G4)")
    ap.add_argument("--time-scale", type=float, default=1.0, help="simulated seconds per real second")
    ap.add_argument("--batt-drain", type=float, default=2.0, help="battery %% per minute while armed")
    ap.add_argument("--record", default=None, help="append every received message to this JSONL file")
    ap.add_argument("--override-after", type=float, default=None, metavar="S",
                    help="simulate a pilot override (LOITER) S seconds after AUTO starts")
    ap.add_argument("--param", type=_param_kv, action="append", default=[], metavar="NAME=VALUE",
                    help="override or add a parameter (repeatable)")
    ap.add_argument("--drop-param-replies", type=int, default=0, metavar="N",
                    help="drop the first N replies to PARAM_REQUEST_READ (lossy link)")
    ap.add_argument("--rc-failsafe", action="store_true", help="report the RC receiver present but unhealthy")
    ap.add_argument("--quiet", action="store_true", help="do not print received commands")
    a = ap.parse_args(argv)
    if not 1 <= a.sysid <= 254:
        ap.error("--sysid must be 1..254")
    if not 1 <= a.port <= 65535:
        ap.error("--port must be 1..65535")
    if a.drop_param_replies < 0:
        ap.error("--drop-param-replies must be >= 0")
    return a


def main(argv=None) -> None:
    a = parse_args(argv)
    fake = FakeAutopilot(a.sysid, a.port, host=a.host, home=a.home, fw=a.fw, companion_port=a.companion_port,
                         fake_companion_id=a.fake_companion_id, time_scale=a.time_scale,
                         batt_drain_pct_per_min=a.batt_drain, record=a.record,
                         override_after_s=a.override_after, verbose=not a.quiet, params=dict(a.param),
                         drop_param_replies=a.drop_param_replies, rc_failsafe=a.rc_failsafe)
    fake.start()
    if a.fake_companion_id is not None:
        print(f"SIMULATED companion heartbeat: sysid {a.sysid}, component {a.fake_companion_id}", flush=True)
    print(f"FAKE autopilot sysid {a.sysid} -> udp {a.host}:{a.port} (fw {a.fw}); Ctrl+C to stop", flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        fake.stop()


if __name__ == "__main__":
    main()
