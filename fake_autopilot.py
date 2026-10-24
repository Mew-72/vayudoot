"""Fake ArduCopter: just enough MAVLink to rehearse the GCS (and main_demo.py) on a laptop WITHOUT SITL.

NOT a flight simulator. Positions follow a trivial model (climb in GUIDED after NAV_TAKEOFF, AUTO flies
east for 8 s then RTL descends in place). Use ArduPilot SITL for the proper rehearsal (tools/sitl_fleet.sh).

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
MODE_GUIDED, MODE_AUTO, MODE_LOITER, MODE_RTL, MODE_STABILIZE = 4, 3, 5, 6, 0
RC_RECEIVER_BIT = 65536            # MAV_SYS_STATUS_SENSOR_RC_RECEIVER
SENSORS = RC_RECEIVER_BIT | 0x2F   # gyro, accel, mag, abs pressure, gps + rc receiver
FW_VERSIONS = {"4.6": (4, 6, 2), "4.7": (4, 7, 1)}
HOME_ALT_MSL_M = 584.0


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
                 companion_port: int | None = None, time_scale: float = 1.0,
                 batt_drain_pct_per_min: float = 2.0, record: str | None = None,
                 override_after_s: float | None = None, verbose: bool = False):
        if fw not in FW_VERSIONS:
            raise ValueError(f"fw must be one of {sorted(FW_VERSIONS)}")
        self.sysid, self.port, self.host = sysid, port, host
        self.home = (float(home[0]), float(home[1]))
        self.fw = fw
        self.companion_port = companion_port     # companion forwarding is added in G4; accepted now
        self.time_scale = float(time_scale)
        self.batt_drain = float(batt_drain_pct_per_min)
        self.override_after_s = override_after_s
        self.verbose = verbose
        self.record_path = record

        self.received: list[dict] = []
        self.servo_log: list[tuple[float, int, int]] = []
        self.commands: list[tuple[float, int, tuple]] = []
        self.state = {"mode": MODE_STABILIZE, "armed": False, "lat": self.home[0], "lon": self.home[1],
                      "alt": 0.0, "target_alt": 0.0, "batt": 95.0, "home": self.home,
                      "mission": {0: [], 1: []}, "vn": 0.0, "ve": 0.0, "vd": 0.0, "heading": 0.0}
        self._lock = threading.Lock()          # received / commands / servo_log / state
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

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):           # Windows: ICMP port-unreachable must not kill recv
            self._sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        self._sock.bind(("", 0))
        self._sock.settimeout(0.2)
        self.mav = mavlink2.MAVLink(_UdpWriter(self._sock, (host, port)), srcSystem=sysid, srcComponent=1)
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

    # ------------------------------------------------------------------ output threads
    def _hb_loop(self) -> None:
        while not self._stop.is_set():
            self._send_heartbeat()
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
            self._send_streams()

    def _step(self, dt: float) -> None:
        with self._lock:
            s = self.state
            self._sim_t += dt
            s["vn"] = s["ve"] = s["vd"] = 0.0
            if s["armed"] and s["mode"] == MODE_GUIDED and s["target_alt"] > s["alt"]:
                s["alt"] = min(s["target_alt"], s["alt"] + 2.0 * dt)
                s["vd"] = -2.0
            if s["armed"] and s["mode"] == MODE_AUTO:       # fly east at 3 m/s for 8 s then RTL
                if self._auto_t is None:
                    self._auto_t = self._sim_t
                s["lon"] += 3.0 * dt / (111320 * math.cos(math.radians(s["lat"])))
                s["ve"], s["heading"] = 3.0, 90.0
                in_auto = self._sim_t - self._auto_t
                if self.override_after_s is not None and in_auto > self.override_after_s:
                    s["mode"], self._ov_t = MODE_LOITER, self._sim_t
                elif in_auto > 8.0:
                    s["mode"] = MODE_RTL
            else:
                self._auto_t = None
            if s["armed"] and s["mode"] == MODE_LOITER and self._ov_t is not None and self._sim_t - self._ov_t > 6.0:
                s["armed"], self._ov_t = False, None
            if s["armed"] and s["mode"] == MODE_RTL:
                s["alt"] = max(0.0, s["alt"] - 3.0 * dt)
                s["vd"] = 3.0 if s["alt"] > 0 else 0.0
                if s["alt"] <= 0:
                    s["armed"] = False
            if s["armed"]:
                s["batt"] = max(0.0, s["batt"] - self.batt_drain * dt / 60.0)

    def _send_streams(self) -> None:
        with self._lock:
            s = dict(self.state)
        ms = self._ms()
        lat, lon = int(round(s["lat"] * 1e7)), int(round(s["lon"] * 1e7))
        hdg = int(s["heading"] * 100) % 36000
        self._send("attitude", ms, 0.0, 0.0, math.radians(s["heading"]), 0.0, 0.0, 0.0)
        self._send("global_position_int", ms, lat, lon, int((HOME_ALT_MSL_M + s["alt"]) * 1000), int(s["alt"] * 1000),
                   int(s["vn"] * 100), int(s["ve"] * 100), int(s["vd"] * 100), hdg)
        self._send("gps_raw_int", ms * 1000, 3, lat, lon, int((HOME_ALT_MSL_M + s["alt"]) * 1000), 80, 100,
                   int(math.hypot(s["vn"], s["ve"]) * 100), hdg, 14)
        volt = int((14.0 + 2.8 * s["batt"] / 100.0) * 1000)
        self._send("sys_status", SENSORS, SENSORS, SENSORS, 500, volt, 1200 if s["armed"] else 50,
                   int(s["batt"]), 0, 0, 0, 0, 0, 0)
        self._send("vfr_hud", 0.0, math.hypot(s["vn"], s["ve"]), int(s["heading"]) % 360, 40 if s["armed"] else 0,
                   s["alt"], -s["vd"])
        if not s["armed"]:
            landed = mv.MAV_LANDED_STATE_ON_GROUND
        else:
            landed = mv.MAV_LANDED_STATE_IN_AIR if s["alt"] > 0.3 else mv.MAV_LANDED_STATE_ON_GROUND
        self._send("extended_sys_state", mv.MAV_VTOL_STATE_UNDEFINED, landed)

    def _send_home(self) -> None:
        h = self.home
        self._send("home_position", int(round(h[0] * 1e7)), int(round(h[1] * 1e7)), int(HOME_ALT_MSL_M * 1000),
                   0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)

    def _send_version(self) -> None:
        major, minor, patch = FW_VERSIONS[self.fw]
        ver = (major << 24) | (minor << 16) | (patch << 8) | 255     # 255 = FIRMWARE_VERSION_TYPE_OFFICIAL
        self._send("autopilot_version", 0, ver, 0, 0, 0, [0] * 8, [0] * 8, [0] * 8, 0, 0, self.sysid)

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
        elif k == "PARAM_SET":
            pid = msg.param_id if isinstance(msg.param_id, str) else bytes(msg.param_id).decode(errors="ignore")
            self._send("param_value", pid.rstrip("\x00").encode(), msg.param_value, mv.MAV_PARAM_TYPE_REAL32, 1, 0)
        elif k == "MISSION_SET_CURRENT":
            self._send("mission_current", int(msg.seq))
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
                s["armed"] = p[0] == 1
            elif c == mv.MAV_CMD_NAV_TAKEOFF:
                s["target_alt"] = float(p[6])
            elif c == mv.MAV_CMD_DO_SET_SERVO:
                self.servo_log.append((time.time(), int(p[0]), int(p[1])))
            elif c == mv.MAV_CMD_REQUEST_MESSAGE:
                after = int(p[0])
        self._send("command_ack", c, result, 0, 0, src_s, src_c)
        if after == mv.MAVLINK_MSG_ID_HOME_POSITION:
            self._send_home()
        elif after == mv.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            self._send_version()


# ---------------------------------------------------------------------------------------------- CLI
def _latlon(text: str) -> tuple[float, float]:
    try:
        lat, lon = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("expected LAT,LON")
    return lat, lon


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Protocol-only ArduCopter stand-in (not a simulator)")
    ap.add_argument("--sysid", type=int, default=1, help="SYSID_THISMAV of this fake (default 1)")
    ap.add_argument("--port", type=int, default=14560, help="UDP port the GCS listens on (udpin)")
    ap.add_argument("--host", default="127.0.0.1", help="GCS host (default 127.0.0.1)")
    ap.add_argument("--home", type=_latlon, default=(-35.363261, 149.165230),
                    help="home LAT,LON (write --home=-35.36,149.16 when LAT is negative)")
    ap.add_argument("--fw", choices=sorted(FW_VERSIONS), default="4.6", help="firmware family to imitate")
    ap.add_argument("--companion-port", type=int, default=None, help="companion forwarding port (G4)")
    ap.add_argument("--time-scale", type=float, default=1.0, help="simulated seconds per real second")
    ap.add_argument("--batt-drain", type=float, default=2.0, help="battery %% per minute while armed")
    ap.add_argument("--record", default=None, help="append every received message to this JSONL file")
    ap.add_argument("--override-after", type=float, default=None, metavar="S",
                    help="simulate a pilot override (LOITER) S seconds after AUTO starts")
    ap.add_argument("--quiet", action="store_true", help="do not print received commands")
    a = ap.parse_args(argv)
    if not 1 <= a.sysid <= 254:
        ap.error("--sysid must be 1..254")
    if not 1 <= a.port <= 65535:
        ap.error("--port must be 1..65535")
    return a


def main(argv=None) -> None:
    a = parse_args(argv)
    fake = FakeAutopilot(a.sysid, a.port, host=a.host, home=a.home, fw=a.fw, companion_port=a.companion_port,
                         time_scale=a.time_scale, batt_drain_pct_per_min=a.batt_drain, record=a.record,
                         override_after_s=a.override_after, verbose=not a.quiet)
    fake.start()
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
