"""VehicleLink: one MAVLink connection (radio COM port, SITL tcp, or fake udpin) to one drone.

Generalises fc.py for the multi-vehicle GCS (design section 6):
- GCS identity sysid 255 / compid 190 (MAV_COMP_ID_MISSIONPLANNER) with a 1 Hz MAV_TYPE_GCS heartbeat, so the
  FC's FS_GCS link-loss failsafe works.
- Expected-sysid check with an identity lock (review fix #8): before the first autopilot heartbeat with
  sysid == cfg.sysid, a heartbeat from another autopilot sysid is SYSID_MISMATCH (fatal; nothing is ever sent
  to that port). After the lock, foreign autopilot heartbeats are dropped and counted (foreign_hb_count); the
  link stays OK and commandable.
- Link age / status (OK, STALE, LOST), PORT_ERROR with reopen every 3 s, HOME_POSITION, AUTOPILOT_VERSION,
  companion heartbeat (sysid, companion_compid), RC receiver health.
- Waiter-based request/response so concurrent RPCs never steal each other's replies.

Lock order (review fix #11): ``_rpc_lock`` -> ``_send_lock``; ``_state_lock`` is a leaf (never held while taking
another lock); listeners and waiters are invoked after ``_state_lock`` is released; the board lock is never
taken while any VehicleLink lock is held. The heartbeat thread takes only ``_send_lock``, so heartbeats never
stall behind an RPC.

RPCs never raise on link problems: they return False / None / CommandResult(accepted=False).
"""
from __future__ import annotations

import collections
import logging
import math
import queue
import socket
import threading
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Callable, Sequence

import os
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

log = logging.getLogger("gcs.vehicle")
mav = mavutil.mavlink

COPTER_MODES = {"STABILIZE": 0, "ACRO": 1, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5,
                "RTL": 6, "CIRCLE": 7, "LAND": 9, "DRIFT": 11, "SPORT": 13, "FLIP": 14,
                "AUTOTUNE": 15, "POSHOLD": 16, "BRAKE": 17, "THROW": 18, "GUIDED_NOGPS": 20,
                "SMART_RTL": 21}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}
LANDED_STATES = {0: "undefined", 1: "on_ground", 2: "in_air", 3: "takeoff", 4: "landing"}
RC_RECEIVER_BIT = 65536            # MAV_SYS_STATUS_SENSOR_RC_RECEIVER
PORT_RETRY_S = 3.0
FOREIGN_WARN_EVERY_S = 10.0
HOME_REREQUEST_AFTER_ARM_S = 2.0
PROBE_PARAM = "RSW_PROBE_X"

# SET_MESSAGE_INTERVAL requested on first heartbeat and after every recovery (msg id, Hz)
STREAMS = [(mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5.0), (mav.MAVLINK_MSG_ID_ATTITUDE, 4.0),
           (mav.MAVLINK_MSG_ID_GPS_RAW_INT, 2.0), (mav.MAVLINK_MSG_ID_SYS_STATUS, 1.0),
           (mav.MAVLINK_MSG_ID_VFR_HUD, 2.0), (mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 1.0),
           (mav.MAVLINK_MSG_ID_MISSION_CURRENT, 1.0)]
DELIVERY_STREAMS = [(mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 2.0)]
TAIL_STREAMS = [(mav.MAVLINK_MSG_ID_HOME_POSITION, 0.5)]
GOTO_TYPEMASK = (mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE
                 | mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE
                 | mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                 | mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)


class LinkStatus(str, Enum):
    CONNECTING = "connecting"
    OK = "ok"
    STALE = "stale"
    LOST = "lost"
    SYSID_MISMATCH = "sysid_mismatch"
    PORT_ERROR = "port_error"


@dataclass(frozen=True)
class VehicleState:
    drone_id: str
    role: str
    sysid: int
    link_status: LinkStatus = LinkStatus.CONNECTING
    link_age_s: float | None = None          # since last autopilot HEARTBEAT; None = never
    sysid_seen: int | None = None            # autopilot sysid seen on this port (mismatch diagnostics)
    lat: float | None = None
    lon: float | None = None
    alt_rel_m: float = 0.0
    alt_msl_m: float | None = None
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    heading_deg: float = 0.0
    groundspeed_mps: float = 0.0
    pos_age_s: float | None = None
    mode: str = "UNKNOWN"
    custom_mode: int | None = None
    armed: bool = False
    landed_state: str = "undefined"
    batt_pct: int = -1
    batt_v: float = -1.0
    gps_fix: int = 0
    sats: int = 0
    hdop: float = 99.0
    home: tuple[float, float, float] | None = None
    mission_seq: int | None = None
    mission_reached: int | None = None
    servo_pwm: tuple[int, ...] = (0,) * 16
    fw_version: str | None = None
    companion_age_s: float | None = None
    companion_status: int | None = None
    rc_present: bool | None = None
    rc_healthy: bool | None = None
    statustext: tuple[str, ...] = ()
    t: float = 0.0
    foreign_hb_count: int = 0
    gps_age_s: float | None = None
    status_age_s: float | None = None


@dataclass(frozen=True)
class CommandResult:
    accepted: bool
    result: int | None
    detail: str = ""


@dataclass(frozen=True)
class ParamRead:
    status: str               # "ok" | "absent" | "timeout"
    value: float | None
    detail: str = ""


@dataclass
class _Waiter:
    types: frozenset
    pred: Callable[[Any], bool] | None
    q: queue.Queue = field(default_factory=queue.Queue)


def _text(v) -> str:
    if isinstance(v, str):
        return v.rstrip("\x00")
    return bytes(v).decode(errors="ignore").rstrip("\x00")


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _fw_string(ver: int) -> str:
    return f"{(ver >> 24) & 0xFF}.{(ver >> 16) & 0xFF}.{(ver >> 8) & 0xFF}"


def _disable_udp_connreset(m) -> None:
    """Windows reports ICMP port-unreachable as WSAECONNRESET on the next recv of a UDP socket, which
    would look like a port error whenever a fake/SITL instance stops. Switch that behaviour off."""
    sock = getattr(m, "port", None)
    if isinstance(sock, socket.socket) and sock.type == socket.SOCK_DGRAM and hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass


class VehicleLink:
    def __init__(self, cfg, *, gcs_sysid: int = 255, gcs_compid: int = 190, stale_s: float = 3.0,
                 lost_s: float = 10.0, clock: Callable[[], float] = time.monotonic,
                 connect: Callable[..., Any] = mavutil.mavlink_connection):
        self.cfg = cfg
        self.gcs_sysid, self.gcs_compid = gcs_sysid, gcs_compid
        self.stale_s, self.lost_s = float(stale_s), float(max(lost_s, stale_s))
        self._clock = clock
        self._connect = connect
        self.param_error_capable: bool | None = None

        self._rpc_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._m = None
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._waiters: list[_Waiter] = []
        self._listeners: dict[str, list[Callable[[Any, float], None]]] = collections.defaultdict(list)
        self._connected_evt = threading.Event()

        # state (guarded by _state_lock)
        self._locked = False                 # identity lock: saw a heartbeat from cfg.sysid
        self._mismatch = False
        self._port_error: str | None = None
        self._sysid_seen: int | None = None
        self._last_hb: float | None = None
        self._last_status = LinkStatus.CONNECTING
        self._foreign = 0
        self._foreign_warn_t = -1e9
        self._dropped = 0
        self._custom_mode: int | None = None
        self._armed = False
        self._landed = "undefined"
        self._pos = collections.deque(maxlen=400)   # (t, lat, lon, rel_alt_m)
        self._att = collections.deque(maxlen=900)   # (t, roll, pitch, yaw)
        self._gpi: dict = {}
        self._gps_t = self._status_t = None
        self._gps = (0, 0, 99.0)
        self._batt = (-1, -1.0)
        self._rc: tuple[bool | None, bool | None] = (None, None)
        self._groundspeed = 0.0
        self._heading = 0.0
        self._home: tuple[float, float, float] | None = None
        self._mission_seq: int | None = None
        self._mission_reached: int | None = None
        self._servo = [0] * 16
        self._fw: str | None = None
        self._companion_t: float | None = None
        self._companion_status: int | None = None
        self._statustext: collections.deque = collections.deque(maxlen=10)

    # ================================================================== lifecycle
    def start(self) -> None:
        """Non-blocking: spawns reader + heartbeat threads; the reader (re)opens the port."""
        for fn, name in ((self._reader, "reader"), (self._heartbeat_loop, "hb")):
            t = threading.Thread(target=fn, daemon=True, name=f"{self.cfg.id}-{name}")
            t.start()
            self._threads.append(t)

    def wait_connected(self, timeout: float) -> bool:
        """True once the identity is locked (a heartbeat from the expected sysid arrived)."""
        return self._connected_evt.wait(timeout)

    def close(self) -> None:
        self._stop.set()
        for t in self._threads:
            if t is not threading.current_thread():
                t.join(timeout=2.0)
        self._threads.clear()
        self._close_port()

    def set_lost_threshold(self, seconds: float) -> None:
        with self._state_lock:
            self.lost_s = max(float(seconds), self.stale_s)

    def add_listener(self, msg_type: str, fn: Callable[[Any, float], None]) -> None:
        """fn(msg, t_mono) runs on the reader thread for messages from the autopilot or the companion."""
        with self._state_lock:
            self._listeners[msg_type].append(fn)

    # ================================================================== port handling
    def _open(self) -> bool:
        try:
            m = self._connect(self.cfg.connection, baud=self.cfg.baud, source_system=self.gcs_sysid,
                              source_component=self.gcs_compid, autoreconnect=True)
        except Exception as e:          # SerialException is an OSError; ImportError if pyserial is missing
            self._set_port_error(e)
            return False
        _disable_udp_connreset(m)
        with self._send_lock:
            self._m = m
        with self._state_lock:
            was = self._port_error
            self._port_error = None
        if was:
            log.info("%s: port %s reopened", self.cfg.id, self.cfg.connection)
        return True

    def _close_port(self) -> None:
        with self._send_lock:
            m, self._m = self._m, None
        if m is not None:
            try:
                m.close()
            except Exception:
                pass

    def _set_port_error(self, e: Exception) -> None:
        msg = f"{type(e).__name__}: {e} (port busy? another program such as Mission Planner may hold " \
              f"{self.cfg.connection}; is the radio plugged in?)"
        with self._state_lock:
            first = self._port_error is None
            self._port_error = msg
        if first:
            log.warning("%s: cannot use %s: %s", self.cfg.id, self.cfg.connection, msg)

    # ================================================================== threads
    def _reader(self) -> None:
        while not self._stop.is_set():
            if self._m is None and not self._open():
                self._stop.wait(PORT_RETRY_S)
                continue
            m = self._m
            try:
                msg = m.recv_match(blocking=True, timeout=0.5)
            except ConnectionResetError:          # UDP peer gone (Windows ICMP); not a port fault
                continue
            except Exception as e:                # SerialException / OSError: USB unplugged etc.
                if self._stop.is_set():
                    return
                self._set_port_error(e)
                self._close_port()
                self._stop.wait(PORT_RETRY_S)
                continue
            now = self._clock()
            if msg is not None:
                self._handle(msg, now)
            self._update_status(now)

    def _heartbeat_loop(self) -> None:
        while not self._stop.is_set():
            with self._send_lock:
                m = self._m
                if m is not None:
                    try:
                        m.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
                    except Exception:
                        pass
            self._stop.wait(1.0)

    def _spawn(self, fn, *args) -> None:
        threading.Thread(target=fn, args=args, daemon=True, name=f"{self.cfg.id}-helper").start()

    # ================================================================== status
    def _status_locked(self, now: float) -> LinkStatus:
        if self._mismatch:
            return LinkStatus.SYSID_MISMATCH
        if self._port_error is not None:
            return LinkStatus.PORT_ERROR
        if self._last_hb is None:
            return LinkStatus.CONNECTING
        age = now - self._last_hb
        if age <= self.stale_s:
            return LinkStatus.OK
        if age <= self.lost_s:
            return LinkStatus.STALE
        return LinkStatus.LOST

    def _update_status(self, now: float) -> LinkStatus:
        with self._state_lock:
            st = self._status_locked(now)
            prev, self._last_status = self._last_status, st
        if st != prev:
            if st in (LinkStatus.STALE, LinkStatus.LOST):
                log.warning("%s: link %s (no heartbeat for %.1f s)", self.cfg.id, st.value,
                            now - (self._last_hb or now))
            else:
                log.info("%s: link %s -> %s", self.cfg.id, prev.value, st.value)
        return st

    # ================================================================== message handling
    def _handle(self, msg, now: float) -> None:
        k = msg.get_type()
        if k == "BAD_DATA":
            return
        src_s, src_c = msg.get_srcSystem(), msg.get_srcComponent()
        cfg = self.cfg
        if k == "HEARTBEAT" and msg.autopilot != mav.MAV_AUTOPILOT_INVALID and msg.type != mav.MAV_TYPE_GCS \
                and src_c == cfg.compid:
            if not self._vehicle_heartbeat(msg, src_s, now):
                return
        elif src_s != cfg.sysid:
            with self._state_lock:
                self._dropped += 1
            return
        elif src_c == cfg.companion_compid:
            if k == "HEARTBEAT":
                with self._state_lock:
                    self._companion_t, self._companion_status = now, int(msg.system_status)
            self._notify(msg, now, waiters=False)
            return
        elif src_c != cfg.compid:
            return
        else:
            self._autopilot_msg(k, msg, now)
        self._notify(msg, now, waiters=True)

    def _vehicle_heartbeat(self, msg, src_s: int, now: float) -> bool:
        """Returns True if the heartbeat is our vehicle's (and was applied)."""
        setup = arm_edge = False
        note = None                       # ("foreign", count) | ("mismatch",) logged after releasing the lock
        with self._state_lock:
            if src_s != self.cfg.sysid:
                if self._locked:          # after lock: drop + count, link stays OK and commandable
                    self._foreign += 1
                    if now - self._foreign_warn_t >= FOREIGN_WARN_EVERY_S:
                        self._foreign_warn_t = now
                        note = ("foreign", self._foreign)
                else:                     # before lock: wrong drone on this radio, fatal until restart
                    if not self._mismatch:
                        note = ("mismatch",)
                    self._mismatch, self._sysid_seen = True, src_s
            elif self._mismatch:
                return False              # never lock onto a port that showed a different autopilot first
            else:
                prev = self._status_locked(now)
                first_lock = not self._locked
                self._locked = True
                self._sysid_seen = src_s
                self._last_hb = now
                self._custom_mode = int(msg.custom_mode)
                armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                arm_edge = armed and not self._armed
                self._armed = armed
                setup = first_lock or prev in (LinkStatus.LOST, LinkStatus.PORT_ERROR)
        if src_s != self.cfg.sysid:
            if note and note[0] == "foreign":
                log.warning("%s: dropping heartbeats from foreign autopilot sysid %d (%d so far; another "
                            "radio on the same NETID?)", self.cfg.id, src_s, note[1])
            elif note:
                log.error("%s: SYSID MISMATCH on %s: expected sysid %d, autopilot reports %d. This drone will "
                          "not be commanded until the GCS is restarted with the right radio/config.",
                          self.cfg.id, self.cfg.connection, self.cfg.sysid, src_s)
            return False
        if setup:
            self._connected_evt.set()
            self._spawn(self._setup_streams)
        if arm_edge:
            self._spawn(self._rerequest_home)
        return True

    def _autopilot_msg(self, k: str, msg, now: float) -> None:
        with self._state_lock:
            if k == "GLOBAL_POSITION_INT":
                lat, lon, rel = msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000.0
                self._pos.append((now, lat, lon, rel))
                self._gpi = {"alt_msl": msg.alt / 1000.0, "vn": msg.vx / 100.0, "ve": msg.vy / 100.0,
                             "vd": msg.vz / 100.0, "t": now}
                if msg.hdg != 65535:
                    self._heading = msg.hdg / 100.0
                self._groundspeed = math.hypot(msg.vx, msg.vy) / 100.0
            elif k == "ATTITUDE":
                self._att.append((now, msg.roll, msg.pitch, msg.yaw))
            elif k == "GPS_RAW_INT":
                hdop = 99.0 if msg.eph in (0, 65535) else msg.eph / 100.0
                self._gps_t = now
                self._gps = (int(msg.fix_type), int(msg.satellites_visible), hdop)
            elif k == "SYS_STATUS":
                self._status_t = now
                volt = -1.0 if msg.voltage_battery in (65535, 0xFFFF) else msg.voltage_battery / 1000.0
                self._batt = (int(msg.battery_remaining), volt)
                present = msg.onboard_control_sensors_present & RC_RECEIVER_BIT
                self._rc = (bool(present), bool(msg.onboard_control_sensors_health & RC_RECEIVER_BIT))
            elif k == "VFR_HUD":
                self._groundspeed = float(msg.groundspeed)
            elif k == "EXTENDED_SYS_STATE":
                self._landed = LANDED_STATES.get(int(msg.landed_state), "undefined")
            elif k == "HOME_POSITION":
                self._home = (msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1000.0)
            elif k == "AUTOPILOT_VERSION":
                self._fw = _fw_string(int(msg.flight_sw_version))
            elif k == "MISSION_CURRENT":
                self._mission_seq = int(msg.seq)
            elif k == "MISSION_ITEM_REACHED":
                self._mission_reached = int(msg.seq)
            elif k == "SERVO_OUTPUT_RAW":
                self._servo = [int(getattr(msg, f"servo{i}_raw", 0) or 0) for i in range(1, 17)]
            elif k == "STATUSTEXT":
                text = _text(msg.text)
                self._statustext.append(text)
        if k == "STATUSTEXT":
            log.info("%s FC: %s", self.cfg.id, _text(msg.text))

    def _notify(self, msg, now: float, *, waiters: bool) -> None:
        k = msg.get_type()
        with self._state_lock:
            ws = list(self._waiters) if waiters else []
            ls = list(self._listeners.get(k, ()))
        for w in ws:
            if k in w.types:
                try:
                    if w.pred is None or w.pred(msg):
                        w.q.put(msg)
                except Exception:
                    pass
        for fn in ls:
            try:
                fn(msg, now)
            except Exception:
                log.exception("%s: listener for %s failed", self.cfg.id, k)

    # ================================================================== snapshot / pose
    def snapshot(self) -> VehicleState:
        now = self._clock()
        with self._state_lock:
            st = self._status_locked(now)
            p = self._pos[-1] if self._pos else None
            g = self._gpi
            return VehicleState(
                drone_id=self.cfg.id, role=self.cfg.role, sysid=self.cfg.sysid,
                link_status=st, link_age_s=None if self._last_hb is None else now - self._last_hb,
                sysid_seen=self._sysid_seen,
                lat=p[1] if p else None, lon=p[2] if p else None, alt_rel_m=p[3] if p else 0.0,
                alt_msl_m=g.get("alt_msl"), vn=g.get("vn", 0.0), ve=g.get("ve", 0.0), vd=g.get("vd", 0.0),
                heading_deg=self._heading, groundspeed_mps=self._groundspeed,
                pos_age_s=(now - p[0]) if p else None,
                mode=MODE_NAMES.get(self._custom_mode, "UNKNOWN" if self._custom_mode is None else str(self._custom_mode)),
                custom_mode=self._custom_mode, armed=self._armed, landed_state=self._landed,
                batt_pct=self._batt[0], batt_v=self._batt[1],
                gps_age_s=None if self._gps_t is None else now - self._gps_t,
                status_age_s=None if self._status_t is None else now - self._status_t,
                gps_fix=self._gps[0], sats=self._gps[1], hdop=self._gps[2],
                home=self._home, mission_seq=self._mission_seq, mission_reached=self._mission_reached,
                servo_pwm=tuple(self._servo), fw_version=self._fw,
                companion_age_s=None if self._companion_t is None else now - self._companion_t,
                companion_status=self._companion_status, rc_present=self._rc[0], rc_healthy=self._rc[1],
                statustext=tuple(self._statustext), t=now, foreign_hb_count=self._foreign)

    @staticmethod
    def _bracket(buf, t):
        items = list(buf)
        for a, b in zip(items, items[1:]):
            if a[0] <= t <= b[0]:
                return a, b, (t - a[0]) / max(b[0] - a[0], 1e-6)
        return None

    def state_at(self, t: float) -> tuple | None:
        """Interpolated (lat, lon, alt_rel, roll, pitch, yaw) at monotonic time t, or None (as fc.py)."""
        with self._state_lock:
            p = self._bracket(self._pos, t)
            a = self._bracket(self._att, t)
        if p is None or a is None:
            return None
        (p0, p1, wp), (a0, a1, wa) = p, a
        return (p0[1] + wp * (p1[1] - p0[1]), p0[2] + wp * (p1[2] - p0[2]), p0[3] + wp * (p1[3] - p0[3]),
                a0[1] + wa * (a1[1] - a0[1]), a0[2] + wa * (a1[2] - a0[2]), a0[3] + wa * _wrap(a1[3] - a0[3]))

    # ================================================================== send / request plumbing
    def _can_send(self) -> bool:
        with self._state_lock:
            return self._locked and not self._mismatch and not self._stop.is_set()

    def _send(self, fn: Callable[[Any], None]) -> bool:
        """fn(mav) under _send_lock; False if the port is closed or the identity is not confirmed."""
        if not self._can_send():
            return False
        with self._send_lock:
            if self._m is None:
                return False
            try:
                fn(self._m.mav)
                return True
            except Exception as e:
                log.warning("%s: send failed: %s", self.cfg.id, e)
                return False

    def _add_waiter(self, types, pred) -> _Waiter:
        w = _Waiter(frozenset(types), pred)
        with self._state_lock:
            self._waiters.append(w)
        return w

    def _remove_waiter(self, w: _Waiter) -> None:
        with self._state_lock:
            if w in self._waiters:
                self._waiters.remove(w)

    def _request(self, send_fn, types, pred, timeout: float, retries: int):
        """Caller holds _rpc_lock. Send, wait for the first matching reply, resend up to `retries` times."""
        w = self._add_waiter(types, pred)
        try:
            for attempt in range(retries + 1):
                if not self._send(lambda m: send_fn(m, attempt)):
                    return None
                try:
                    return w.q.get(timeout=timeout)
                except queue.Empty:
                    continue
            return None
        finally:
            self._remove_waiter(w)

    # ================================================================== commands
    def command_long(self, cmd: int, params: Sequence[float] = (), timeout: float = 3.0,
                     retries: int = 1) -> CommandResult:
        p = [float(v) for v in params] + [0.0] * (7 - len(params))
        sysid, compid = self.cfg.sysid, self.cfg.compid

        def send(m, attempt):
            m.command_long_send(sysid, compid, cmd, min(attempt, 255), *p[:7])

        def pred(a):
            return a.command == cmd and a.result != mav.MAV_RESULT_IN_PROGRESS

        with self._rpc_lock:
            if not self._can_send():
                return CommandResult(False, None, self._why_not())
            ack = self._request(send, {"COMMAND_ACK"}, pred, timeout, retries)
        if ack is None:
            return CommandResult(False, None, "no COMMAND_ACK")
        ok = ack.result == mav.MAV_RESULT_ACCEPTED
        return CommandResult(ok, int(ack.result), "" if ok else f"result {ack.result}")

    def _why_not(self) -> str:
        with self._state_lock:
            if self._mismatch:
                return f"sysid mismatch (saw {self._sysid_seen}, expected {self.cfg.sysid})"
            if self._port_error:
                return "port error"
            if not self._locked:
                return "not connected"
        return "link closed"

    def set_mode(self, name: str, timeout: float = 5.0) -> bool:
        """DO_SET_MODE, verified via HEARTBEAT custom_mode (fc.py retry loop)."""
        mid = COPTER_MODES[name]
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if not self._can_send():
                return False
            self.command_long(mav.MAV_CMD_DO_SET_MODE, [mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid], timeout=1.0,
                              retries=0)
            t2 = time.monotonic() + 1.0
            while time.monotonic() < t2:
                with self._state_lock:
                    if self._custom_mode == mid:
                        return True
                time.sleep(0.05)
        return False

    def arm(self, timeout: float = 10.0) -> bool:
        if not self.command_long(mav.MAV_CMD_COMPONENT_ARM_DISARM, [1], timeout=4.0, retries=0).accepted:
            return False
        return self._wait_armed(True, timeout)

    def disarm(self, force: bool = False) -> bool:
        params = [0, 21196] if force else [0]
        if not self.command_long(mav.MAV_CMD_COMPONENT_ARM_DISARM, params, timeout=4.0, retries=0).accepted:
            return False
        return self._wait_armed(False, 5.0)

    def _wait_armed(self, want: bool, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self._state_lock:
                if self._armed == want:
                    return True
            time.sleep(0.1)
        return False

    def takeoff(self, alt_m: float) -> CommandResult:
        return self.command_long(mav.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, alt_m], timeout=4.0)

    def change_speed(self, mps: float) -> CommandResult:
        return self.command_long(mav.MAV_CMD_DO_CHANGE_SPEED, [1, mps, -1, 0])

    def goto(self, lat: float, lon: float, alt_rel_m: float) -> bool:
        """SET_POSITION_TARGET_GLOBAL_INT (no ack; callers re-send periodically). False if nothing was sent."""
        sysid, compid = self.cfg.sysid, self.cfg.compid
        lat_i, lon_i = int(round(lat * 1e7)), int(round(lon * 1e7))
        boot_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
        return self._send(lambda m: m.set_position_target_global_int_send(
            boot_ms, sysid, compid, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, GOTO_TYPEMASK, lat_i, lon_i,
            float(alt_rel_m), 0, 0, 0, 0, 0, 0, 0, 0))

    def hold_position(self) -> bool:
        """Hold here: GUIDED first if needed (review fix #1), then a position target at the current pose."""
        s = self.snapshot()
        if s.lat is None:
            return False
        if s.mode != "GUIDED" and not self.set_mode("GUIDED"):
            return False
        return self.goto(s.lat, s.lon, s.alt_rel_m)

    def set_servo(self, channel: int, pwm: int, timeout: float = 2.0) -> CommandResult:
        return self.command_long(mav.MAV_CMD_DO_SET_SERVO, [channel, pwm], timeout=timeout, retries=0)

    def set_mission_current(self, seq: int) -> bool:
        """MISSION_SET_CURRENT message, fallback MAV_CMD_DO_SET_MISSION_CURRENT (224); verified by MISSION_CURRENT."""
        sysid, compid = self.cfg.sysid, self.cfg.compid

        def pred(mc):
            return int(mc.seq) == seq

        with self._rpc_lock:
            if not self._can_send():
                return False
            got = self._request(lambda m, a: m.mission_set_current_send(sysid, compid, seq),
                                {"MISSION_CURRENT"}, pred, 1.5, 1)
        if got is not None:
            return True
        if not self.command_long(mav.MAV_CMD_DO_SET_MISSION_CURRENT, [seq]).accepted:
            return False
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            with self._state_lock:
                if self._mission_seq == seq:
                    return True
            time.sleep(0.05)
        return False

    # ================================================================== params
    def get_param(self, name: str, timeout: float = 1.5, retries: int = 2) -> ParamRead:
        """Tri-state read: ok (PARAM_VALUE), absent (PARAM_ERROR DOES_NOT_EXIST), timeout (no answer / other error)."""
        sysid, compid = self.cfg.sysid, self.cfg.compid
        pid = name.encode("ascii")

        def pred(m):
            return _text(m.param_id) == name

        with self._rpc_lock:
            if not self._can_send():
                return ParamRead("timeout", None, self._why_not())
            msg = self._request(lambda m, a: m.param_request_read_send(sysid, compid, pid, -1),
                                {"PARAM_VALUE", "PARAM_ERROR"}, pred, timeout, retries)
        if msg is None:
            return ParamRead("timeout", None, "no reply")
        if msg.get_type() == "PARAM_VALUE":
            return ParamRead("ok", float(msg.param_value))
        if int(msg.error) == getattr(mav, "MAV_PARAM_ERROR_DOES_NOT_EXIST", 1):
            return ParamRead("absent", None)
        log.warning("%s: PARAM_ERROR %d reading %s", self.cfg.id, msg.error, name)
        return ParamRead("timeout", None, f"PARAM_ERROR {msg.error}")

    def probe_param_errors(self) -> bool | None:
        """True: FC answers unknown names with PARAM_ERROR (4.7+); False: silent (<= 4.6); None: link down."""
        if not self._can_send():
            return None
        r = self.get_param(PROBE_PARAM, timeout=1.5, retries=1)
        if r.status == "absent":
            self.param_error_capable = True
        elif r.status == "timeout" and r.detail == "no reply" and self._can_send():
            self.param_error_capable = False
        else:
            return None
        return self.param_error_capable

    def set_param(self, name: str, value: float, timeout: float = 2.0, retries: int = 2) -> bool:
        sysid, compid = self.cfg.sysid, self.cfg.compid
        pid, val = name.encode("ascii"), float(value)

        def pred(m):
            return _text(m.param_id) == name

        with self._rpc_lock:
            if not self._can_send():
                return False
            for _ in range(retries + 1):
                msg = self._request(lambda m, a: m.param_set_send(sysid, compid, pid, val,
                                                                  mav.MAV_PARAM_TYPE_REAL32),
                                    {"PARAM_VALUE"}, pred, timeout, 0)
                if msg is not None and abs(msg.param_value - val) < 1e-3 * max(1.0, abs(val)):
                    return True
        return False

    # ================================================================== streams
    def set_message_interval(self, msg_id: int, hz: float, timeout: float = 3.0, retries: int = 1) -> bool:
        interval = int(1e6 / hz) if hz > 0 else -1
        return self.command_long(mav.MAV_CMD_SET_MESSAGE_INTERVAL, [msg_id, interval], timeout=timeout,
                                 retries=retries).accepted

    def request_message(self, msg_id: int, timeout: float = 3.0, retries: int = 1) -> bool:
        return self.command_long(mav.MAV_CMD_REQUEST_MESSAGE, [msg_id], timeout=timeout, retries=retries).accepted

    def _setup_streams(self) -> None:
        streams = STREAMS + (DELIVERY_STREAMS if self.cfg.role == "delivery" else []) + TAIL_STREAMS
        failed = [mid for mid, hz in streams if not self.set_message_interval(mid, hz, timeout=1.0)]
        for mid in (mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, mav.MAVLINK_MSG_ID_HOME_POSITION):
            if not self.request_message(mid, timeout=1.0):
                failed.append(mid)
        if failed and not self._stop.is_set():
            log.warning("%s: stream setup not acknowledged for message ids %s", self.cfg.id, failed)

    def _rerequest_home(self) -> None:
        if not self._stop.wait(HOME_REREQUEST_AFTER_ARM_S):
            self.request_message(mav.MAVLINK_MSG_ID_HOME_POSITION, timeout=1.0)

    # ================================================================== mission items (mission_io algorithm)
    def clear_items(self, mission_type: int) -> bool:
        sysid, compid = self.cfg.sysid, self.cfg.compid
        with self._rpc_lock:
            if not self._can_send():
                return False
            ack = self._request(lambda m, a: m.mission_clear_all_send(sysid, compid, mission_type),
                                {"MISSION_ACK"}, lambda a: a.mission_type == mission_type, 3.0, 0)
        return ack is not None and ack.type == mav.MAV_MISSION_ACCEPTED

    def upload_items(self, items: list[dict], mission_type: int, timeout: float = 15.0) -> bool:
        """Mission/fence upload handshake; items from mission_io.fence_items / mission_items."""
        n = len(items)
        sysid, compid = self.cfg.sysid, self.cfg.compid
        types = {"MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"}
        with self._rpc_lock:
            if not self._can_send():
                return False
            w = self._add_waiter(types, lambda e: e.mission_type == mission_type)
            try:
                if not self._send(lambda m: m.mission_count_send(sysid, compid, n, mission_type)):
                    return False
                deadline = time.monotonic() + timeout
                last_activity = time.monotonic()
                while time.monotonic() < deadline:
                    try:
                        ev = w.q.get(timeout=1.0)
                    except queue.Empty:
                        if time.monotonic() - last_activity > 3.0:      # nothing happening: ask again
                            self._send(lambda m: m.mission_count_send(sysid, compid, n, mission_type))
                            last_activity = time.monotonic()
                        continue
                    last_activity = time.monotonic()
                    if ev.get_type() == "MISSION_ACK":
                        return ev.type == mav.MAV_MISSION_ACCEPTED
                    if not 0 <= ev.seq < n:
                        continue
                    it = items[ev.seq]
                    p = it["p"]
                    self._send(lambda m: m.mission_item_int_send(
                        sysid, compid, ev.seq, it["frame"], it["cmd"], 0, 1, p[0], p[1], p[2], p[3],
                        int(round(it["lat"] * 1e7)), int(round(it["lon"] * 1e7)), float(it["alt"]), mission_type))
                return False
            finally:
                self._remove_waiter(w)

    def count_items(self, mission_type: int) -> int | None:
        sysid, compid = self.cfg.sysid, self.cfg.compid
        with self._rpc_lock:
            if not self._can_send():
                return None
            ev = self._request(lambda m, a: m.mission_request_list_send(sysid, compid, mission_type),
                               {"MISSION_COUNT"}, lambda e: e.mission_type == mission_type, 3.0, 0)
        return None if ev is None else int(ev.count)
