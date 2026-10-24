"""Fleet: owns one VehicleLink per configured drone (design section 7), plus the local-metres Track view."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable

from gcs.config import GcsConfig
from gcs.vehicle import LinkStatus, VehicleLink, VehicleState


class Fleet:
    def __init__(self, config: GcsConfig, *, link_factory: Callable[..., VehicleLink] = VehicleLink,
                 clock: Callable[[], float] = time.monotonic):
        self.config = config
        self.links: dict[str, VehicleLink] = {
            d.id: link_factory(d, gcs_sysid=config.gcs.sysid, gcs_compid=config.gcs.compid,
                               stale_s=config.gcs.link_stale_s, clock=clock)
            for d in config.drones}

    def start(self) -> None:
        for link in self.links.values():
            link.start()

    def close(self) -> None:
        for link in self.links.values():
            link.close()

    def wait_connected(self, timeout: float) -> bool:
        """True when every link has locked onto its expected sysid within `timeout` seconds."""
        end = time.monotonic() + timeout
        return all(link.wait_connected(max(0.0, end - time.monotonic())) for link in self.links.values())

    def snapshots(self) -> dict[str, VehicleState]:
        return {i: link.snapshot() for i, link in self.links.items()}

    def set_lost_threshold(self, seconds: float) -> None:
        for link in self.links.values():
            link.set_lost_threshold(seconds)

    def scout_id(self) -> str:
        return next(d.id for d in self.config.drones if d.role == "scout")

    def delivery_ids(self) -> list[str]:
        return [d.id for d in self.config.drones if d.role == "delivery"]

    def cli_table(self) -> str:
        """Fixed-width status table for `python -m gcs --cli`."""
        return format_table(self.config, self.snapshots())


def _fmt(v, spec: str, none: str = "-") -> str:
    return none if v is None else format(v, spec)


def format_table(config: GcsConfig, snaps: dict[str, VehicleState]) -> str:
    head = f"{'id':<10} {'role':<8} {'sysid':>5} {'link':<14} {'age_s':>6} {'mode':<9} {'armed':<5} " \
           f"{'batt':>9} {'gps':>11} {'alt_m':>6}"
    rows = [head, "-" * len(head)]
    for d in config.drones:
        s = snaps.get(d.id)
        if s is None:
            continue
        link = s.link_status.value
        if s.link_status == LinkStatus.SYSID_MISMATCH:
            link = f"MISMATCH({s.sysid_seen})"
        batt = "-" if s.batt_pct < 0 else f"{s.batt_pct}%/{s.batt_v:.1f}V"
        gps = f"fix{s.gps_fix} {s.sats}sat"
        rows.append(f"{d.id:<10} {d.role:<8} {d.sysid:>5} {link:<14} {_fmt(s.link_age_s, '6.1f'):>6} "
                    f"{s.mode:<9} {'yes' if s.armed else 'no':<5} {batt:>9} {gps:>11} {s.alt_rel_m:6.1f}")
    return "\n".join(rows)


@dataclass(frozen=True)
class Track:
    """Deconfliction / assignment view of one drone in the mission LocalFrame (metres, x east, y north)."""
    drone_id: str
    role: str
    x: float
    y: float
    alt: float
    vx: float
    vy: float
    vz_up: float
    airborne: bool
    pos_age_s: float
    commandable: bool
    mode: str


def is_airborne(state: VehicleState) -> bool:
    return state.armed and (state.landed_state == "in_air" or state.alt_rel_m > 0.5)


def to_track(state: VehicleState, frame, commandable: bool) -> Track | None:
    """None if the drone has no position yet."""
    if state.lat is None or state.lon is None:
        return None
    x, y = frame.to_xy(state.lat, state.lon)
    return Track(drone_id=state.drone_id, role=state.role, x=x, y=y, alt=state.alt_rel_m, vx=state.ve,
                 vy=state.vn, vz_up=-state.vd, airborne=is_airborne(state),
                 pos_age_s=math.inf if state.pos_age_s is None else state.pos_age_s,
                 commandable=commandable, mode=state.mode)
