"""Immutable state the control thread publishes each tick (design section 13, review fix #6).

Flask threads read only a PublishedState (swapped by reference assignment), never live objects.
Fields produced by later groups have empty defaults so /api/state keeps one shape from G1 on.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class MissionState(str, Enum):
    IDLE = "IDLE"
    LOADED = "LOADED"
    PREPARING = "PREPARING"
    READY = "READY"
    COUNTDOWN = "COUNTDOWN"
    RUNNING = "RUNNING"
    RECALLING = "RECALLING"
    EMERGENCY = "EMERGENCY"
    COMPLETE = "COMPLETE"


@dataclass(frozen=True)
class MissionCtx:
    state: MissionState = MissionState.IDLE
    since: float = 0.0
    reason: str | None = None
    start_t: float | None = None
    countdown_end: float | None = None
    settings_hash: str | None = None
    recall_sent: frozenset = frozenset()
    land_sent: frozenset = frozenset()


@dataclass(frozen=True)
class PublishedState:
    t: float = 0.0
    wall: str = ""
    mission: MissionCtx = field(default_factory=MissionCtx)
    mission_file: Any = None                    # MissionFile (G2)
    snaps: dict = field(default_factory=dict)   # drone id -> VehicleState
    scout: Any = None                           # ScoutState (G3)
    delivery: dict = field(default_factory=dict)  # drone id -> DeliveryState (G5)
    deconf: Any = None                          # DeconflictionResult (G3)
    plan: Any = None                            # MissionPlan (G2)
    plan_error: dict | None = None              # {"code", "message"} when the areas cannot be built (G2)
    progress: dict = field(default_factory=dict)
    checklists: dict = field(default_factory=dict)  # drone id -> DroneChecklist (G3)
    health: dict = field(default_factory=dict)  # drone id -> "ok"|"stale"|"lost"|"override"|"failsafe"|"out"
    commandable: dict = field(default_factory=dict)
    trails: dict = field(default_factory=dict)  # drone id -> tuple[(lat, lon), ...]
    survivors: tuple = ()                       # Survivor (G4)
    board_drones: dict = field(default_factory=dict)  # DroneCapability (G4)
    board_stats: dict = field(default_factory=dict)
    deliveries: tuple = ()
    operator_log: tuple = ()
    events: tuple = ()
    settings_locked: bool = False
    allowed_actions: tuple = ()
    settings: dict = field(default_factory=dict)  # copy of the current settings values (G2)
    session_dir: str | None = None              # current session folder (G2)
    placement: dict = field(default_factory=dict)
