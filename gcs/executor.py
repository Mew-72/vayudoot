"""Actions: the only things pure decision code may ask for (design section 8).

G1 ships the types only. The per-drone ActionExecutor threads (queueing, preemption, flush, servo dedupe)
arrive in G3; they are the only code that turns an Action into MAVLink commands.
"""
from __future__ import annotations

import uuid
from dataclasses import dataclass, field

# Lower runs first; a priority-0 action flushes the drone's queue (G3 semantics).
PRIORITY = {"LAND": 0, "RTL": 0, "LAUNCH": 1, "SET_MODE": 1, "SERVO_CYCLE": 1, "MISSION_START": 1,
            "CHANGE_SPEED": 2, "GOTO": 3, "HOLD": 3}


@dataclass(frozen=True)
class Action:
    drone_id: str
    kind: str
    args: dict
    action_id: str
    priority: int


@dataclass(frozen=True)
class ActionResult:
    action_id: str
    drone_id: str
    kind: str
    ok: bool
    detail: str
    t: float
    data: dict = field(default_factory=dict)


def make_action(drone_id: str, kind: str, **args) -> Action:
    if kind not in PRIORITY:
        raise ValueError(f"unknown action kind {kind!r}")
    return Action(drone_id=drone_id, kind=kind, args=dict(args), action_id=uuid.uuid4().hex,
                  priority=PRIORITY[kind])
