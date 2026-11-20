"""Delivery-manager contract the orchestrator calls (review fix #7, plan D8).

G5's gcs/delivery.py implements DeliveryManagerProto and re-exports these names. G3 ships NullDeliveryManager
(delivery drones stay on the pad) and the pass-through visual-confirmation hook, so the orchestrator's tick
pipeline is complete before G5.
"""
from __future__ import annotations

from enum import Enum
from typing import Any, Callable, Protocol, runtime_checkable


class ConfirmStatus(str, Enum):
    PENDING = "PENDING"
    CONFIRMED = "CONFIRMED"
    REJECTED = "REJECTED"


@runtime_checkable
class VisualConfirm(Protocol):
    def begin(self, drone_id: str, sid: str, drop_ll: tuple, survivor_ll: tuple) -> None: ...
    def poll(self, drone_id: str, now: float) -> ConfirmStatus: ...


class PassThroughConfirm:
    """Visual confirmation before a drop is a later feature: this hook always confirms."""

    def begin(self, drone_id: str, sid: str, drop_ll: tuple, survivor_ll: tuple) -> None:
        return None

    def poll(self, drone_id: str, now: float) -> ConfirmStatus:
        return ConfirmStatus.CONFIRMED


@runtime_checkable
class DeliveryManagerProto(Protocol):
    def step(self, now: float, snaps: dict, tracks: dict, deconf: Any, results: dict, mission: Any,
             health: dict, commandable: dict) -> tuple[list, dict]: ...
    def capable_ids(self) -> set[str]: ...
    def states(self) -> dict: ...
    def deliveries(self) -> tuple[dict, ...]: ...


# factory(cfg, board, plan, settings, confirm_hook, session, clock) -> DeliveryManagerProto;
# called once on COUNTDOWN -> RUNNING with the READY plan and the locked settings.
DeliveryFactory = Callable[..., DeliveryManagerProto]


class NullDeliveryManager:
    """No deliveries: returns no actions or intents, no capable drones, no states, no delivery records."""

    def __init__(self, *args, **kwargs):
        pass

    @classmethod
    def factory(cls, cfg=None, board=None, plan=None, settings=None, confirm=None, session=None, clock=None
                ) -> "NullDeliveryManager":
        return cls()

    def step(self, now, snaps, tracks, deconf, results, mission, health, commandable):
        return [], {}

    def capable_ids(self) -> set[str]:
        return set()

    def states(self) -> dict:
        return {}

    def deliveries(self) -> tuple[dict, ...]:
        return ()
