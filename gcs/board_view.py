"""BoardView: what the orchestrator needs from the shared mission board (design section 13, review fix #9).

MissionBoard (G4) implements it. EmptyBoard keeps the orchestrator complete and testable before then.
"""
from __future__ import annotations

from typing import Protocol, runtime_checkable


@runtime_checkable
class BoardView(Protocol):
    def work_remaining(self, capable: set[str]) -> bool: ...
    def release(self, drone_id: str, reason: str, now: float) -> list[str]: ...
    def finalize(self, reason: str, now: float) -> None: ...
    def stats(self) -> dict: ...
    def reset(self, now: float) -> None: ...


class EmptyBoard:
    """No survivors, no work. reset/finalize are no-ops."""

    def work_remaining(self, capable: set[str]) -> bool:
        return False

    def release(self, drone_id: str, reason: str, now: float) -> list[str]:
        return []

    def finalize(self, reason: str, now: float) -> None:
        return None

    def stats(self) -> dict:
        return {"found": 0, "confirmed": 0, "delivered": 0, "by_status": {},
                "reports": {"accepted": 0, "duplicate": 0, "stale": 0, "rejected": 0, "ignored": 0,
                            "known_count_remote": 0}}

    def reset(self, now: float) -> None:
        return None
