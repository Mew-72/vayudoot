"""Event: the value every pure step returns for logging (design section 13). level: INFO|WARNING|ERROR|CRITICAL."""
from __future__ import annotations

from dataclasses import dataclass, field

LEVELS = ("INFO", "WARNING", "ERROR", "CRITICAL")


@dataclass(frozen=True)
class Event:
    level: str
    source: str
    message: str
    data: dict = field(default_factory=dict)

    def to_dict(self, t_wall: str) -> dict:
        return {"t_wall": t_wall, "level": self.level, "source": self.source, "message": self.message,
                "data": dict(self.data)}
