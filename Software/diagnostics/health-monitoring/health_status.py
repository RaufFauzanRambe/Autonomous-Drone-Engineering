"""Component health monitoring with severity levels and JSON (de)serialisation."""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

HEALTH_SCHEMA_PATH = Path(__file__).resolve().parent / "health_schema.json"


class Severity:
    """Ordered severity constants (higher = worse)."""

    NOMINAL: int = 0
    DEGRADED: int = 1
    CRITICAL: int = 2
    FAILURE: int = 3

    @classmethod
    def label(cls, level: int) -> str:
        return {0: "nominal", 1: "degraded", 2: "critical", 3: "failure"}.get(
            level, "unknown")


@dataclass
class ComponentHealth:
    name: str
    severity: int = 0
    detail: str = ""
    last_update_s: float = 0.0
    metrics: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "severity": Severity.label(self.severity),
            "detail": self.detail,
            "last_update_s": self.last_update_s,
            "metrics": self.metrics,
        }


class HealthMonitor:
    """Registry of component health; worst component defines the aggregate."""

    def __init__(self) -> None:
        self.components: dict[str, ComponentHealth] = {}

    def register(self, name: str, detail: str = "") -> None:
        self.components.setdefault(
            name, ComponentHealth(name=name, detail=detail))

    def update(self, name: str, severity: int, detail: str = "") -> None:
        if name not in self.components:
            self.register(name)
        self.components[name].severity = severity
        self.components[name].detail = detail
        self.components[name].last_update_s = time.time()

    def get(self, name: str) -> ComponentHealth | None:
        return self.components.get(name)

    def overall(self) -> int:
        """Worst severity across components (nominal when empty)."""
        return max((c.severity for c in self.components.values()), default=0)

    def worst_components(self) -> list[str]:
        worst = self.overall()
        if worst == 0:
            return []
        return [c.name for c in self.components.values() if c.severity == worst]

    # -- persistence --------------------------------------------------------

    def to_dict(self) -> dict:
        return {
            "overall": Severity.label(self.overall()),
            "components": [c.to_dict() for c in self.components.values()],
        }

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2), encoding="utf-8")

    @classmethod
    def from_dict(cls, data: dict) -> HealthMonitor:
        monitor = cls()
        for entry in data.get("components", []):
            monitor.update(
                entry["name"],
                {"nominal": 0, "degraded": 1, "critical": 2, "failure": 3}[
                    entry.get("severity", "nominal")],
                entry.get("detail", ""))
            if entry.get("metrics"):
                monitor.components[entry["name"]].metrics = entry["metrics"]
        return monitor


def load_health_schema() -> dict:
    return json.loads(HEALTH_SCHEMA_PATH.read_text(encoding="utf-8"))
