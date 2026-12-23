"""System monitor: aggregates subsystem health into an overall picture."""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum


class Severity(Enum):
    NOMINAL = 0
    DEGRADED = 1
    CRITICAL = 2
    FAILURE = 3

    @property
    def label(self) -> str:
        return self.name.lower()


@dataclass
class ComponentStatus:
    name: str
    severity: Severity = Severity.NOMINAL
    detail: str = ""
    last_update_s: float = 0.0


@dataclass
class SystemSnapshot:
    timestamp_s: float = 0.0
    components: dict = field(default_factory=dict)
    overall: Severity = Severity.NOMINAL

    @property
    def degraded_components(self) -> list[str]:
        return [name for name, comp in self.components.items()
                if comp.severity != Severity.NOMINAL]


class SystemMonitor:
    """Tracks per-component health and derives the overall severity."""

    def __init__(self, stale_after_s: float = 2.0) -> None:
        self.stale_after_s = stale_after_s
        self._components: dict[str, ComponentStatus] = {}
        self._history: list[SystemSnapshot] = []
        self._history_limit = 300

    # -- registration ------------------------------------------------------

    def register(self, name: str) -> None:
        self._components.setdefault(name, ComponentStatus(name=name))

    # -- updates -----------------------------------------------------------

    def update(self, name: str, severity: Severity, detail: str = "",
               now: float | None = None) -> None:
        if name not in self._components:
            self.register(name)
        self._components[name].severity = severity
        self._components[name].detail = detail
        self._components[name].last_update_s = time.time() if now is None else now

    def snapshot(self, now: float | None = None) -> SystemSnapshot:
        """Current snapshot; stale components count as DEGRADED."""
        now = time.time() if now is None else now
        components = {}
        for name, comp in self._components.items():
            stale = (now - comp.last_update_s) > self.stale_after_s
            effective = Severity.DEGRADED if stale and comp.severity == Severity.NOMINAL \
                else comp.severity
            components[name] = ComponentStatus(
                name=name, severity=effective,
                detail="stale" if stale else comp.detail,
                last_update_s=comp.last_update_s)
        overall = max((c.severity for c in components.values()),
                      default=Severity.NOMINAL)
        snap = SystemSnapshot(now, components, overall)
        self._history.append(snap)
        self._history = self._history[-self._history_limit:]
        return snap

    # -- queries ------------------------------------------------------------

    @property
    def history(self) -> list[SystemSnapshot]:
        return list(self._history)

    def time_in_state(self, severity: Severity) -> float:
        """Fraction of history spent at or above the given severity."""
        if not self._history:
            return 0.0
        matching = sum(1 for s in self._history if s.overall.value >= severity.value)
        return matching / len(self._history)
