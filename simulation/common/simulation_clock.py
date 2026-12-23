"""Fixed-step simulation clock with event scheduling."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class ScheduledEvent:
    at_s: float
    callback: object
    repeat_interval_s: float | None = None
    label: str = ""
    fired: bool = False


class SimulationClock:
    """Deterministic clock: tick() advances time by exactly ``dt``."""

    def __init__(self, dt: float, duration_s: float | None = None,
                 t0_s: float = 0.0) -> None:
        if dt <= 0:
            raise ValueError("dt must be positive")
        self.dt = float(dt)
        self.duration_s = duration_s
        self._now = float(t0_s)
        self._start = float(t0_s)
        self._events: list[ScheduledEvent] = []
        self._fired_events = 0
        self._ticks = 0

    # -- core ------------------------------------------------------------

    @property
    def now(self) -> float:
        return self._now

    @property
    def ticks(self) -> int:
        return self._ticks

    @property
    def elapsed_s(self) -> float:
        return self._now - self._start

    def finished(self) -> bool:
        """True once the configured duration has been reached."""
        if self.duration_s is None:
            return False
        return self._now >= self._start + self.duration_s - 1e-12

    def tick(self) -> bool:
        """Advance one step; returns False when the run is complete."""
        if self.finished():
            return False
        self._now += self.dt
        self._ticks += 1
        self._fire_due_events()
        if self.finished():
            return False
        return True

    def advance_to(self, t_s: float) -> None:
        """Jump forward in whole steps (events fire on the way)."""
        while self._now < t_s - 1e-12 and not self.finished():
            self.tick()

    def reset(self) -> None:
        self._now = self._start
        self._ticks = 0
        self._fired_events = 0

    # -- events -------------------------------------------------------------

    def schedule(self, at_s: float, callback: object,
                 repeat_interval_s: float | None = None, label: str = "") -> None:
        """Register a callback at an absolute time (or repeating)."""
        self._events.append(ScheduledEvent(at_s, callback, repeat_interval_s, label))

    @property
    def fired_events(self) -> int:
        return self._fired_events

    def _fire_due_events(self) -> None:
        for event in self._events:
            if self._now < event.at_s - 1e-12 or event.fired:
                continue
            if callable(event.callback):
                event.callback()
                self._fired_events += 1
            if event.repeat_interval_s is not None:
                event.at_s += event.repeat_interval_s   # stays armed
            else:
                event.fired = True

    # -- statistics ---------------------------------------------------------

    def effective_rate_hz(self, wall_elapsed_s: float) -> float:
        """Simulated steps per wall-clock second (RTF denominator)."""
        if wall_elapsed_s <= 0:
            return float("inf")
        return self._ticks / wall_elapsed_s
