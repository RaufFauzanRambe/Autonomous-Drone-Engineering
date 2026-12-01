"""Lightweight performance metrics: timers, counters and windowed statistics."""

from __future__ import annotations

import math
import time
from collections import defaultdict, deque
from contextlib import contextmanager
from dataclasses import dataclass


@dataclass
class MetricStats:
    name: str
    count: int
    min: float
    max: float
    mean: float
    p95: float

    def as_dict(self) -> dict:
        return {"name": self.name, "count": self.count, "min": self.min,
                "max": self.max, "mean": self.mean, "p95": self.p95}


class MetricRegistry:
    """Named metrics with bounded history and windowed statistics."""

    def __init__(self, window: int = 256) -> None:
        self.window = window
        self._samples: dict[str, deque] = defaultdict(lambda: deque(maxlen=window))
        self._counters: dict[str, int] = defaultdict(int)

    # -- recording ------------------------------------------------------

    def record(self, name: str, value: float) -> None:
        if not math.isfinite(value):
            return                          # NaN/inf samples are dropped
        self._samples[name].append(float(value))

    def increment(self, name: str, by: int = 1) -> None:
        self._counters[name] += by

    @contextmanager
    def timer(self, name: str):
        """Context manager recording a duration in seconds."""
        start = time.perf_counter()
        try:
            yield
        finally:
            self.record(name, time.perf_counter() - start)

    # -- queries ---------------------------------------------------------

    def counter(self, name: str) -> int:
        return self._counters.get(name, 0)

    def stats(self, name: str) -> MetricStats | None:
        samples = self._samples.get(name)
        if not samples:
            return None
        ordered = sorted(samples)
        p95_index = min(int(len(ordered) * 0.95), len(ordered) - 1)
        return MetricStats(
            name=name,
            count=len(ordered),
            min=ordered[0],
            max=ordered[-1],
            mean=sum(ordered) / len(ordered),
            p95=ordered[p95_index])

    def all_stats(self) -> dict[str, MetricStats]:
        return {name: self.stats(name) for name in self._samples if self.stats(name)}


class LoopPerformance:
    """Monitors a periodic loop: period, frequency and overrun counts."""

    def __init__(self, expected_period_s: float, tolerance: float = 0.25) -> None:
        self.expected_period_s = expected_period_s
        self.tolerance = tolerance
        self.last_tick_s: float | None = None
        self.periods = deque(maxlen=128)
        self.overruns = 0

    def tick(self) -> float:
        """Call once per cycle; returns the measured period [s] (0 on first)."""
        now = time.perf_counter()
        period = 0.0
        if self.last_tick_s is not None:
            period = now - self.last_tick_s
            self.periods.append(period)
            if abs(period - self.expected_period_s) > self.expected_period_s * self.tolerance:
                self.overruns += 1
        self.last_tick_s = now
        return period

    @property
    def frequency_hz(self) -> float:
        if not self.periods:
            return 0.0
        return 1.0 / (sum(self.periods) / len(self.periods))
