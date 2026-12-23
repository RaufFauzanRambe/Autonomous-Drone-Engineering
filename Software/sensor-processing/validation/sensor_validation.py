"""Runtime sensor validation: range, freshness and stuck-value checks."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum

from sensor_data import SensorSample, SensorType


class FaultCode(IntEnum):
    OK = 0
    OUT_OF_RANGE = 1
    STALE = 2
    STUCK = 3
    NaN = 4
    SPIKE = 5


@dataclass
class ValidationIssue:
    code: FaultCode
    detail: str


@dataclass
class ValidationReport:
    ok: bool = True
    issues: list[ValidationIssue] = field(default_factory=list)

    def add(self, code: FaultCode, detail: str) -> None:
        self.issues.append(ValidationIssue(code, detail))
        self.ok = False


class RangeCheck:
    """Every value must lie inside [minimum, maximum]."""

    def __init__(self, minimums: dict[str, float], maximums: dict[str, float]) -> None:
        self.minimums = minimums
        self.maximums = maximums

    def __call__(self, sample: SensorSample, report: ValidationReport) -> None:
        for key, value in sample.values.items():
            lo, hi = self.minimums.get(key), self.maximums.get(key)
            if lo is None or hi is None:
                continue   # channel has no configured bounds
            if value != value:  # NaN check
                report.add(FaultCode.NaN, f"{key} is NaN")
            elif not (lo <= value <= hi):
                report.add(FaultCode.OUT_OF_RANGE, f"{key}={value:.4g} not in [{lo}, {hi}]")


class FreshnessCheck:
    """Sample age must stay below ``max_age_s``."""

    def __init__(self, max_age_s: float) -> None:
        self.max_age_s = max_age_s

    def __call__(self, sample: SensorSample, report: ValidationReport,
                 now: float | None = None) -> None:
        age = sample.age_s(now)
        if age > self.max_age_s:
            report.add(FaultCode.STALE, f"age {age:.3f}s > {self.max_age_s}s")


class StuckValueCheck:
    """Variance over the last N samples must exceed ``min_variance``."""

    def __init__(self, window: int = 32, min_variance: float = 1e-12) -> None:
        self.window = window
        self.min_variance = min_variance
        self._history: list[list[float]] = []

    def __call__(self, sample: SensorSample, report: ValidationReport) -> None:
        values = [v for v in sample.values.values() if isinstance(v, (int, float))]
        self._history.append(values)
        self._history = self._history[-self.window:]
        if len(self._history) < self.window:
            return   # not enough evidence yet
        per_channel = list(zip(*self._history))
        for index, channel in enumerate(per_channel):
            mean = sum(channel) / len(channel)
            variance = sum((v - mean) ** 2 for v in channel) / len(channel)
            if variance <= self.min_variance:
                report.add(FaultCode.STUCK, f"channel {index} variance {variance:.3g} "
                                            "below minimum (sensor stuck?)")
                break


class SensorValidator:
    """Composition of checks; one report per sample."""

    def __init__(self, sensor: SensorType, checks: list) -> None:
        self.sensor = sensor
        self.checks = checks
        self.faults_seen = 0
        self.samples_validated = 0

    def validate(self, sample: SensorSample,
                 now: float | None = None) -> ValidationReport:
        """Run all registered checks; returns the report."""
        report = ValidationReport()
        if sample.sensor != self.sensor:
            report.add(FaultCode.OUT_OF_RANGE, f"expected {self.sensor.value}, "
                                               f"got {sample.sensor.value}")
        for check in self.checks:
            if isinstance(check, FreshnessCheck):
                check(sample, report, now=now)
            else:
                check(sample, report)
        self.samples_validated += 1
        if not report.ok:
            self.faults_seen += 1
        return report
