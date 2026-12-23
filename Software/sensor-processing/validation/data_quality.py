"""Statistical data-quality scoring for sensor streams."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from sensor_data import SensorSample


class QualityClass(IntEnum):
    GOOD = 0
    SUSPECT = 1
    BAD = 2


@dataclass
class QualityReport:
    quality: QualityClass = QualityClass.GOOD
    completeness: float = 1.0      # fraction of expected channels present
    variance: float = 0.0          # mean channel variance over the window
    max_z_score: float = 0.0      # worst spike score in the window
    reasons: list[str] = None      # populated when quality < GOOD

    def __post_init__(self) -> None:
        if self.reasons is None:
            self.reasons = []

    @property
    def score(self) -> float:
        """0 (bad) .. 1 (good) aggregate score."""
        return 1.0 - 0.5 * self.completeness - 0.25 * min(self.max_z_score / 10.0, 1.0) - \
            0.25 * (1.0 if self.quality == QualityClass.BAD else
                    0.5 if self.quality == QualityClass.SUSPECT else 0.0)


class QualityScorer:
    """Windowed scorer: completeness, NaN check, spike (z-score) detection."""

    def __init__(self, expected_channels: list[str], window: int = 64,
                 z_threshold: float = 4.0, zero_variance_is_bad: bool = True) -> None:
        self.expected_channels = expected_channels
        self.window = window
        self.z_threshold = z_threshold
        self.zero_variance_is_bad = zero_variance_is_bad
        self._history: list[list[float]] = []

    def update(self, sample: SensorSample) -> QualityReport:
        """Score one sample against the recent history."""
        reasons: list[str] = []
        row: list[float | None] = []
        n_expected = len(self.expected_channels)

        for name in self.expected_channels:
            value = sample.values.get(name)
            if value is None:
                reasons.append(f"missing channel {name}")
                row.append(None)
            elif value != value:
                reasons.append(f"channel {name} is NaN")
                row.append(None)
            else:
                row.append(float(value))

        completeness = sum(1 for v in row if v is not None) / n_expected
        if any(v is None for v in row):
            # Incomplete or NaN sample: BAD, and keep the history clean.
            return QualityReport(QualityClass.BAD, completeness, 0.0, math.inf, reasons)

        self._history.append(row)   # type: ignore[arg-type]
        self._history = self._history[-self.window:]

        variance = 0.0
        max_z = 0.0
        if len(self._history) >= 2:
            channels = np.asarray(self._history, dtype=float)
            std = channels.std(axis=0)
            variance = float(np.mean(std ** 2))
            last = channels[-1]
            mean = channels.mean(axis=0)
            for i, s in enumerate(std):
                if s > 1e-12:
                    z = abs((last[i] - mean[i]) / s)
                    max_z = max(max_z, float(z))
            if max_z > self.z_threshold:
                reasons.append(f"spike: z-score {max_z:.2f} > {self.z_threshold}")
            if self.zero_variance_is_bad and np.all(std < 1e-12):
                reasons.append("zero variance across all channels")

        if reasons:
            quality = QualityClass.SUSPECT
        else:
            quality = QualityClass.GOOD
        return QualityReport(quality, completeness, variance, max_z, reasons)
