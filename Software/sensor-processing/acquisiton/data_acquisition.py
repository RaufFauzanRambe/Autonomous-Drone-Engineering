"""Synchronised multi-sensor acquisition bus."""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable

from sensor_data import SensorSample, SensorType


class DataAcquisitionBus:
    """Collects samples from multiple readers and serves latest-value queries.

    The bus stamps samples with a monotonic receive time, keeps a bounded
    history per sensor, and can synchronise snapshots: a snapshot returns
    the newest sample of each sensor within ``max_age_s``.
    """

    def __init__(self, history_len: int = 32, max_age_s: float = 0.5) -> None:
        if history_len <= 0:
            raise ValueError("history_len must be positive")
        self.max_age_s = max_age_s
        self._lock = threading.RLock()
        self._latest: dict[SensorType, SensorSample] = {}
        self._history: dict[SensorType, deque[SensorSample]] = {}
        self._history_len = history_len
        self._drop_count = 0
        self._observers: list[Callable[[SensorSample], None]] = []

    # -- ingestion -----------------------------------------------------

    def publish(self, sample: SensorSample) -> None:
        """Register a fresh sample (usually from a SensorReader callback)."""
        with self._lock:
            history = self._history.setdefault(
                sample.sensor, deque(maxlen=self._history_len))
            if len(history) == history.maxlen:
                self._drop_count += 1
            history.append(sample)
            self._latest[sample.sensor] = sample
            for observer in self._observers:
                observer(sample)

    def on_sample(self, observer: Callable[[SensorSample], None]) -> None:
        """Register a global observer for all sensors."""
        self._observers.append(observer)

    # -- queries ---------------------------------------------------------

    def latest(self, sensor: SensorType, max_age_s: float | None = None) -> SensorSample | None:
        """Newest sample of one sensor, or None when too old / missing."""
        with self._lock:
            sample = self._latest.get(sensor)
        if sample is None:
            return None
        max_age = self.max_age_s if max_age_s is None else max_age_s
        if time.time() - sample.timestamp_s > max_age:
            return None
        return sample

    def snapshot(self) -> dict[SensorType, SensorSample]:
        """Newest fresh sample of every sensor (drops stale ones)."""
        return {
            sensor: sample
            for sensor in list(SensorType)
            if (sample := self.latest(sensor)) is not None
        }

    def history(self, sensor: SensorType) -> list[SensorSample]:
        """Copy of the bounded sample history of one sensor."""
        with self._lock:
            return list(self._history.get(sensor, ()))

    # -- statistics ------------------------------------------------------

    @property
    def drop_count(self) -> int:
        """Samples dropped from full histories (capacity pressure)."""
        return self._drop_count

    @property
    def sensors_active(self) -> list[SensorType]:
        with self._lock:
            return list(self._latest.keys())
