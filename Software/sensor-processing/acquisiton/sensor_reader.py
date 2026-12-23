"""Threaded sensor reader: polls a source at a fixed rate and emits samples."""

from __future__ import annotations

import threading
import time
from typing import Callable

from sensor_data import SensorSample, SensorType


class SensorReader:
    """Polls ``source`` at ``rate_hz`` and dispatches samples to callbacks.

    ``source``: callable returning a SensorSample or None (no fresh data).
    The reader thread keeps running until :meth:`stop` is called; the
    thread is a daemon so it never blocks interpreter shutdown.
    """

    def __init__(self, sensor_type: SensorType, source: Callable[[], SensorSample | None],
                 rate_hz: float) -> None:
        if rate_hz <= 0:
            raise ValueError("rate_hz must be positive")
        self.sensor_type = sensor_type
        self.source = source
        self.rate_hz = rate_hz
        self.period_s = 1.0 / rate_hz
        self._callbacks: list[Callable[[SensorSample], None]] = []
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self.samples_read = 0
        self.errors = 0

    # -- wiring ------------------------------------------------------

    def on_sample(self, callback: Callable[[SensorSample], None]) -> None:
        """Register a callback invoked for every sample."""
        self._callbacks.append(callback)

    # -- lifecycle ---------------------------------------------------

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run, name=f"reader-{self.sensor_type.value}", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 1.0) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout_s)
            self._thread = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    # -- internals ---------------------------------------------------

    def _run(self) -> None:
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                sample = self.source()
                if sample is not None:
                    sample.sensor = self.sensor_type
                    self.samples_read += 1
                    for callback in self._callbacks:
                        callback(sample)
            except Exception:  # a reader must never die from a bad driver
                self.errors += 1
            next_tick += self.period_s
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()  # fallen behind: skip ahead
