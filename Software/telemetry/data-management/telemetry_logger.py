"""Telemetry logger: CSV sink with an in-memory ring buffer."""

from __future__ import annotations

import csv
from collections import deque
from pathlib import Path
from typing import Iterable

from telemetry_message import TelemetryMessage

CSV_COLUMNS = ["timestamp_ms", "type", "message_id", "seq", "payload_json"]


class TelemetryLogger:
    """Logs decoded messages to CSV and a bounded ring buffer.

    Usage:
        with TelemetryLogger(path="telemetry.csv", ring_size=1000) as log:
            log.log(message)
    """

    def __init__(self, path: str | Path | None = None, ring_size: int = 1000,
                 flush_every: int = 50) -> None:
        if ring_size <= 0:
            raise ValueError("ring_size must be positive")
        self.path = Path(path) if path else None
        self.ring = deque(maxlen=ring_size)
        self.flush_every = max(flush_every, 1)
        self._pending = 0
        self._file = None
        self._writer = None
        self.dropped = 0          # ring overflow counter
        self.count = 0

    # -- lifecycle ----------------------------------------------------------

    def __enter__(self) -> TelemetryLogger:
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def open(self) -> None:
        if self._file is None and self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._file = self.path.open("w", newline="", encoding="utf-8")
            self._writer = csv.writer(self._file)
            self._writer.writerow(CSV_COLUMNS)

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None
            self._writer = None

    # -- ingestion ------------------------------------------------------------

    def log(self, message: TelemetryMessage) -> None:
        """Record one message (ring buffer + CSV when open)."""
        if len(self.ring) == self.ring.maxlen:
            self.dropped += 1
        self.ring.append(message)
        self.count += 1
        if self._writer is not None:
            self._writer.writerow([
                message.timestamp_ms, message.type.value,
                message.message_id, message.seq,
                _payload_json(message),
            ])
            self._pending += 1
            if self._pending >= self.flush_every:
                self.flush()
                self._pending = 0

    def flush(self) -> None:
        if self._file is not None:
            self._file.flush()

    # -- queries ---------------------------------------------------------

    def messages(self, type_filter: str | None = None) -> list[TelemetryMessage]:
        """Ring buffer contents, optionally filtered by type name."""
        if type_filter is None:
            return list(self.ring)
        return [m for m in self.ring if m.type.value == type_filter]

    def __len__(self) -> int:
        return len(self.ring)


def _payload_json(message: TelemetryMessage) -> str:
    import json
    return json.dumps(message.payload, separators=(",", ":"), sort_keys=True)
