"""Error reporter backed by error_codes.json: dedup, counters, callbacks."""

from __future__ import annotations

import csv
import json
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

ERROR_CODES_PATH = Path(__file__).resolve().parent / "error_codes.json"
ERROR_CATALOG_PATH = Path(__file__).resolve().parent / "error_catalog.csv"


@dataclass
class ErrorEvent:
    code: int
    component: str
    severity: str
    summary: str
    timestamp_s: float
    context: dict = field(default_factory=dict)
    count: int = 1


class ErrorReporter:
    """Central error sink with catalog metadata and deduplication."""

    def __init__(self, catalog_path: str | Path | None = None,
                 dedup_window_s: float = 2.0) -> None:
        self.catalog_path = Path(catalog_path) if catalog_path else ERROR_CODES_PATH
        self.dedup_window_s = dedup_window_s
        self._catalog = json.loads(self.catalog_path.read_text(encoding="utf-8"))
        self._events: list[ErrorEvent] = []
        self._last_seen: dict[int, float] = {}
        self._counters: dict[int, int] = {}
        self._callbacks: list[Callable[[ErrorEvent], None]] = []

    # -- wiring ----------------------------------------------------------------

    def on_error(self, callback: Callable[[ErrorEvent], None]) -> None:
        """Register a callback (e.g. telemetry ERROR message, LED, buzzer)."""
        self._callbacks.append(callback)

    # -- reporting -------------------------------------------------------------

    def report(self, code: int, context: dict | None = None,
               now: float | None = None) -> ErrorEvent | None:
        """Report an error by catalog code.

        Returns the event (new or deduplicated) or None for unknown codes.
        Dedup: the same code within ``dedup_window_s`` increments its event
        instead of creating a new one.
        """
        entry = self._catalog.get("errors", {}).get(str(code))
        if entry is None:
            return None
        now = time.time() if now is None else now
        self._counters[code] = self._counters.get(code, 0) + 1

        last = self._last_seen.get(code)
        if last is not None and (now - last) <= self.dedup_window_s and self._events:
            for event in reversed(self._events):
                if event.code == code:
                    event.count += 1
                    self._last_seen[code] = now
                    return event

        event = ErrorEvent(
            code=code,
            component=entry["component"],
            severity=entry["severity"],
            summary=entry["summary"],
            timestamp_s=now,
            context=dict(context or {}))
        self._events.append(event)
        self._last_seen[code] = now
        for callback in self._callbacks:
            callback(event)
        return event

    # -- queries -------------------------------------------------------------

    @property
    def events(self) -> list[ErrorEvent]:
        return list(self._events)

    def counter(self, code: int) -> int:
        return self._counters.get(code, 0)

    def should_disarm(self) -> bool:
        """True when any reported event is flagged disarms=true."""
        disarming_codes = {
            int(code) for code, entry in self._catalog.get("errors", {}).items()
            if entry.get("disarms")}
        return any(event.code in disarming_codes for event in self._events)

    def summary_by_severity(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for event in self._events:
            counts[event.severity] = counts.get(event.severity, 0) + event.count
        return counts

    # -- export ---------------------------------------------------------------

    def to_dict(self) -> dict:
        return {"events": [
            {"code": e.code, "component": e.component, "severity": e.severity,
             "summary": e.summary, "timestamp_s": e.timestamp_s, "count": e.count,
             "context": e.context}
            for e in self._events]}


def load_error_catalog_csv(path: str | Path = ERROR_CATALOG_PATH) -> list[dict]:
    """Load the CSV catalog (kept in sync with error_codes.json)."""
    with Path(path).open("r", newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))
