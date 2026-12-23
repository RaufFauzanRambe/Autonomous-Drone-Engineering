"""Export telemetry CSV logs to JSON, filtered subsets and summaries."""

from __future__ import annotations

import csv
import json
from pathlib import Path


class TelemetryExporter:
    """Reads logger CSV output and produces derived artifacts."""

    COLUMNS = ["timestamp_ms", "type", "message_id", "seq", "payload_json"]

    def __init__(self) -> None:
        self.records: list[dict] = []

    # -- ingestion ------------------------------------------------------------

    def load_csv(self, path: str | Path) -> int:
        """Load a logger CSV; returns the record count."""
        with Path(path).open("r", newline="", encoding="utf-8") as handle:
            reader = csv.DictReader(handle)
            self.records = []
            for row in reader:
                self.records.append({
                    "timestamp_ms": int(row["timestamp_ms"]),
                    "type": row["type"],
                    "message_id": int(row["message_id"]),
                    "seq": int(row["seq"]),
                    "payload": json.loads(row["payload_json"]),
                })
        return len(self.records)

    # -- selection ---------------------------------------------------------

    def filter(self, type_name: str, time_range_ms: tuple[int, int] | None = None
               ) -> list[dict]:
        """Records of one type, optionally within [t0, t1] ms."""
        result = [r for r in self.records if r["type"] == type_name]
        if time_range_ms is not None:
            lo, hi = time_range_ms
            result = [r for r in result if lo <= r["timestamp_ms"] <= hi]
        return result

    # -- export ---------------------------------------------------------------

    def to_json(self, path: str | Path, type_name: str | None = None) -> int:
        records = self.records if type_name is None else self.filter(type_name)
        Path(path).write_text(json.dumps(records, indent=2), encoding="utf-8")
        return len(records)

    def summary(self, type_name: str, field: str | None = None) -> dict:
        """Per-type statistics over a payload field.

        ``field`` selects a field inside the payload section (e.g.
        "voltage_v" for BATTERY); when omitted the first numeric field of
        the section is used (depends on serialisation order - prefer the
        explicit form).
        """
        records = self.filter(type_name)
        if not records:
            return {"type": type_name, "count": 0}
        values: list[float] = []
        for record in records:
            for section in record["payload"].values():
                if not isinstance(section, dict):
                    continue
                if field is not None:
                    value = section.get(field)
                    if isinstance(value, (int, float)) and not isinstance(value, bool):
                        values.append(float(value))
                else:
                    numeric = [v for v in section.values()
                               if isinstance(v, (int, float)) and not isinstance(v, bool)]
                    if numeric:
                        values.append(float(numeric[0]))
                break
        if not values:
            return {"type": type_name, "count": len(records)}
        return {
            "type": type_name,
            "count": len(records),
            "min": min(values),
            "max": max(values),
            "mean": sum(values) / len(values),
        }
