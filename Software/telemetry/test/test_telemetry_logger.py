"""Tests for the telemetry logger and exporter."""

import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaces"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data-management"))

from telemetry_message import TelemetryMessage
from telemetry_logger import TelemetryLogger
from telemetry_exporter import TelemetryExporter


def make_messages(n):
    return [TelemetryMessage.attitude(0.01 * i, -0.02, 0.3, timestamp_ms=10 * i,
                                       seq=i, message_id=i)
            for i in range(n)]


def test_logger_ring_buffer_and_drop_count():
    logger = TelemetryLogger(ring_size=8)
    for msg in make_messages(20):
        logger.log(msg)
    assert len(logger) == 8                  # ring keeps the latest 8
    assert logger.count == 20
    assert logger.dropped == 12
    assert logger.messages()[-1].seq == 19
    assert len(logger.messages(type_filter="ATTITUDE")) == 8
    assert logger.messages(type_filter="BATTERY") == []


def test_logger_csv_round_trip(tmp_path):
    path = tmp_path / "telemetry.csv"
    messages = make_messages(10) + [
        TelemetryMessage.battery(15.8, 29.5, 80.0, timestamp_ms=999, seq=0)
    ]
    with TelemetryLogger(path=path) as logger:
        for msg in messages:
            logger.log(msg)

    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 11
    assert rows[0]["type"] == "ATTITUDE"
    assert rows[-1]["type"] == "BATTERY"
    assert int(rows[-1]["timestamp_ms"]) == 999


def test_exporter_filter_and_summary(tmp_path):
    path = tmp_path / "telemetry.csv"
    with TelemetryLogger(path=path) as logger:
        for i, voltage in enumerate([16.8, 16.4, 16.0, 15.6, 15.2]):
            logger.log(TelemetryMessage.battery(voltage, 20.0, 90 - 10 * i,
                                                timestamp_ms=100 * i, seq=i))

    exporter = TelemetryExporter()
    assert exporter.load_csv(path) == 5
    assert len(exporter.filter("BATTERY")) == 5
    assert len(exporter.filter("ATTITUDE")) == 0
    assert len(exporter.filter("BATTERY", time_range_ms=(100, 300))) == 3

    summary = exporter.summary("BATTERY", field="voltage_v")
    assert summary["count"] == 5
    assert summary["min"] == 15.2
    assert summary["max"] == 16.8
    assert abs(summary["mean"] - (16.8 + 16.4 + 16.0 + 15.6 + 15.2) / 5) < 1e-9

    out = tmp_path / "batteries.json"
    assert exporter.to_json(out, type_name="BATTERY") == 5
    assert out.exists()


def test_logger_rejects_bad_ring_size():
    try:
        TelemetryLogger(ring_size=0)
        raised = False
    except ValueError:
        raised = True
    assert raised
