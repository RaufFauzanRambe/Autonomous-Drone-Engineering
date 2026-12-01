"""Tests for the error reporter and catalog consistency."""

import csv
import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "error-management"))

from error_reporter import (
    ERROR_CATALOG_PATH,
    ErrorEvent,
    ErrorReporter,
    load_error_catalog_csv,
)

CODES_JSON = BASE / "error-management" / "error_codes.json"


def test_report_known_code():
    reporter = ErrorReporter()
    event = reporter.report(1001, context={"bus": "spi1"})
    assert event is not None
    assert event.component == "imu"
    assert event.severity == "critical"
    assert reporter.counter(1001) == 1


def test_unknown_code_ignored():
    reporter = ErrorReporter()
    assert reporter.report(99999) is None
    assert reporter.events == []


def test_dedup_within_window():
    reporter = ErrorReporter(dedup_window_s=2.0)
    reporter.report(5001, now=0.0)
    reporter.report(5001, now=0.5)
    reporter.report(5001, now=1.0)
    assert len(reporter.events) == 1
    assert reporter.events[0].count == 3
    assert reporter.counter(5001) == 3

    # Outside the window a new event starts.
    reporter.report(5001, now=10.0)
    assert len(reporter.events) == 2
    assert reporter.events[0].count == 3
    assert reporter.events[1].count == 1


def test_disarm_flag():
    reporter = ErrorReporter()
    reporter.report(4001)          # rc link lost: no disarm flag
    assert not reporter.should_disarm()
    reporter.report(1002)          # imu timeout: disarms
    assert reporter.should_disarm()


def test_callbacks_fire():
    seen = []
    reporter = ErrorReporter()
    reporter.on_error(seen.append)
    reporter.report(2001)
    assert len(seen) == 1
    assert seen[0].code == 2001


def test_catalog_json_and_csv_are_consistent():
    json_catalog = json.loads(CODES_JSON.read_text(encoding="utf-8"))
    json_codes = {code: entry for code, entry in json_catalog["errors"].items()}
    csv_rows = {row["code"]: row for row in load_error_catalog_csv()}
    assert set(json_codes.keys()) == set(csv_rows.keys())
    for code, entry in json_codes.items():
        assert csv_rows[code]["component"] == entry["component"]
        assert csv_rows[code]["severity"] == entry["severity"]
        assert csv_rows[code]["disarms"] == ("yes" if entry["disarms"] else "no")

    # And the default CSV path resolves to the same file.
    assert ERROR_CATALOG_PATH.name == "error_catalog.csv"
    assert len(csv_rows) == 14


def test_severity_summary():
    reporter = ErrorReporter()
    reporter.report(5001, now=0.0)
    reporter.report(5001, now=0.2)   # dedup
    reporter.report(1001, now=0.4)
    summary = reporter.summary_by_severity()
    assert summary["warning"] == 2
    assert summary["critical"] == 1
