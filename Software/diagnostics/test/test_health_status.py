"""Tests for the health monitor."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "health-monitoring"))

from health_status import (
    ComponentHealth,
    HealthMonitor,
    Severity,
    load_health_schema,
)

SCHEMA_PATH = Path(__file__).resolve().parents[1] / "health-monitoring" / "health_schema.json"


def test_severity_ladder():
    assert Severity.NOMINAL < Severity.DEGRADED < Severity.CRITICAL < Severity.FAILURE
    assert Severity.label(2) == "critical"


def test_empty_monitor_is_nominal():
    monitor = HealthMonitor()
    assert monitor.overall() == 0
    assert monitor.worst_components() == []


def test_worst_component_defines_overall():
    monitor = HealthMonitor()
    monitor.update("imu", Severity.NOMINAL)
    monitor.update("battery", Severity.DEGRADED)
    monitor.update("rc_link", Severity.NOMINAL)
    assert monitor.overall() == Severity.DEGRADED
    assert monitor.worst_components() == ["battery"]
    monitor.update("battery", Severity.NOMINAL)
    assert monitor.overall() == Severity.NOMINAL


def test_round_trip_through_json():
    monitor = HealthMonitor()
    monitor.update("imu", Severity.NOMINAL, "ok")
    monitor.update("estimator", Severity.CRITICAL, "innovation gate exceeded")
    restored = HealthMonitor.from_dict(monitor.to_dict())

    assert restored.overall() == Severity.CRITICAL
    imu = restored.get("imu")
    assert imu is not None and imu.severity == Severity.NOMINAL
    est = restored.get("estimator")
    assert est is not None and est.detail == "innovation gate exceeded"

    # The serialised form must satisfy the schema's required structure.
    data = json.loads(json.dumps(monitor.to_dict()))
    schema = load_health_schema()
    assert data["overall"] in schema["properties"]["overall"]["enum"]
    for component in data["components"]:
        assert component["severity"] in \
            schema["properties"]["components"]["items"]["properties"]["severity"]["enum"]


def test_schema_file_is_valid_json():
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    assert schema["required"] == ["overall", "components"]
