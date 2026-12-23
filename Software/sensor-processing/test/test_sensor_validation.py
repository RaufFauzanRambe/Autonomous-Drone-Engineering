"""Tests for sensor validation and data quality."""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "validation"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaces"))

from sensor_data import SensorSample, SensorType, make_imu_sample
from sensor_validation import (
    FreshnessCheck,
    RangeCheck,
    SensorValidator,
    StuckValueCheck,
)
from data_quality import QualityClass, QualityScorer


def test_range_check_flags_out_of_range():
    check = RangeCheck(minimums={"ax": -20.0, "az": -20.0}, maximums={"ax": 20.0, "az": 20.0})
    validator = SensorValidator(SensorType.IMU, [check])
    report = validator.validate(make_imu_sample(0.1, 0.0, -9.8, 0, 0, 0))
    assert report.ok
    report = validator.validate(make_imu_sample(30.0, 0.0, -9.8, 0, 0, 0))
    assert not report.ok


def test_freshness_check_flags_stale_sample():
    validator = SensorValidator(SensorType.IMU, [FreshnessCheck(max_age_s=0.1)])
    now = time.time()
    fresh = make_imu_sample(0, 0, -9.8, 0, 0, 0, timestamp_s=now - 0.01)
    assert validator.validate(fresh, now=now).ok
    stale = make_imu_sample(0, 0, -9.8, 0, 0, 0, timestamp_s=now - 5.0)
    assert not validator.validate(stale, now=now).ok


def test_stuck_value_check_needs_window():
    validator = SensorValidator(SensorType.IMU, [StuckValueCheck(window=8)])
    # A real sensor has noise on every channel: 8 distinct samples -> no fault.
    for i in range(8):
        report = validator.validate(
            make_imu_sample(0.001 * i, 0.002 * i, -9.8 + 0.001 * i,
                            1e-4 * i, -1e-4 * i, 2e-4 * i))
    assert report.ok
    # A stuck sensor: identical samples -> fault once the window fills.
    stuck_validator = SensorValidator(SensorType.IMU, [StuckValueCheck(window=8)])
    for _ in range(8):
        report = stuck_validator.validate(make_imu_sample(1.0, 2.0, -9.8, 0, 0, 0))
    assert not report.ok
    assert stuck_validator.faults_seen >= 1


def test_validator_rejects_wrong_sensor():
    validator = SensorValidator(SensorType.GPS, [])
    report = validator.validate(make_imu_sample(0, 0, -9.8, 0, 0, 0))
    assert not report.ok


def test_quality_scorer_classifies():
    scorer = QualityScorer(expected_channels=["ax", "ay", "az"], window=16)
    for i in range(16):                      # small but non-zero variation
        sample = make_imu_sample(0.1 + 1e-3 * i, -0.2 + 0.5e-3 * i, -9.8 + 0.2e-3 * i,
                                  0, 0, 0)
        report = scorer.update(sample)
    assert report.quality == QualityClass.GOOD
    assert report.completeness == 1.0

    # Missing channel -> completeness < 1 and BAD class.
    broken = SensorSample(sensor=SensorType.IMU, timestamp_s=time.time(),
                          values={"ax": 0.1}, valid=True)
    for _ in range(4):
        report = scorer.update(broken)
    assert report.quality == QualityClass.BAD
    assert report.completeness < 1.0


def test_quality_scorer_detects_spike():
    scorer = QualityScorer(expected_channels=["az"], window=32, z_threshold=4.0)
    rng_values = [0.0] * 31
    for _ in rng_values:
        scorer.update(SensorSample(sensor=SensorType.IMU, timestamp_s=time.time(),
                                    values={"az": 0.0}))
    report = scorer.update(SensorSample(sensor=SensorType.IMU, timestamp_s=time.time(),
                                         values={"az": 100.0}))
    assert report.max_z_score > 4.0
    assert report.quality == QualityClass.SUSPECT
