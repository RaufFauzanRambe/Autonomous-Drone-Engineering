"""Tests for the filtering stack."""

import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "filtering"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "acquisition"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interfaces"))

from moving_average import MovingAverage
from low_pass_filter import LowPassFilter
from kalman_filter import LinearKalmanFilter, PositionVelocityFilter
from sensor_data import SensorType, make_imu_sample
from sensor_reader import SensorReader


def test_moving_average_constant_is_constant():
    ma = MovingAverage(window=8)
    for _ in range(20):
        assert ma.update(5.0) == 5.0


def test_moving_average_converges():
    ma = MovingAverage(window=4)
    for value in (0.0, 0.0, 0.0, 0.0):
        ma.update(value)
    assert ma.full
    avg = ma.update(4.0)              # window becomes [0, 0, 0, 4]
    assert abs(avg - 1.0) < 1e-12
    ma.reset()
    assert ma.count == 0 and ma.average == 0.0


def test_moving_average_rejects_bad_window():
    try:
        MovingAverage(window=0)
        raised = False
    except ValueError:
        raised = True
    assert raised


def test_low_pass_passes_constant_and_attenuates():
    lpf = LowPassFilter(cutoff_hz=30.0)
    out = lpf.update(2.0, dt=0.001)      # first sample passes through
    assert out == 2.0
    for _ in range(2000):
        out = lpf.update(2.0, dt=0.001)
    assert abs(out - 2.0) < 1e-9

    # A 100 Hz oscillation at 30 Hz cutoff is attenuated (>6 dB).
    lpf = LowPassFilter(cutoff_hz=30.0)
    dt = 0.0005
    for i in range(4000):
        x = math.sin(2 * math.pi * 100.0 * i * dt)
        out = lpf.update(x, dt=dt)
    assert abs(out) < 0.4                # raw amplitude is 1.0


def test_low_pass_alpha_is_sane():
    lpf = LowPassFilter(cutoff_hz=100.0)
    assert 0.0 < lpf.static_alpha(0.001) < 1.0
    assert lpf.static_alpha(0.0) == 0.0


def test_scalar_kalman_converges():
    """KF tracking a constant value beats raw noisy measurements."""
    rng = np.random.default_rng(42)
    truth, sigma = 3.0, 1.0
    F, H = np.array([[1.0]]), np.array([[1.0]])
    Q, R = np.array([[1e-6]]), np.array([[sigma ** 2]])
    kf = LinearKalmanFilter(np.zeros(1), np.array([[100.0]]))
    errors_kf, errors_raw = [], []
    for _ in range(300):
        z = truth + rng.normal(0, sigma)
        kf.predict(F, Q)
        kf.update(np.array([z]), H, R)
        errors_kf.append(kf.x[0] - truth)
        errors_raw.append(z - truth)
    assert np.sqrt(np.mean(np.square(errors_kf))) < \
        0.5 * np.sqrt(np.mean(np.square(errors_raw)))


def test_position_velocity_filter_tracks_ramp():
    """Constant-velocity trajectory tracked from noisy position fixes."""
    rng = np.random.default_rng(7)
    filt = PositionVelocityFilter(pos_sigma=0.5)
    dt = 0.01
    truth_p = np.zeros(3)
    truth_v = np.array([1.0, -0.5, 0.0])
    for step in range(400):
        filt.predict(np.zeros(3), dt)
        truth_p = truth_p + truth_v * dt
        if step % 10 == 0:
            filt.update_position(truth_p + rng.normal(0, 0.5, 3))
    assert np.linalg.norm(filt.position - truth_p) < 0.5
    assert np.linalg.norm(filt.velocity - truth_v) < 0.1


def test_sensor_reader_dispatches_and_counts():
    seen = []
    reader = SensorReader(SensorType.IMU, source=lambda: make_imu_sample(0, 0, -9.8, 0, 0, 0),
                          rate_hz=500.0)
    reader.on_sample(seen.append)
    reader.start()
    steps = 0
    while len(seen) < 5 and steps < 100:
        steps += 1
        time.sleep(0.005)
    reader.stop()
    assert len(seen) >= 5
    assert reader.samples_read >= 5
    assert not reader.running
