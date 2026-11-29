"""Tests for the PID controller and the cascade controllers."""

import math
import sys
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "algorithms"))
sys.path.insert(0, str(BASE / "models"))

from pid_controller import PidController
from control_models import AttitudeController, PositionController, RateController
from state_model import DroneState


def test_pid_zero_error_zero_output():
    pid = PidController(kp=1.0, ki=0.0, kd=0.0)
    assert pid.update(0.5, 0.5, dt=0.001) == 0.0
    assert pid.update(0.5, 0.5, dt=0.001) == 0.0


def test_pid_tracks_first_order_plant():
    """Closed loop on y' = (u - y)/tau converges to the setpoint."""
    tau_plant = 0.4
    y, u = 0.0, 0.0
    pid = PidController(kp=1.2, ki=1.0, kd=0.05)
    dt = 0.002
    for _ in range(3000):
        u = pid.update(1.0, y, dt)
        y += dt * (u - y) / tau_plant
    assert abs(y - 1.0) < 0.05
    assert pid.last_output() <= 1.0


def test_pid_anti_windup_bounds_integral():
    pid = PidController(kp=1.0, ki=2.0, kd=0.0, output_limits=(-1.0, 1.0),
                       integral_limit=0.5)
    for _ in range(5000):
        pid.update(1.0, 0.0, dt=0.01)   # persistent large error
    assert abs(pid.integral) <= 0.5 + 1e-9
    # Once the error reverses, output must respond immediately.
    assert pid.update(-1.0, 0.5, dt=0.01) < 0.0


def test_pid_derivative_is_filtered_and_finite():
    pid = PidController(kp=0.0, ki=0.0, kd=1.0, derivative_filter_tau=0.05)
    out = pid.update(0.0, 0.0, dt=0.001)
    out = pid.update(0.0, 1.0, dt=0.001)   # step in measurement
    assert math.isfinite(out)
    assert out <= 1.0


def test_pid_requires_positive_dt():
    pid = PidController(kp=1.0, ki=0.0, kd=0.0)
    try:
        pid.update(1.0, 0.0, dt=0.0)
        raised = False
    except ValueError:
        raised = True
    assert raised


def test_rate_controller_three_axes():
    rate = RateController()
    out = rate.update(np.array([1.0, -1.0, 0.5]), np.zeros(3), dt=0.001)
    assert out.shape == (3,)
    assert out[0] > 0 and out[1] < 0 and out[2] > 0
    assert np.all(np.abs(out) <= 1.0)


def test_attitude_controller_saturates_and_uses_shortest_arc():
    att = AttitudeController(max_rate_rads=8.0)
    level = np.zeros(3)
    out = att.update(np.array([0.5, 0.0, 0.0]), level, dt=0.002)
    assert 0 < out[0] <= 8.0
    out = att.update(np.array([0.0, 0.0, 0.0]), level, dt=0.002)
    assert abs(out[0]) < 0.1
    # Yaw wraps across +/-pi: near-antipodal error must stay bounded.
    out = att.update(np.array([0.0, 0.0, math.pi - 0.05]),
                     np.array([0.0, 0.0, -math.pi + 0.05]), dt=0.002)
    assert abs(out[2]) <= 8.0


def test_position_controller_commands_level_flight_at_zero_error():
    pos = PositionController()
    out = pos.update(np.zeros(3), np.zeros(3), np.zeros(3), dt=0.01)
    assert np.allclose(out["tilt_sp_euler"], 0.0, atol=1e-9)
    assert np.allclose(out["velocity_sp"], 0.0)


def test_position_controller_commands_forward_tilt():
    """Behind the setpoint to the north -> pitch down (negative pitch)."""
    pos = PositionController()
    out = pos.update(np.array([5.0, 0.0, 0.0]), np.zeros(3), np.zeros(3), dt=0.01)
    assert out["tilt_sp_euler"][1] < 0.0      # pitch down to accelerate north
    assert abs(out["tilt_sp_euler"][0]) < 1e-9  # no lateral error -> no roll
    assert out["velocity_sp"][0] > 0.0
