"""Tests for the ADE-450 vehicle model."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "models"))

from system_model import QuadrotorModel, QuadrotorParameters
from state_model import DroneState, euler_to_quaternion, quaternion_to_euler


def make_model():
    return QuadrotorModel(QuadrotorParameters())


def test_hover_omega_produces_weight_thrust():
    model = make_model()
    p = model.params
    omegas = model.hover_motor_omegas()
    thrust, torque = model.thrust_and_torque(omegas)
    weight = p.mass_kg * p.gravity_mps2
    assert abs(thrust - weight) < 1e-9 * weight
    # Equal speeds -> no residual torque in any axis.
    assert np.allclose(torque, 0.0, atol=1e-9)


def test_allocation_round_trip():
    model = make_model()
    wrench = np.array([10.0, 0.4, -0.3, 0.02])
    omegas = model.solve_allocation(wrench[0], wrench[1:4])
    assert omegas.shape == (4,)
    assert np.all(omegas >= 0.0)
    thrust, torque = model.thrust_and_torque(omegas)
    assert abs(thrust - wrench[0]) < 1e-6
    assert np.allclose(torque, wrench[1:4], atol=1e-6)


def test_allocation_respects_motor_limits():
    model = make_model()
    p = model.params
    # Request far more than the motors can deliver.
    omegas = model.solve_allocation(p.max_total_thrust * 2.0, np.zeros(3))
    assert np.all(omegas <= p.max_motor_omega + 1e-6)


def test_free_fall_acceleration():
    """Zero motor speed, level attitude -> pure gravity acceleration."""
    model = make_model()
    state = DroneState()
    d = model.derivatives(state, np.zeros(4))
    assert np.allclose(d.position_ned, 0.0)                      # velocity is zero
    assert np.allclose(d.velocity_ned, [0.0, 0.0, model.params.gravity_mps2], atol=1e-12)
    assert np.allclose(d.angular_velocity_body, 0.0, atol=1e-12)  # no torques


def test_thrust_direction_is_body_up():
    """At level attitude thrust must accelerate upward (NED -z)."""
    model = make_model()
    state = DroneState()
    state.attitude.set_euler(0.0, 0.0, 0.0)
    thrust = model.params.mass_kg * model.params.gravity_mps2
    omegas = model.solve_allocation(thrust * 2.0, np.zeros(3))
    d = model.derivatives(state, omegas)
    # gravity (+g) minus thrust (2g) -> net -g (upward).
    assert d.velocity_ned[2] < -1.0


def test_euler_quaternion_round_trip():
    for euler in [(0.1, -0.2, 0.3), (1.4, 0.0, -3.0), (0.0, 0.0, 3.1)]:
        q = euler_to_quaternion(*euler)
        assert abs(np.linalg.norm(q) - 1.0) < 1e-12
        back = quaternion_to_euler(q)
        assert np.allclose(back, euler, atol=1e-9)


def test_hover_integration_is_stationary():
    """Integrating at exact hover keeps the vehicle in place (1 s)."""
    model = make_model()
    state = DroneState()
    omegas = model.hover_motor_omegas()
    dt = 0.002
    for _ in range(500):
        d = model.derivatives(state, omegas)
        state = model.integrate_state(state, d, dt)
    assert abs(state.position_ned[2]) < 5e-3
    assert np.linalg.norm(state.velocity_ned) < 5e-3
