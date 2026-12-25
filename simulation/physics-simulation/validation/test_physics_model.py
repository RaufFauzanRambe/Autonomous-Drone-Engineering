"""Tests for the physics engine, rigid-body kinematics and integrators."""

import math
import sys
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1]
for sub in ("physics-engine", "rigid-body", "numerical-methods", "environment-physics"):
    sys.path.insert(0, str(BASE / sub))

from physics_model import PhysicsEngine                       # noqa: E402
from rigid_body_model import (                                 # noqa: E402
    RigidBodyState,
    euler_to_quaternion,
    integrate_quaternion,
    quaternion_derivative,
    quaternion_to_euler,
    quaternion_to_rotation,
    specific_force_body,
)
from integration_model import euler_step, integrate, rk4_step  # noqa: E402
from air_density_model import atmosphere, pressure_altitude_m  # noqa: E402
from gravity_model import gravity_mps2                        # noqa: E402


def make_engine(**overrides) -> PhysicsEngine:
    params = overrides.pop("params", None)
    engine = PhysicsEngine(params, **overrides)
    return engine


def test_hover_keeps_state_stationary():
    engine = make_engine()
    state = RigidBodyState(position=np.array([0.0, 0.0, -5.0]))
    omegas = engine.hover_motor_omegas()
    for _ in range(1000):                      # 2 s
        state = engine.step(state, omegas, 0.002)
    assert np.linalg.norm(state.position - np.array([0.0, 0.0, -5.0])) < 1e-3
    assert np.linalg.norm(state.velocity) < 1e-3


def test_free_fall_accelerates_at_g():
    engine = make_engine(params={"linear_drag_n_per_mps": 0.0})
    state = RigidBodyState(position=np.array([0.0, 0.0, -50.0]))
    dt = 0.002
    for _ in range(int(1.0 / dt)):
        state = engine.step(state, np.zeros(4), dt)
    assert abs(state.velocity[2] - engine.p["gravity_mps2"]) < 0.01
    # Falling 0.5*g*t^2 metres means z INCREASES in NED (z points down).
    assert abs(state.position[2] - (-50.0 + 0.5 * 9.80665)) < 0.01


def test_wind_pushes_the_vehicle():
    engine = make_engine(params={"wind_ned_mps": [5.0, 0.0, 0.0]})
    flying = RigidBodyState(position=np.array([0, 0, -20.0]))
    omegas = engine.hover_motor_omegas()
    for _ in range(int(2.0 / 0.002)):
        flying = engine.step(flying, omegas, 0.002)
    # Hovering in wind: linear drag accelerates the vehicle northward.
    assert flying.velocity[0] > 0.01
    assert abs(flying.velocity[2]) < 0.01      # vertical stays near hover


def test_hover_in_wind_still_works():
    """Both engines share hover speeds: no wind comparison sanity."""
    a, b = make_engine(), make_engine(params={"wind_ned_mps": [5.0, 0.0, 0.0]})
    assert np.allclose(a.hover_motor_omegas(), b.hover_motor_omegas())


def test_energy_is_conserved_in_free_fall():
    """Energy conservation applies to the drag-free model."""
    engine = make_engine(params={"linear_drag_n_per_mps": 0.0})
    state = RigidBodyState(position=np.array([0.0, 0.0, -500.0]))
    initial = engine.total_energy(state)
    for _ in range(int(10.0 / 0.002)):
        state = engine.step(state, np.zeros(4), 0.002)
    assert abs(engine.total_energy(state) - initial) / abs(initial) < 0.01


def test_euler_integrator_is_available():
    engine = make_engine(integrator="euler", params={"linear_drag_n_per_mps": 0.0})
    state = RigidBodyState(position=np.array([0.0, 0.0, -50.0]))
    for _ in range(500):                        # 1 s of free fall
        state = engine.step(state, np.zeros(4), 0.002)
    assert abs(state.velocity[2] - 9.80665) < 0.05


def test_drag_dissipates_energy():
    """With drag enabled, free fall loses energy (physical sanity)."""
    engine = make_engine()                      # drag 0.10 N per m/s
    state = RigidBodyState(position=np.array([0.0, 0.0, -500.0]))
    initial = engine.total_energy(state)
    for _ in range(int(10.0 / 0.002)):
        state = engine.step(state, np.zeros(4), 0.002)
    assert engine.total_energy(state) < initial - 1.0   # meaningful loss


def test_quaternion_integration_preserves_norm_and_spins_yaw():
    q = euler_to_quaternion(0.0, 0.0, 0.0)
    omega = np.array([0.0, 0.0, 0.5])         # yaw rate rad/s
    dt = 0.001
    for _ in range(1000):                      # 1 s -> yaw = 0.5 rad
        q = integrate_quaternion(q, omega, dt)
    assert abs(np.linalg.norm(q) - 1.0) < 1e-9
    roll, pitch, yaw = quaternion_to_euler(q)
    assert abs(yaw - 0.5) < 1e-3
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9


def test_specific_force_of_static_vehicle():
    """Level, static vehicle -> accelerometer reads (0, 0, -g)."""
    rotation = quaternion_to_rotation(euler_to_quaternion(0.0, 0.0, 0.0))
    gravity = np.array([0.0, 0.0, 9.80665])
    f = specific_force_body(np.zeros(3), gravity, rotation)
    assert np.allclose(f, [0.0, 0.0, -9.80665], atol=1e-9)


def test_rk4_beats_euler_on_exponential_decay():
    """Integrate x' = -x: RK4 error must be far below Euler's."""
    f = lambda x: -x                      # noqa: E731
    x_exact = math.exp(-0.1)
    dt = 0.1
    x_euler = euler_step(f, np.array([1.0]), dt)
    x_rk4 = rk4_step(f, np.array([1.0]), dt)
    assert abs(x_rk4[0] - x_exact) < abs(x_euler[0] - x_exact)
    assert x_rk4[0] - x_exact < 1e-6


def test_integrate_lands_on_t1_and_rejects_bad_args():
    f = lambda x: np.ones_like(x)         # noqa: E731
    times, states = integrate(f, np.zeros(2), 0.0, 0.5, 0.2)
    assert times == [0.0, 0.2, 0.4, 0.5]
    assert abs(states[-1][0] - 0.5) < 1e-6     # integral of 1 = 0.5 (RK4)
    for bad_args in ((np.zeros(2), 0.0, 0.5, 0.0),    # dt <= 0
                     (np.zeros(2), 1.0, 0.5, 0.1)):  # t1 < t0
        try:
            integrate(f, *bad_args)
            raised = False
        except ValueError:
            raised = True
        assert raised


def test_isa_atmosphere_values():
    sea = atmosphere(0.0)
    assert abs(sea["temperature_k"] - 288.15) < 1e-6
    assert abs(sea["pressure_pa"] - 101325.0) < 1.0
    assert abs(sea["density_kgm3"] - 1.225) < 0.001
    at_1k = atmosphere(1000.0)
    assert abs(at_1k["temperature_k"] - 281.65) < 0.01
    assert abs(at_1k["pressure_pa"] - 89875.0) < 50.0
    # Inverse: pressure altitude round trip.
    assert abs(pressure_altitude_m(at_1k["pressure_pa"]) - 1000.0) < 0.5


def test_gravity_model_values():
    assert 9.78 < gravity_mps2(0.0) < 9.79          # equator
    assert 9.83 < gravity_mps2(90.0) < 9.84         # pole
    mid = gravity_mps2(45.0)
    assert 9.80 < mid < 9.82
    assert gravity_mps2(45.0, 1000.0) < mid        # decreases with altitude
