"""Quadrotor physics engine: gravity, thrust, drag, wind, RK4 integration."""

from __future__ import annotations

import math

import numpy as np

from rigid_body_model import RigidBodyState, quaternion_derivative, quaternion_to_rotation

DEFAULTS = {
    "mass_kg": 1.934,
    "inertia": [0.021, 0.021, 0.038],
    "thrust_coefficient_n_per_rps2": 1.18e-5,
    "torque_coefficient_nm_per_rps2": 2.36e-7,
    "arm_length_m": 0.225,
    "max_motor_omega_rps": 1150.0,
    "gravity_mps2": 9.80665,
    "linear_drag_n_per_mps": 0.10,
    "quadratic_drag_n_per_mps2": 0.0,
    "wind_ned_mps": [0.0, 0.0, 0.0],
}


class PhysicsEngine:
    """13-state rigid-body quadrotor model, RK4 or semi-implicit Euler."""

    def __init__(self, parameters: dict | None = None,
                 integrator: str = "rk4") -> None:
        if integrator not in ("rk4", "euler"):
            raise ValueError(f"unknown integrator: {integrator}")
        self.p = dict(DEFAULTS)
        if parameters:
            self.p.update(parameters)
        self.integrator = integrator
        self.mass = float(self.p["mass_kg"])
        self.inertia = np.diag([float(v) for v in self.p["inertia"]])
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.kt = float(self.p["thrust_coefficient_n_per_rps2"])
        self.kq = float(self.p["torque_coefficient_nm_per_rps2"])
        self.gravity = np.array([0.0, 0.0, float(self.p["gravity_mps2"])])
        self.wind = np.array([float(v) for v in self.p["wind_ned_mps"]], dtype=float)

    # -- allocation ------------------------------------------------------------

    def _allocation_matrix(self) -> np.ndarray:
        r = float(self.p["arm_length_m"]) / math.sqrt(2.0)
        kt, kq = self.kt, self.kq
        #              w1 (FR)  w2 (BR)  w3 (BL)  w4 (FL)
        return np.array([
            [kt,      kt,      kt,      kt],        # thrust
            [-r * kt, -r * kt,  r * kt,  r * kt],   # roll torque
            [ r * kt, -r * kt, -r * kt,  r * kt],   # pitch torque
            [-kq,      kq,     -kq,      kq],        # yaw reaction torque
        ])

    def hover_motor_omegas(self) -> np.ndarray:
        """Motor speeds producing weight-compensating thrust."""
        return np.full(4, math.sqrt(self.mass * float(self.p["gravity_mps2"])
                                    / (4.0 * self.kt)))

    # -- dynamics --------------------------------------------------------------

    def derivatives(self, state: RigidBodyState,
                     motor_omegas: np.ndarray) -> RigidBodyState:
        """Time derivative of the 13-state (see module docstring)."""
        omegas = np.clip(np.asarray(motor_omegas, dtype=float), 0.0, None)
        wrench = self._allocation_matrix() @ (omegas * omegas)
        thrust, torque = float(wrench[0]), wrench[1:4]

        rotation = quaternion_to_rotation(state.quaternion)
        body_thrust = np.array([0.0, 0.0, -thrust])

        # Gravity + thrust + aerodynamic drag (air-relative velocity).
        accel = rotation @ body_thrust / self.mass + self.gravity
        relative = state.velocity - self.wind
        drag = -float(self.p["linear_drag_n_per_mps"]) * relative
        drag += -float(self.p["quadratic_drag_n_per_mps2"]) * relative * np.abs(relative)
        accel = accel + drag / self.mass

        omega = state.angular_velocity
        omegadot = self.inertia_inv @ (torque - np.cross(omega, self.inertia @ omega))

        derivative = RigidBodyState()
        derivative.position = state.velocity.copy()
        derivative.velocity = accel
        derivative.quaternion = quaternion_derivative(state.quaternion, omega)
        derivative.angular_velocity = omegadot
        return derivative

    # -- integration -------------------------------------------------------------

    def step(self, state: RigidBodyState, motor_omegas: np.ndarray,
             dt: float) -> RigidBodyState:
        """Advance one step with the configured integrator."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        if self.integrator == "euler":
            derivative = self.derivatives(state, motor_omegas)
            return state.apply(derivative, dt)
        # RK4 on the flat state vector.
        from integration_model import rk4_step

        def f(vec: np.ndarray) -> np.ndarray:
            return self.derivatives(
                RigidBodyState.from_vector(vec), motor_omegas).to_vector()

        next_vec = rk4_step(f, state.to_vector(), dt)
        return RigidBodyState.from_vector(next_vec)

    # -- diagnostics ---------------------------------------------------------------

    def kinetic_energy(self, state: RigidBodyState) -> float:
        return 0.5 * self.mass * float(state.velocity @ state.velocity) + \
            0.5 * float(state.angular_velocity @ self.inertia @ state.angular_velocity)

    def potential_energy(self, state: RigidBodyState) -> float:
        """Gravitational potential energy relative to z = 0 (up is -z)."""
        return -self.mass * float(self.p["gravity_mps2"]) * state.position[2]

    def total_energy(self, state: RigidBodyState) -> float:
        return self.kinetic_energy(state) + self.potential_energy(state)
