"""Quadrotor vehicle model: allocation, forces/torques and state derivatives.

Motor numbering (X configuration, viewed from above, +x forward, +y right):

    4 (FL)      1 (FR)
        \\      //
         \\    //
         //    \\\\
        //      \\\\
    3 (BL)      2 (BR)

Spin directions: 1 and 3 clockwise, 2 and 4 counter-clockwise (viewed from
above), so the reaction torques cancel at hover.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from state_model import DroneState, quaternion_derivative


@dataclass
class QuadrotorParameters:
    """Physical parameters of the ADE-450 (source: drone-models YAML)."""

    mass_kg: float = 1.934
    inertia_xx: float = 0.021    # kg*m^2
    inertia_yy: float = 0.021
    inertia_zz: float = 0.038
    thrust_coefficient: float = 1.18e-5   # N per (rad/s)^2
    torque_coefficient: float = 2.36e-7   # N*m per (rad/s)^2 (reaction)
    arm_length_m: float = 0.225           # CoG to motor axis
    max_motor_omega: float = 1150.0       # rad/s (~11000 rpm)
    drag_linear: float = 0.10             # N per (m/s)
    gravity_mps2: float = 9.80665

    @property
    def inertia_matrix(self) -> np.ndarray:
        return np.diag([self.inertia_xx, self.inertia_yy, self.inertia_zz])

    @property
    def max_total_thrust(self) -> float:
        return 4.0 * self.thrust_coefficient * self.max_motor_omega ** 2


class QuadrotorModel:
    """Rigid-body quadrotor model with X-configuration allocation."""

    def __init__(self, params: QuadrotorParameters | None = None) -> None:
        self.params = params or QuadrotorParameters()
        self._M = self._allocation_matrix()

    # -- allocation ------------------------------------------------------

    def _allocation_matrix(self) -> np.ndarray:
        """Map motor speed squared [w1^2..w4^2] to [thrust, tau_x, tau_y, tau_z]."""
        p = self.params
        r = p.arm_length_m / math.sqrt(2.0)  # X-configuration arm projections
        kt, kq = p.thrust_coefficient, p.torque_coefficient
        #              w1 (FR)  w2 (BR)  w3 (BL)  w4 (FL)
        return np.array([
            [kt,      kt,      kt,      kt],       # total thrust (body -z)
            [-r * kt, -r * kt,  r * kt,  r * kt],  # tau_x: roll (left/right)
            [ r * kt, -r * kt, -r * kt,  r * kt],  # tau_y: pitch (front/rear)
            [-kq,      kq,     -kq,      kq],       # tau_z: yaw reaction torque
        ])

    def solve_allocation(self, thrust_n: float, torque: np.ndarray) -> np.ndarray:
        """Invert the allocation: desired wrench -> 4 motor speeds [rad/s].

        Torque is in the body frame [tau_x, tau_y, tau_z] (N*m). Result is
        clipped to [0, max_motor_omega] and rescaled to preserve thrust.
        """
        wrench = np.array([thrust_n, torque[0], torque[1], torque[2]])
        omega_sq = np.linalg.solve(self._M, wrench)
        cap = self.params.max_motor_omega ** 2
        omega_sq = np.clip(omega_sq, 0.0, cap)
        if np.max(omega_sq) >= cap - 1e-9:  # saturated: re-balance, thrust first
            wrench[0] *= 0.95
            return self.solve_allocation(*wrench_to_args(wrench))
        return np.sqrt(omega_sq)

    def thrust_and_torque(self, motor_omegas: np.ndarray) -> tuple[float, np.ndarray]:
        """Motor speeds [rad/s] -> (total thrust [N], body torque [N*m])."""
        omega_sq = np.square(np.asarray(motor_omegas, dtype=float))
        wrench = self._M @ omega_sq
        return float(wrench[0]), wrench[1:4]

    # -- dynamics --------------------------------------------------------

    def hover_motor_omegas(self) -> np.ndarray:
        """Motor speeds that produce exactly weight-compensating thrust."""
        p = self.params
        return np.full(4, math.sqrt(p.mass_kg * p.gravity_mps2 / (4.0 * p.thrust_coefficient)))

    def derivatives(self, state: DroneState, motor_omegas: np.ndarray,
                     wind_ned: np.ndarray | None = None) -> DroneState:
        """Time derivative of the state; NED world, FRD body, z down."""
        p = self.params
        thrust, torque = self.thrust_and_torque(motor_omegas)
        q = state.attitude.quaternion
        rot = quaternion_to_rotation(q)

        # Thrust acts along body -z (up), gravity +z (down, NED).
        accel = rot @ np.array([0.0, 0.0, -thrust]) / p.mass_kg
        accel = accel + np.array([0.0, 0.0, p.gravity_mps2])

        # Aerodynamic drag against the air-relative velocity.
        rel = state.velocity_ned - (np.zeros(3) if wind_ned is None else np.asarray(wind_ned))
        drag = -p.drag_linear * rel
        accel = accel + drag / p.mass_kg

        inertia = p.inertia_matrix
        omega = state.angular_velocity_body
        omegadot = np.linalg.solve(inertia, torque - np.cross(omega, inertia @ omega))

        d = DroneState()
        d.position_ned = state.velocity_ned.copy()
        d.velocity_ned = accel
        d.angular_velocity_body = omegadot
        d.attitude.quaternion = quaternion_derivative(q, omega)
        return d

    # -- helpers ---------------------------------------------------------

    @staticmethod
    def integrate_state(state: DroneState, derivative: DroneState, dt: float) -> DroneState:
        """Explicit Euler integration step with quaternion renormalisation."""
        vec = state.as_vector() + derivative.as_vector() * dt
        return DroneState.from_vector(vec)


def wrench_to_args(wrench: np.ndarray):
    """Utility used by solve_allocation rescaling."""
    return float(wrench[0]), wrench[1:4]


def quaternion_to_rotation(q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation matrix from Hamilton quaternion [w,x,y,z]."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)],
        [2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)],
    ])
