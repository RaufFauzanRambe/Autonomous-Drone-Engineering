"""Rigid-body state container and quaternion kinematics (FRD/NED)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class RigidBodyState:
    """Position/velocity in NED; quaternion [w,x,y,z] body->world; body rates."""

    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    quaternion: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))

    # -- serialisation --------------------------------------------------------

    def to_vector(self) -> np.ndarray:
        """Flat 13-vector [pos(3), vel(3), quat(4), omega(3)]."""
        return np.concatenate([self.position, self.velocity, self.quaternion,
                               self.angular_velocity])

    @classmethod
    def from_vector(cls, vec: np.ndarray) -> RigidBodyState:
        vec = np.asarray(vec, dtype=float).reshape(-1)
        if vec.size != 13:
            raise ValueError("state vector must have 13 elements")
        state = cls()
        state.position = vec[0:3].copy()
        state.velocity = vec[3:6].copy()
        quat = vec[6:10].copy()
        norm = np.linalg.norm(quat)
        state.quaternion = quat / (norm if norm > 0 else 1.0)
        state.angular_velocity = vec[10:13].copy()
        return state

    # -- operations ------------------------------------------------------------

    def apply(self, derivative: RigidBodyState, dt: float) -> RigidBodyState:
        """Explicit Euler step with quaternion renormalisation."""
        vec = self.to_vector() + derivative.to_vector() * dt
        return RigidBodyState.from_vector(vec)


def quaternion_normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    return q / norm if norm > 0.0 else np.array([1.0, 0.0, 0.0, 0.0])


def quaternion_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product a (x) b, both [w, x, y, z]."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quaternion_derivative(q: np.ndarray, omega_body: np.ndarray) -> np.ndarray:
    """dq/dt = 0.5 * q (x) [0, omega] for FRD body rates."""
    return 0.5 * quaternion_multiply(q, np.concatenate(([0.0], omega_body)))


def integrate_quaternion(q: np.ndarray, omega_body: np.ndarray, dt: float) -> np.ndarray:
    """Advance a quaternion by body rates over dt; returns a unit quaternion."""
    q = quaternion_normalize(q)
    dq = quaternion_derivative(q, omega_body)
    return quaternion_normalize(q + dq * dt)


def quaternion_to_rotation(q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation matrix from Hamilton quaternion [w,x,y,z]."""
    w, x, y, z = quaternion_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)],
        [2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)],
    ])


def quaternion_to_euler(q: np.ndarray) -> np.ndarray:
    """Quaternion -> (roll, pitch, yaw) [rad], intrinsic ZYX."""
    w, x, y, z = quaternion_normalize(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([roll, pitch, yaw])


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """(roll, pitch, yaw) [rad] -> Hamilton quaternion [w,x,y,z]."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def specific_force_body(accel_ned: np.ndarray, gravity_ned: np.ndarray,
                         rotation: np.ndarray) -> np.ndarray:
    """Accelerometer reading (specific force) for a true acceleration.

    f_body = R^T (a_world - g_world). A level, static vehicle reads
    (0, 0, -g) on the z axis (z down).
    """
    return rotation.T @ (np.asarray(accel_ned) - np.asarray(gravity_ned))
