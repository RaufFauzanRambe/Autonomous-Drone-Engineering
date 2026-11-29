"""Flight state containers shared by the control stack.

Conventions:
  * World frame: NED (North-East-Down).
  * Body frame: FRD (Front-Right-Down).
  * Quaternions: Hamilton [w, x, y, z], body-to-world rotation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class AttitudeState:
    """Attitude representation: quaternion plus Euler angles (rad)."""

    quaternion: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def set_euler(self, roll: float, pitch: float, yaw: float) -> None:
        self.roll, self.pitch, self.yaw = roll, pitch, yaw
        self.quaternion = euler_to_quaternion(roll, pitch, yaw)


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Euler (ZYX intrinsic: yaw-pitch-roll) to Hamilton quaternion [w,x,y,z]."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def quaternion_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    """Hamilton quaternion [w,x,y,z] -> (roll, pitch, yaw) in radians."""
    w, x, y, z = q / np.linalg.norm(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quaternion_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product a (x) b."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quaternion_derivative(q: np.ndarray, omega_body: np.ndarray) -> np.ndarray:
    """dq/dt = 0.5 * q (x) [0, omega] for body rates omega [rad/s]."""
    omega_q = np.array([0.0, omega_body[0], omega_body[1], omega_body[2]])
    return 0.5 * quaternion_multiply(q, omega_q)


@dataclass
class DroneState:
    """Complete 12-DoF flight state of the vehicle."""

    position_ned: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity_ned: np.ndarray = field(default_factory=lambda: np.zeros(3))
    attitude: AttitudeState = field(default_factory=AttitudeState)
    angular_velocity_body: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def as_vector(self) -> np.ndarray:
        """Flat 13-vector [pos(3), vel(3), quat(4), omega(3)]."""
        return np.concatenate([
            self.position_ned, self.velocity_ned, self.attitude.quaternion,
            self.angular_velocity_body,
        ])

    @classmethod
    def from_vector(cls, vec: np.ndarray) -> DroneState:
        vec = np.asarray(vec, dtype=float)
        state = cls()
        state.position_ned = vec[0:3].copy()
        state.velocity_ned = vec[3:6].copy()
        q = vec[6:10] / np.linalg.norm(vec[6:10])
        state.attitude.quaternion = q
        state.attitude.roll, state.attitude.pitch, state.attitude.yaw = quaternion_to_euler(q)
        state.angular_velocity_body = vec[10:13].copy()
        return state


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
