"""Cascade controllers for the ADE-450: rate, attitude, position.

Each controller wraps one or more :class:`PidController` instances and
enforces the saturation limits from ``configuration/control_parameters.yaml``.
"""

from __future__ import annotations

import math

import numpy as np

from pid_controller import PidController
from state_model import wrap_angle


class RateController:
    """Inner loop (1 kHz): body-rate error -> normalised torque commands."""

    def __init__(self, gains=None) -> None:
        g = gains or {}
        self.controllers = {
            "roll":  PidController(g.get("roll_kp", 0.25), g.get("roll_ki", 0.60),
                                  g.get("roll_kd", 0.003)),
            "pitch": PidController(g.get("pitch_kp", 0.25), g.get("pitch_ki", 0.60),
                                   g.get("pitch_kd", 0.003)),
            "yaw":   PidController(g.get("yaw_kp", 0.35), g.get("yaw_ki", 0.30),
                                  g.get("yaw_kd", 0.0)),
        }

    def update(self, rate_sp: np.ndarray, rate_body: np.ndarray, dt: float) -> np.ndarray:
        """rate setpoint / measured body rates [rad/s] -> torque [-1, 1]."""
        out = np.array([
            self.controllers["roll"].update(rate_sp[0], rate_body[0], dt),
            self.controllers["pitch"].update(rate_sp[1], rate_body[1], dt),
            self.controllers["yaw"].update(rate_sp[2], rate_body[2], dt),
        ])
        return out


class AttitudeController:
    """Outer loop (500 Hz): Euler attitude error -> body-rate setpoints."""

    def __init__(self, gains=None, max_rate_rads: float = 8.0) -> None:
        g = gains or {}
        self.max_rate_rads = max_rate_rads
        self.controllers = {
            "roll":  PidController(g.get("roll_kp", 6.0), g.get("roll_ki", 0.2),
                                  g.get("roll_kd", 0.05)),
            "pitch": PidController(g.get("pitch_kp", 6.0), g.get("pitch_ki", 0.2),
                                   g.get("pitch_kd", 0.05)),
            "yaw":   PidController(g.get("yaw_kp", 2.5), g.get("yaw_ki", 0.1),
                                  g.get("yaw_kd", 0.0)),
        }

    def update(self, attitude_sp_euler: np.ndarray, attitude_euler: np.ndarray,
               dt: float) -> np.ndarray:
        """(roll, pitch, yaw) setpoint / measurement [rad] -> rate setpoint [rad/s]."""
        roll = self.controllers["roll"].update(attitude_sp_euler[0], attitude_euler[0], dt)
        pitch = self.controllers["pitch"].update(attitude_sp_euler[1], attitude_euler[1], dt)
        yaw = self.controllers["yaw"].update(attitude_sp_euler[2], attitude_euler[2], dt)
        return np.clip(np.array([roll, pitch, yaw]), -self.max_rate_rads, self.max_rate_rads)


class PositionController:
    """Outer loop (50-100 Hz): position/velocity error -> attitude/thrust setpoints.

    Output is a dict with:
      * ``tilt_sp_euler``: (roll, pitch) setpoints [rad] (small-angle)
      * ``yaw_sp_euler``: yaw setpoint passthrough [rad]
      * ``vertical_accel_sp`` [m/s^2] for the altitude loop.
    """

    def __init__(self, gains=None, max_tilt_rad: float = math.radians(35.0),
                 max_speed_mps: float = 3.0) -> None:
        g = gains or {}
        self.max_tilt_rad = max_tilt_rad
        self.max_speed_mps = max_speed_mps
        self.kp_pos = np.array(g.get("kp_pos", [1.2, 1.2, 1.0]))
        self.kp_vel = np.array(g.get("kp_vel", [0.35, 0.35, 1.5]))
        self.kd_vel = np.array(g.get("kd_vel", [0.05, 0.05, 0.10]))

    def update(self, position_sp_ned: np.ndarray, position_ned: np.ndarray,
               velocity_ned: np.ndarray, dt: float,
               yaw_sp: float = 0.0) -> dict:
        pos_err = np.asarray(position_sp_ned) - np.asarray(position_ned)

        # Stage 1: position -> velocity setpoint (P), saturated.
        vel_sp = self.kp_pos * pos_err
        vel_sp = np.clip(vel_sp, -self.max_speed_mps, self.max_speed_mps)

        # Stage 2: velocity error -> acceleration setpoint (PD).
        vel_err = vel_sp - np.asarray(velocity_ned)
        accel_sp_body = self.kp_vel * vel_err
        # Vertical acceleration command (NED z down: up is negative).
        vertical_accel_sp = float(accel_sp_body[2])

        # Horizontal acceleration -> tilt (small-angle, body frame).
        # NED: accel north -> pitch down (negative pitch), accel east -> roll.
        gravity = 9.80665
        pitch_sp = math.atan2(-accel_sp_body[0], gravity)
        roll_sp = math.atan2(accel_sp_body[1], gravity)
        tilt = np.array([roll_sp, pitch_sp])
        tilt = np.clip(tilt, -self.max_tilt_rad, self.max_tilt_rad)

        return {
            "tilt_sp_euler": tilt,
            "yaw_sp_euler": np.array([roll_sp, pitch_sp, wrap_angle(yaw_sp)]),
            "vertical_accel_sp": vertical_accel_sp,
            "velocity_sp": vel_sp,
        }
