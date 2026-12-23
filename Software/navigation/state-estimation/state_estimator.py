"""6-state position/velocity EKF (NED) with IMU prediction and GPS updates.

State x = [p_n, p_e, p_d, v_n, v_e, v_d]. The prediction integrates
gravity-compensated accelerometer data in the world frame; attitude comes
from an external attitude solution (IMU complementary filter) because the
Ade stack keeps attitude and translation estimation decoupled.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class EstimationConfig:
    accel_sigma_mps2: float = 0.15
    pos_sigma_m: float = 1.5
    vel_sigma_mps: float = 0.30
    initial_covariance: float = 10.0
    innovation_gate_chi2: float = 16.27   # 3 DoF, 99.9%


class StateEstimator:
    """Discrete EKF for translation states; see module docstring."""

    def __init__(self, config: EstimationConfig | None = None) -> None:
        self.cfg = config or EstimationConfig()
        self.x = np.zeros(6)
        self.P = np.eye(6) * self.cfg.initial_covariance
        self._I = np.eye(6)
        self.gps_rejected = 0

    # -- prediction ------------------------------------------------------

    def predict(self, accel_ned: np.ndarray, dt: float) -> None:
        """Constant-acceleration time update from world-frame acceleration."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        accel = np.asarray(accel_ned, dtype=float)
        F = self._I.copy()
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        self.x = F @ self.x
        self.x[0:3] += accel * 0.5 * dt * dt
        self.x[3:6] += accel * dt

        sigma = self.cfg.accel_sigma_mps2
        Q = np.zeros((6, 6))
        for i in range(3):
            Q[i, i] = 0.25 * dt ** 4 * sigma ** 2
            Q[i, i + 3] = Q[i + 3, i] = 0.5 * dt ** 3 * sigma ** 2
            Q[i + 3, i + 3] = dt ** 2 * sigma ** 2
        self.P = F @ self.P @ F.T + Q

    # -- corrections ---------------------------------------------------------

    def _innovation(self, z: np.ndarray, H: np.ndarray, R: np.ndarray):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        return y, S

    def update_position(self, position_ned: np.ndarray) -> bool:
        """GPS/baro position update; gated by chi-square innovation."""
        H = np.zeros((3, 6))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        R = np.eye(3) * self.cfg.pos_sigma_m ** 2
        z = np.asarray(position_ned, dtype=float)
        y, S = self._innovation(z, H, R)
        chi2 = float(y @ np.linalg.solve(S, y))
        if chi2 > self.cfg.innovation_gate_chi2:
            self.gps_rejected += 1
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (self._I - K @ H) @ self.P
        return True

    def update_velocity(self, velocity_ned: np.ndarray) -> bool:
        """GPS velocity (doppler) update."""
        H = np.zeros((3, 6))
        H[0, 3] = H[1, 4] = H[2, 5] = 1.0
        R = np.eye(3) * self.cfg.vel_sigma_mps ** 2
        z = np.asarray(velocity_ned, dtype=float)
        y, S = self._innovation(z, H, R)
        chi2 = float(y @ np.linalg.solve(S, y))
        if chi2 > self.cfg.innovation_gate_chi2:
            self.gps_rejected += 1
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (self._I - K @ H) @ self.P
        return True

    # -- accessors ---------------------------------------------------------

    @property
    def position(self) -> np.ndarray:
        return self.x[0:3].copy()

    @property
    def velocity(self) -> np.ndarray:
        return self.x[3:6].copy()

    @property
    def covariance(self) -> np.ndarray:
        return self.P.copy()

    def reset(self, position_ned: np.ndarray | None = None) -> None:
        self.x = np.zeros(6)
        if position_ned is not None:
            self.x[0:3] = np.asarray(position_ned, dtype=float)
        self.P = np.eye(6) * self.cfg.initial_covariance
        self.gps_rejected = 0
