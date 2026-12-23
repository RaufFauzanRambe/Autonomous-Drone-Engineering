"""Linear Kalman filter (numpy) and a 6-state position/velocity variant."""

from __future__ import annotations

import numpy as np


class LinearKalmanFilter:
    """Discrete linear KF: predict(x=F x (+B u), P=F P F'+Q), update(z;H,R)."""

    def __init__(self, x0: np.ndarray, P0: np.ndarray) -> None:
        self.x = np.asarray(x0, dtype=float).reshape(-1)
        self.P = np.asarray(P0, dtype=float).reshape(len(self.x), len(self.x))
        self.I = np.eye(len(self.x))

    # -- prediction ------------------------------------------------------

    def predict(self, F: np.ndarray, Q: np.ndarray | None = None) -> np.ndarray:
        """Time update with state transition F and process noise Q."""
        self.x = F @ self.x
        self.P = F @ self.P @ F.T
        if Q is not None:
            self.P = self.P + np.asarray(Q, dtype=float)
        return self.x.copy()

    # -- correction --------------------------------------------------------

    def update(self, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> np.ndarray:
        """Measurement update; z must already be in measurement space."""
        z = np.asarray(z, dtype=float).reshape(-1)
        H = np.asarray(H, dtype=float)
        R = np.asarray(R, dtype=float)

        y = z - H @ self.x                      # innovation
        S = H @ self.P @ H.T + R                # innovation covariance
        K = self.P @ H.T @ np.linalg.inv(S)     # Kalman gain
        self.x = self.x + K @ y
        self.P = (self.I - K @ H) @ self.P
        return self.x.copy()

    @property
    def covariance(self) -> np.ndarray:
        return self.P.copy()

    def mahalanobis(self, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> float:
        """Normalized innovation squared (gating statistic)."""
        z = np.asarray(z, dtype=float).reshape(-1)
        H = np.asarray(H, dtype=float)
        y = z - H @ self.x
        S = H @ self.P @ H.T + np.asarray(R, dtype=float)
        return float(y @ np.linalg.solve(S, y))


class PositionVelocityFilter:
    """6-state KF for one axis-group [p_x, p_y, p_z, v_x, v_y, v_z].

    Constant-velocity model driven by accelerometer measurements; position
    and/or velocity measurements can be fused at any cadence.
    """

    def __init__(self, accel_sigma: float = 0.15, pos_sigma: float = 1.5,
                 vel_sigma: float = 0.3) -> None:
        self.accel_sigma = accel_sigma
        self.pos_sigma = pos_sigma
        self.vel_sigma = vel_sigma
        self.kf = LinearKalmanFilter(np.zeros(6), np.eye(6) * 10.0)

    def predict(self, accel_ned: np.ndarray, dt: float) -> np.ndarray:
        F = np.eye(6)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        q = np.zeros((6, 6))
        accel = np.asarray(accel_ned, dtype=float)
        for i in range(3):
            q[i, i] = 0.25 * dt ** 4 * self.accel_sigma ** 2
            q[i, i + 3] = 0.5 * dt ** 3 * self.accel_sigma ** 2
            q[i + 3, i] = q[i, i + 3]
            q[i + 3, i + 3] = dt ** 2 * self.accel_sigma ** 2
        self.kf.predict(F, q)
        # Control input: constant acceleration over the interval.
        self.kf.x[0:3] += accel * 0.5 * dt * dt
        self.kf.x[3:6] += accel * dt
        return self.kf.x.copy()

    def update_position(self, position_ned: np.ndarray) -> np.ndarray:
        H = np.zeros((3, 6))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        R = np.eye(3) * self.pos_sigma ** 2
        return self.kf.update(np.asarray(position_ned, dtype=float), H, R)

    def update_velocity(self, velocity_ned: np.ndarray) -> np.ndarray:
        H = np.zeros((3, 6))
        H[0, 3] = H[1, 4] = H[2, 5] = 1.0
        R = np.eye(3) * self.vel_sigma ** 2
        return self.kf.update(np.asarray(velocity_ned, dtype=float), H, R)

    @property
    def position(self) -> np.ndarray:
        return self.kf.x[0:3].copy()

    @property
    def velocity(self) -> np.ndarray:
        return self.kf.x[3:6].copy()
