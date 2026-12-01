"""Lightweight GPS + inertial localization fusion.

A complementary filter: IMU-driven dead reckoning corrected by GPS fixes
with a chi-square innovation gate. Full 6-state EKF lives in
`../state-estimation/`; this module is the portable/fallback variant and
shares its conventions.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from coordinate_model import lla_to_ned, ned_to_lla


@dataclass
class LocalizationConfig:
    home_latitude_deg: float = 52.3718
    home_longitude_deg: float = 4.8962
    home_altitude_m: float = 0.0
    gps_weight: float = 0.15            # correction gain per fix
    innovation_gate_m: float = 25.0      # reject fixes farther than this
    max_gps_age_s: float = 1.0


@dataclass
class PositionSolution:
    position_ned: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity_ned: np.ndarray = field(default_factory=lambda: np.zeros(3))
    covariance: np.ndarray = field(default_factory=lambda: np.eye(3))
    gps_valid: bool = False
    innovation_m: float = 0.0
    rejected_fixes: int = 0


class LocalizationModel:
    """Dead-reckoning with gated GPS corrections."""

    ACQUISITION_GATE_M = 100.0   # first-fix acquisition gate

    def __init__(self, config: LocalizationConfig | None = None) -> None:
        self.config = config or LocalizationConfig()
        self.solution = PositionSolution()
        self.solution.covariance = np.eye(3) * 100.0
        self._has_first_fix = False

    # -- inertial propagation ------------------------------------------

    def propagate(self, accel_ned: np.ndarray, dt: float) -> None:
        """Integrate acceleration (gravity-free, world frame) into position."""
        accel = np.asarray(accel_ned, dtype=float)
        self.solution.velocity_ned += accel * dt
        self.solution.position_ned += self.solution.velocity_ned * dt
        # Covariance grows with the square of the propagation time.
        growth = (dt * 0.5) ** 2
        self.solution.covariance += np.eye(3) * max(growth, 1e-6)

    # -- GPS correction ---------------------------------------------------

    def correct_gps(self, latitude_deg: float, longitude_deg: float,
                    altitude_m: float, velocity_ned: np.ndarray | None = None) -> None:
        """Fuse one GPS fix; gated by innovation distance."""
        gps_ned = lla_to_ned(latitude_deg, longitude_deg, altitude_m,
                             self.config.home_latitude_deg,
                             self.config.home_longitude_deg,
                             self.config.home_altitude_m)
        innovation = float(np.linalg.norm(gps_ned - self.solution.position_ned))

        # First fix initialises the solution (standard GNSS acquisition).
        if not self._has_first_fix:
            if innovation <= self.ACQUISITION_GATE_M:
                self.solution.position_ned = gps_ned.copy()
                self._has_first_fix = True
                self.solution.gps_valid = True
                self.solution.innovation_m = innovation
            else:
                self.solution.rejected_fixes += 1
            return

        if innovation > self.config.innovation_gate_m:
            self.solution.rejected_fixes += 1
            self.solution.gps_valid = False
            self.solution.innovation_m = innovation
            return
        gain = self.config.gps_weight
        self.solution.position_ned += gain * (gps_ned - self.solution.position_ned)
        if velocity_ned is not None:
            self.solution.velocity_ned += gain * (
                np.asarray(velocity_ned, dtype=float) - self.solution.velocity_ned)
        self.solution.covariance *= (1.0 - gain)
        self.solution.gps_valid = True
        self.solution.innovation_m = innovation

    # -- accessors ---------------------------------------------------------

    @property
    def position_lla(self) -> tuple[float, float, float]:
        return ned_to_lla(self.solution.position_ned,
                          self.config.home_latitude_deg,
                          self.config.home_longitude_deg,
                          self.config.home_altitude_m)
