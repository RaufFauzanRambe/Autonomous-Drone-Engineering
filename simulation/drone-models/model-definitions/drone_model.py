"""Aggregate drone model: geometry + mass + propulsion parameters.

The aggregate is deliberately dependency-light: it accepts duck-typed
objects exposing the accessors used below (see geometry/frame_model.py and
mass-properties/mass_model.py) so it can be composed by callers that
loaded the YAML files themselves.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class Propulsion:
    kt: float = 1.18e-5              # N per (rad/s)^2
    kq: float = 2.36e-7              # N*m per (rad/s)^2
    max_motor_omega: float = 1150.0  # rad/s
    motor_count: int = 4

    def thrust(self, omega: float) -> float:
        return self.kt * omega * omega

    def max_total_thrust(self) -> float:
        return self.motor_count * self.thrust(self.max_motor_omega)


@dataclass
class DroneModel:
    """Complete vehicle: mass properties, geometry, propulsion."""

    name: str = "ade-450"
    mass_kg: float = 1.934
    inertia: list = field(default_factory=lambda: [0.021, 0.021, 0.038])
    propulsion: Propulsion = field(default_factory=Propulsion)
    arm_length_m: float = 0.225
    gravity_mps2: float = 9.80665
    # Duck-typed add-ons attached by the loader.
    mass_model = None
    frame_model = None

    # -- derived properties ------------------------------------------------

    def weight_n(self) -> float:
        return self.mass_kg * self.gravity_mps2

    def hover_motor_omega(self) -> float:
        """Motor speed for weight-compensating thrust (equal motors)."""
        return math.sqrt(self.weight_n() /
                         (self.propulsion.motor_count * self.propulsion.kt))

    def max_thrust_to_weight(self) -> float:
        return self.propulsion.max_total_thrust() / self.weight_n()

    def hover_throttle_fraction(self) -> float:
        """Throttle fraction (by speed) needed to hover."""
        return self.hover_motor_omega() / self.propulsion.max_motor_omega

    # -- validation -----------------------------------------------------------

    def validate(self) -> list[str]:
        """Cross-check physical plausibility; returns a list of issues."""
        issues: list[str] = []
        if self.mass_kg <= 0:
            issues.append("mass must be positive")
        if self.inertia[0] <= 0 or self.inertia[1] <= 0 or self.inertia[2] <= 0:
            issues.append("inertia entries must be positive")
        if self.inertia[2] < self.inertia[0]:
            issues.append("Izz should exceed Ixx for a quadrotor frame")
        t2w = self.max_thrust_to_weight()
        if not (1.5 <= t2w <= 6.0):
            issues.append(f"thrust-to-weight {t2w:.2f} outside the plausible band [1.5, 6.0]")
        if not (0.2 <= self.hover_throttle_fraction() <= 0.75):
            issues.append(f"hover throttle {self.hover_throttle_fraction():.2f} "
                          "outside the efficient band [0.2, 0.75]")
        if self.arm_length_m <= 0:
            issues.append("arm length must be positive")
        return issues


def load_drone_parameters(path) -> dict:
    """Load a drone_parameters.yaml into DroneModel constructor arguments."""
    import yaml

    data = yaml.safe_load(open(path, encoding="utf-8"))
    vehicle = data["vehicle"]
    propulsion_cfg = data["propulsion"]
    return {
        "name": vehicle["name"],
        "mass_kg": float(vehicle["mass_kg"]),
        "inertia": [float(v) for v in vehicle["inertia"]],
        "arm_length_m": float(propulsion_cfg["arm_length_m"]),
        "gravity_mps2": float(data["environment"]["gravity_mps2"]),
        "propulsion": Propulsion(
            kt=float(propulsion_cfg["thrust_coefficient_n_per_rps2"]),
            kq=float(propulsion_cfg["torque_coefficient_nm_per_rps2"]),
            max_motor_omega=float(propulsion_cfg["max_motor_omega_rps"]),
        ),
    }
