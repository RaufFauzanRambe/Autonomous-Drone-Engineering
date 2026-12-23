"""Frame geometry: motor layout (X configuration), disks and bounding box."""

from __future__ import annotations

import math
from dataclasses import dataclass

DEFAULTS = {
    "configuration": "X",
    "wheelbase_m": 0.450,
    "arm_length_m": 0.225,
    "propeller_diameter_m": 0.3048,   # 12 inches
    "top_plate_m": [0.155, 0.155, 0.002],
    "bottom_plate_m": [0.175, 0.175, 0.0025],
    "boom_cross_section_m": 0.016,
}


@dataclass
class FrameModel:
    """ADE-450 frame geometry (FRD body frame, metres)."""

    config: dict | None = None

    def __post_init__(self) -> None:
        cfg = dict(DEFAULTS)
        if self.config:
            cfg.update(self.config)
        self.configuration = cfg["configuration"].upper()
        if self.configuration != "X":
            raise ValueError(f"unsupported configuration: {self.configuration}")
        self.wheelbase_m = float(cfg["wheelbase_m"])
        self.arm_length_m = float(cfg["arm_length_m"])
        self.propeller_diameter_m = float(cfg["propeller_diameter_m"])
        self.top_plate_m = [float(v) for v in cfg["top_plate_m"]]
        self.bottom_plate_m = [float(v) for v in cfg["bottom_plate_m"]]
        self.boom_cross_section_m = float(cfg["boom_cross_section_m"])

    # -- motor layout ---------------------------------------------------------

    def motor_positions(self) -> list[tuple[float, float, float]]:
        """Motor axis positions (x, y, 0) in body FRD.

        Index order matches the firmware motor map:
        0 FR, 1 BR, 2 BL, 3 FL. For an X configuration the motors sit on
        the diagonals: offsets are +/- wheelbase / (2*sqrt(2)) on both
        axes, so the CoG-to-motor distance equals wheelbase / 2
        (the arm length).
        """
        d = self.wheelbase_m / (2.0 * math.sqrt(2.0))
        return [
            (d, d, 0.0),    # 0: front-right
            (-d, d, 0.0),   # 1: rear-right
            (-d, -d, 0.0),  # 2: rear-left
            (d, -d, 0.0),   # 3: front-left
        ]

    def motor_position(self, index: int) -> tuple[float, float, float]:
        positions = self.motor_positions()
        return positions[index % len(positions)]

    # -- dimensions ------------------------------------------------------------

    def propeller_radius(self) -> float:
        return self.propeller_diameter_m / 2.0

    def propeller_disk_area(self) -> float:
        return math.pi * self.propeller_radius() ** 2

    def tip_clearance_between_props(self) -> float:
        """Clearance between adjacent propeller tips [m]."""
        positions = self.motor_positions()
        adjacent = math.dist(positions[0], positions[1])   # FR to BR distance
        return adjacent - self.propeller_diameter_m

    def bounding_box(self) -> tuple[list[float], list[float]]:
        """AABB (min, max) covering propeller disks, in body frame."""
        r = self.wheelbase_m / 2.0 + self.propeller_radius()
        half_height = 0.09   # boom top to battery bottom
        return [-r, -r, -half_height], [r, r, half_height]

    def footprint_m(self) -> float:
        lo, hi = self.bounding_box()
        return hi[0] - lo[0]
