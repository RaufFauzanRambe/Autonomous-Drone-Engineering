"""Mass properties: component list -> total mass, CoG, inertia tensor.

Inertia is assembled from per-component diagonal inertias (about the
component CoG) plus the parallel-axis theorem in a frame-centred CoG
computation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None


@dataclass
class MassItem:
    name: str
    mass_kg: float
    position_m: tuple = (0.0, 0.0, 0.0)     # relative to the geometric centre
    inertia_diag: tuple = (0.0, 0.0, 0.0)  # about the component CoG


@dataclass
class MassModel:
    """Point-mass + diagonal-inertia aggregation with parallel axis."""

    items: list = field(default_factory=list)

    def add(self, item: MassItem) -> None:
        if item.mass_kg < 0:
            raise ValueError("mass must be non-negative")
        self.items.append(item)

    # -- totals ----------------------------------------------------------

    def total_mass(self) -> float:
        return sum(item.mass_kg for item in self.items)

    def center_of_mass(self) -> tuple:
        total = self.total_mass()
        if total <= 0:
            return (0.0, 0.0, 0.0)
        com = [0.0, 0.0, 0.0]
        for item in self.items:
            for axis in range(3):
                com[axis] += item.mass_kg * item.position_m[axis]
        return tuple(c / total for c in com)

    def inertia_about_com(self) -> list:
        """3x3 inertia tensor about the vehicle CoG [kg*m^2]."""
        if np is None:
            raise RuntimeError("numpy required for inertia computation")
        inertia = np.zeros((3, 3))
        com = np.asarray(self.center_of_mass())
        total = self.total_mass()
        for item in self.items:
            offset = np.asarray(item.position_m) - com
            d2 = float(offset @ offset)
            for i in range(3):
                for j in range(3):
                    parallel = 0.0 if i != j else d2 - offset[i] * offset[j]
                    component = 0.0 if i != j else item.inertia_diag[i]
                    inertia[i, j] += item.mass_kg * (component + parallel)
        return inertia.tolist()

    def inertia_diag_about_com(self) -> tuple:
        tensor = self.inertia_about_com()
        return (tensor[0][0], tensor[1][1], tensor[2][2])

    # -- plausibility -------------------------------------------------------

    def validate(self) -> list:
        issues = []
        if self.total_mass() <= 0:
            issues.append("total mass must be positive")
        com = self.center_of_mass()
        if math.dist(com, (0.0, 0.0, 0.0)) > 0.05:
            issues.append(f"CoG offset {math.dist(com, (0.0, 0.0, 0.0)):.3f} m "
                          "exceeds 50 mm from the geometric centre")
        return issues
