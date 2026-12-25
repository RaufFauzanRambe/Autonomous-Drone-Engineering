"""Terrain height-field model (NED: z down, so heights are negative up)."""

from __future__ import annotations

import math
from dataclasses import dataclass

try:
    import numpy as np
except ImportError:  # pragma: no cover - numpy is a hard dependency
    np = None


DEFAULTS = {
    "type": "flat",
    "bounds_m": 200.0,
    "params": {"amplitude_m": 4.0, "wavelength_m": 60.0, "slope": [0.05, -0.02]},
}


@dataclass
class TerrainModel:
    """Analytic terrain: flat, tilted plane, or rolling hills."""

    config: dict | None = None

    def __post_init__(self) -> None:
        cfg = dict(DEFAULTS)
        if self.config:
            cfg.update(self.config)
            cfg["params"] = {**DEFAULTS["params"], **(self.config.get("params") or {})}
        self.type = cfg["type"]
        self.bounds_m = float(cfg["bounds_m"])
        self.amplitude_m = float(cfg["params"]["amplitude_m"])
        self.wavelength_m = max(float(cfg["params"]["wavelength_m"]), 1e-3)
        self.slope = tuple(cfg["params"]["slope"])

    # -- elevation --------------------------------------------------------

    def height(self, x_m: float, y_m: float) -> float:
        """Terrain z (NED, negative = above origin plane) at (x, y)."""
        if not self.is_within_bounds(x_m, y_m):
            raise ValueError(f"({x_m}, {y_m}) outside terrain bounds")
        if self.type == "flat":
            return 0.0
        if self.type == "plane":
            return -(self.slope[0] * x_m + self.slope[1] * y_m)
        if self.type == "hills":
            a, lam = self.amplitude_m, self.wavelength_m
            k = 2.0 * math.pi / lam
            return -(a * (0.5 + 0.5 * math.sin(k * x_m) * math.cos(1.3 * k * y_m)))
        raise ValueError(f"unknown terrain type: {self.type}")

    def elevation(self, x_m: float, y_m: float) -> float:
        """Height above the origin plane (positive up); -height()."""
        return -self.height(x_m, y_m)

    # -- geometry ----------------------------------------------------------

    def gradient(self, x_m: float, y_m: float, delta_m: float = 0.25) -> tuple[float, float]:
        """Central-difference gradient of the elevation (d z_up/d x, d z_up/d y)."""
        dx = (self.elevation(x_m + delta_m, y_m) - self.elevation(x_m - delta_m, y_m)) \
            / (2.0 * delta_m)
        dy = (self.elevation(x_m, y_m + delta_m) - self.elevation(x_m, y_m - delta_m)) \
            / (2.0 * delta_m)
        return dx, dy

    def is_within_bounds(self, x_m: float, y_m: float) -> bool:
        bound = self.bounds_m
        return -bound <= x_m <= bound and -bound <= y_m <= bound

    def sample_grid(self, n: int = 64):
        """(n, n) elevation grid across the bounds for plotting."""
        if np is None:
            raise RuntimeError("numpy required for sample_grid")
        xs = np.linspace(-self.bounds_m, self.bounds_m, n)
        ys = np.linspace(-self.bounds_m, self.bounds_m, n)
        grid = np.array([[self.elevation(x, y) for y in ys] for x in xs])
        return xs, ys, grid
