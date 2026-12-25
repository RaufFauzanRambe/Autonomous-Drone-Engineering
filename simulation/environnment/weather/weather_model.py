"""Weather: wind (mean + periodic gust + turbulence), precipitation, visibility.

The turbulence component uses a discrete Ornstein-Uhlenbeck process per
axis, producing exponentially-correlated gusts - a cheap stand-in for
the von Karman spectrum used by full-scale simulators.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

DEFAULTS = {
    "wind_mean_mps": [0.0, 0.0, 0.0],
    "gust_amplitude_mps": 0.0,
    "gust_period_s": 8.0,
    "turbulence_sigma_mps": 0.0,
    "precipitation_mm_h": 0.0,
    "visibility_m": 10000.0,
    "temperature_c": 15.0,
}


@dataclass
class WeatherModel:
    """Deterministic gust + stochastic turbulence wind model."""

    config: dict | None = None
    seed: int = 42
    time_s: float = 0.0

    def __post_init__(self) -> None:
        cfg = dict(DEFAULTS)
        if self.config:
            cfg.update(self.config)
        self.wind_mean = [float(v) for v in cfg["wind_mean_mps"]]
        self.gust_amplitude = float(cfg["gust_amplitude_mps"])
        self.gust_period = max(float(cfg["gust_period_s"]), 1e-3)
        self.turbulence_sigma = float(cfg["turbulence_sigma_mps"])
        self.precipitation_mm_h = float(cfg["precipitation_mm_h"])
        self.visibility_m = float(cfg["visibility_m"])
        self.temperature_c = float(cfg["temperature_c"])
        self._theta = 7.0     # OU relaxation [1/s]
        self._state = [0.0, 0.0, 0.0]
        self._rng = np.random.default_rng(self.seed) if np is not None else None

    # -- wind ----------------------------------------------------------------

    def gust(self, t_s: float) -> list[float]:
        """Deterministic periodic gust vector [m/s] at time t."""
        if self.gust_amplitude == 0.0:
            return [0.0, 0.0, 0.0]
        phase = 2.0 * math.pi * t_s / self.gust_period
        return [
            self.gust_amplitude * 0.6 * math.sin(phase),
            self.gust_amplitude * 0.8 * math.sin(phase + 2.1),
            self.gust_amplitude * 0.2 * math.sin(phase + 0.7),
        ]

    def turbulence(self, dt_s: float) -> list[float]:
        """One Ornstein-Uhlenbeck step per axis; zero when disabled.

        Exact OU discretisation: stationary std per axis equals
        turbulence_sigma / sqrt(2*theta).
        """
        if self._rng is None or self.turbulence_sigma == 0.0 or dt_s <= 0.0:
            return [0.0, 0.0, 0.0]
        decay = math.exp(-self._theta * dt_s)
        diffusion = self.turbulence_sigma * math.sqrt(
            (1.0 - decay * decay) / (2.0 * self._theta))
        next_state = [
            self._state[i] * decay + float(self._rng.normal(0.0, diffusion))
            for i in range(3)
        ]
        self._state = next_state
        return next_state

    def step(self, dt_s: float) -> list[float]:
        """Advance time; returns the total wind vector at the new time."""
        self.time_s += dt_s
        return self.wind(self.time_s)

    def wind(self, t_s: float | None = None) -> list[float]:
        """Total wind vector [m/s] at time t (mean + gust + turbulence)."""
        t = self.time_s if t_s is None else t_s
        gust = self.gust(t)
        return [self.wind_mean[i] + gust[i] + self._state[i] for i in range(3)]

    # -- derived conditions ------------------------------------------------------

    @property
    def wind_speed_mps(self) -> float:
        return math.sqrt(sum(v * v for v in self.wind()))

    def is_raining(self) -> bool:
        return self.precipitation_mm_h > 0.1

    def airmass_density_factor(self) -> float:
        """Rough drag/visibility derating with heavy precipitation (0..1)."""
        if self.precipitation_mm_h <= 0.0:
            return 1.0
        return max(0.6, 1.0 - self.precipitation_mm_h / 100.0)
