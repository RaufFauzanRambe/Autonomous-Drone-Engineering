"""Lighting model: solar position and ambient conditions by time of day."""

from __future__ import annotations

import math
from dataclasses import dataclass

DEFAULTS = {
    "model": "solar",
    "time_of_day_h": 12.0,
    "intensity_lux": 60000.0,
    "color_temperature_k": 5600,
}


@dataclass
class LightingModel:
    """Computes sun elevation and light conditions for a world."""

    config: dict | None = None

    def __post_init__(self) -> None:
        cfg = dict(DEFAULTS)
        if self.config:
            cfg.update(self.config)
        self.model = cfg["model"]
        self.time_of_day_h = float(cfg["time_of_day_h"])
        self.base_intensity_lux = float(cfg["intensity_lux"])
        self.color_temperature_k = float(cfg["color_temperature_k"])

    # -- solar geometry ------------------------------------------------------

    def sun_elevation_deg(self, hour: float | None = None) -> float:
        """Rough sun elevation: 90 deg at noon, negative at night."""
        hour = self.time_of_day_h if hour is None else hour
        return 90.0 - abs(hour - 12.0) * 15.0

    def sun_azimuth_deg(self, hour: float | None = None) -> float:
        """Rough azimuth: 90 deg (east) at 06:00, 270 (west) at 18:00."""
        hour = self.time_of_day_h if hour is None else hour
        return (hour - 6.0) * 15.0

    # -- conditions -----------------------------------------------------------

    def conditions(self, hour: float | None = None) -> dict:
        """Lighting conditions at the given hour (model dependent)."""
        if self.model == "indoor" or self.model == "fixed":
            return {
                "intensity_lux": self.base_intensity_lux,
                "color_temperature_k": self.color_temperature_k,
                "sun_elevation_deg": None,
                "daylight": False,
            }
        elevation = self.sun_elevation_deg(hour)
        daylight = elevation > 0.0
        # Sine-shaped intensity envelope scaled by the configured peak.
        envelope = max(0.0, math.sin(math.radians(elevation)))
        return {
            "intensity_lux": self.base_intensity_lux * envelope,
            "color_temperature_k": self.color_temperature_k,
            "sun_elevation_deg": elevation,
            "sun_azimuth_deg": self.sun_azimuth_deg(hour),
            "daylight": daylight,
        }
