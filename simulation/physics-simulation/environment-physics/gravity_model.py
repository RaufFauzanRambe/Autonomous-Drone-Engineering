"""Normal gravity: Somigliana closed form plus free-air correction."""

from __future__ import annotations

import math

# WGS-84 normal gravity constants.
EQUATORIAL_GRAVITY = 9.780327     # m/s^2 at the equator, sea level
POLAR_GRAVITY = 9.832184          # m/s^2 at the poles
FLATTENING = 1.0 / 298.257223563
SEMI_MAJOR_AXIS_M = 6378137.0
FREE_AIR_GRADIENT = 3.086e-6      # (m/s^2)/m, standard free-air correction


def gravity_mps2(latitude_deg: float = 45.0, altitude_m: float = 0.0) -> float:
    """Normal gravity [m/s^2] at latitude/altitude (WGS-84).

    Somigliana formula at the ellipsoid, plus a free-air reduction with
    altitude (positive up).
    """
    lat = math.radians(latitude_deg)
    sin_lat = math.sin(lat)
    sin2 = sin_lat * sin_lat

    g0 = EQUATORIAL_GRAVITY * (1.0 + 0.0053024 * sin2 - 0.0000058 * sin2 * sin2)
    # Free-air reduction: gravity decreases by ~3.086 uGal per metre up.
    return g0 - FREE_AIR_GRADIENT * altitude_m


def gravity_vector_ned(latitude_deg: float = 45.0, altitude_m: float = 0.0) -> list:
    """Gravity as an NED world vector (points down: +z)."""
    return [0.0, 0.0, gravity_mps2(latitude_deg, altitude_m)]


def geopotential_height_m(geometric_m: float) -> float:
    """Convert geometric to geopotential altitude."""
    return geometric_m * SEMI_MAJOR_AXIS_M / (SEMI_MAJOR_AXIS_M + geometric_m)
