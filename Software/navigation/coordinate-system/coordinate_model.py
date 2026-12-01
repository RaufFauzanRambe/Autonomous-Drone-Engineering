"""Geodetic and attitude coordinate transforms for the ADE-450.

Frames:
  * LLA   - latitude/longitude [deg], altitude above the WGS-84 ellipsoid [m]
  * ECEF  - Earth-Centred Earth-Fixed cartesian [m]
  * NED   - local tangent frame (x north, y east, z down) at a reference LLA
  * FRD   - body frame (x front, y right, z down)

Quaternions: Hamilton [w, x, y, z], body-to-world rotation.
"""

from __future__ import annotations

import math

import numpy as np

# WGS-84 ellipsoid constants.
WGS84_A = 6378137.0                 # semi-major axis [m]
WGS84_F = 1.0 / 298.257223563      # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared


def lla_to_ecef(latitude_deg: float, longitude_deg: float, altitude_m: float) -> np.ndarray:
    """LLA -> ECEF [m] using the WGS-84 ellipsoid."""
    lat = math.radians(latitude_deg)
    lon = math.radians(longitude_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return np.array([
        (prime_vertical + altitude_m) * cos_lat * math.cos(lon),
        (prime_vertical + altitude_m) * cos_lat * math.sin(lon),
        (prime_vertical * (1.0 - WGS84_E2) + altitude_m) * sin_lat,
    ])


def ecef_to_lla(ecef: np.ndarray, iterations: int = 8) -> tuple[float, float, float]:
    """ECEF -> LLA (deg, deg, m) via convergent latitude iteration."""
    x, y, z = float(ecef[0]), float(ecef[1]), float(ecef[2])
    p = math.hypot(x, y)
    lon = math.atan2(y, x)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))   # initial guess
    if p < 1e-9:                                # near the poles
        lat = math.copysign(math.pi / 2.0, z)
        return math.degrees(lat), math.degrees(lon), abs(z) - WGS84_A * math.sqrt(1 - WGS84_E2)
    for _ in range(iterations):
        sin_lat = math.sin(lat)
        prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        lat = math.atan2(z + WGS84_E2 * prime_vertical * sin_lat, p)
    sin_lat = math.sin(lat)
    prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    altitude = p / math.cos(lat) - prime_vertical
    return math.degrees(lat), math.degrees(lon), altitude


def ned_rotation(latitude_deg: float, longitude_deg: float) -> np.ndarray:
    """ECEF -> NED rotation matrix at the given reference point."""
    lat = math.radians(latitude_deg)
    lon = math.radians(longitude_deg)
    return np.array([
        [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
        [-math.sin(lon),                  math.cos(lon),                  0.0],
        [-math.cos(lat) * math.cos(lon), -math.cos(lat) * math.sin(lon), -math.sin(lat)],
    ])


def ecef_to_ned(ecef: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
                ref_alt_m: float = 0.0) -> np.ndarray:
    """ECEF -> local NED [m] at the reference LLA."""
    ref_ecef = lla_to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m)
    return ned_rotation(ref_lat_deg, ref_lon_deg) @ (np.asarray(ecef) - ref_ecef)


def ned_to_ecef(ned: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
                ref_alt_m: float = 0.0) -> np.ndarray:
    """Local NED [m] -> ECEF."""
    ref_ecef = lla_to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m)
    return ref_ecef + ned_rotation(ref_lat_deg, ref_lon_deg).T @ np.asarray(ned)


def lla_to_ned(latitude_deg: float, longitude_deg: float, altitude_m: float,
               ref_lat_deg: float, ref_lon_deg: float, ref_alt_m: float = 0.0) -> np.ndarray:
    """Geodetic position -> local NED offset [m] relative to a reference."""
    return ecef_to_ned(lla_to_ecef(latitude_deg, longitude_deg, altitude_m),
                       ref_lat_deg, ref_lon_deg, ref_alt_m)


def ned_to_lla(ned: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
               ref_alt_m: float = 0.0) -> tuple[float, float, float]:
    """Local NED offset [m] -> geodetic position."""
    return ecef_to_lla(ned_to_ecef(ned, ref_lat_deg, ref_lon_deg, ref_alt_m))


def local_lla_offset(latitude_deg: float, longitude_deg: float, delta_north_m: float,
                     delta_east_m: float, delta_down_m: float = 0.0
                     ) -> tuple[float, float, float]:
    """Small-angle local offset (flat-earth approximation, valid < 10 km).

    Returns the LLA of the point offset by (north, east, down) metres from
    the given position; altitude is positive above the ellipsoid.
    """
    lat = latitude_deg + delta_north_m / 111320.0
    lon = longitude_deg + delta_east_m / (
        111320.0 * max(math.cos(math.radians(latitude_deg)), 0.01))
    return lat, lon, -delta_down_m


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Euler (roll, pitch, yaw) [rad] -> Hamilton quaternion [w, x, y, z]."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def quaternion_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    """Hamilton quaternion -> (roll, pitch, yaw) [rad]."""
    w, x, y, z = q / np.linalg.norm(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def rotation_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body(FRD)-to-world(NED) rotation matrix from Euler angles."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def wrap_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
