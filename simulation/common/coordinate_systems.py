"""Coordinate transforms shared by the simulation (NED/FRD/WGS-84).

Mirrors software/navigation/coordinate-systems/coordinate_model.py; kept
self-contained so the simulation suite runs standalone.
"""

from __future__ import annotations

import math

import numpy as np

from constants import WGS84_A, WGS84_E2, M_PER_DEG_LAT


def lla_to_ecef(latitude_deg: float, longitude_deg: float,
                altitude_m: float) -> np.ndarray:
    """LLA -> ECEF [m] (WGS-84)."""
    lat = math.radians(latitude_deg)
    lon = math.radians(longitude_deg)
    sin_lat = math.sin(lat)
    prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return np.array([
        (prime_vertical + altitude_m) * math.cos(lat) * math.cos(lon),
        (prime_vertical + altitude_m) * math.cos(lat) * math.sin(lon),
        (prime_vertical * (1.0 - WGS84_E2) + altitude_m) * sin_lat,
    ])


def ecef_to_lla(ecef: np.ndarray, iterations: int = 8) -> tuple[float, float, float]:
    """ECEF -> LLA via convergent latitude iteration."""
    x, y, z = float(ecef[0]), float(ecef[1]), float(ecef[2])
    p = math.hypot(x, y)
    lon = math.atan2(y, x)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(iterations):
        sin_lat = math.sin(lat)
        prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        lat = math.atan2(z + WGS84_E2 * prime_vertical * sin_lat, p)
    sin_lat = math.sin(lat)
    prime_vertical = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    altitude = p / math.cos(lat) - prime_vertical
    return math.degrees(lat), math.degrees(lon), altitude


def ned_rotation_matrix(latitude_deg: float, longitude_deg: float) -> np.ndarray:
    """ECEF -> NED rotation matrix at the reference point."""
    lat = math.radians(latitude_deg)
    lon = math.radians(longitude_deg)
    return np.array([
        [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
        [-math.sin(lon),                 math.cos(lon),                 0.0],
        [-math.cos(lat) * math.cos(lon), -math.cos(lat) * math.sin(lon), -math.sin(lat)],
    ])


def ecef_to_ned(ecef: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
                ref_alt_m: float = 0.0) -> np.ndarray:
    ref = lla_to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m)
    return ned_rotation_matrix(ref_lat_deg, ref_lon_deg) @ (np.asarray(ecef) - ref)


def ned_to_ecef(ned: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
                ref_alt_m: float = 0.0) -> np.ndarray:
    ref = lla_to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m)
    return ref + ned_rotation_matrix(ref_lat_deg, ref_lon_deg).T @ np.asarray(ned)


def lla_to_ned(latitude_deg: float, longitude_deg: float, altitude_m: float,
               ref_lat_deg: float, ref_lon_deg: float,
               ref_alt_m: float = 0.0) -> np.ndarray:
    return ecef_to_ned(lla_to_ecef(latitude_deg, longitude_deg, altitude_m),
                       ref_lat_deg, ref_lon_deg, ref_alt_m)


def ned_to_lla(ned: np.ndarray, ref_lat_deg: float, ref_lon_deg: float,
               ref_alt_m: float = 0.0) -> tuple[float, float, float]:
    return ecef_to_lla(ned_to_ecef(ned, ref_lat_deg, ref_lon_deg, ref_alt_m))


def local_lla_offset(latitude_deg: float, longitude_deg: float,
                     delta_north_m: float, delta_east_m: float,
                     delta_down_m: float = 0.0) -> tuple[float, float, float]:
    """Flat-earth local offset (valid < 10 km); altitude positive up."""
    lat = latitude_deg + delta_north_m / M_PER_DEG_LAT
    lon = longitude_deg + delta_east_m / (
        M_PER_DEG_LAT * max(math.cos(math.radians(latitude_deg)), 0.01))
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
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_angle(angle: float) -> float:
    """Wrap to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
