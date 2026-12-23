"""Tests for the coordinate transform library."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "coordinate-systems"))

from coordinate_model import (
    ecef_to_ned,
    ecef_to_lla,
    euler_to_quaternion,
    lla_to_ecef,
    lla_to_ned,
    local_lla_offset,
    ned_rotation,
    ned_to_ecef,
    ned_to_lla,
    quaternion_to_euler,
    rotation_from_euler,
    wrap_angle,
)

REF = (52.3718, 4.8962, 0.0)   # Amsterdam-ish test field


def test_lla_ecef_round_trip():
    for lat, lon, alt in [(0.0, 0.0, 0.0), (45.0, 9.0, 500.0), (-33.86, 151.2, 100.0)]:
        ecef = lla_to_ecef(lat, lon, alt)
        assert ecef.shape == (3,)
        lat2, lon2, alt2 = ecef_to_lla(ecef)
        assert abs(lat2 - lat) < 1e-6
        assert abs(lon2 - lon) < 1e-6
        assert abs(alt2 - alt) < 0.01


def test_ecef_magnitude_at_equator():
    from coordinate_model import WGS84_A
    ecef = lla_to_ecef(0.0, 0.0, 0.0)
    assert abs(np.linalg.norm(ecef) - WGS84_A) < 1.0


def test_ned_round_trip():
    ned = np.array([100.0, -250.0, 30.0])
    ecef = ned_to_ecef(ned, *REF)
    back = ecef_to_ned(ecef, *REF)
    assert np.allclose(back, ned, atol=1e-6)


def test_lla_ned_small_offset():
    north = 111.32  # metres
    ned = lla_to_ned(REF[0] + north / 111320.0 * 1.0, REF[1], 0.0, *REF)
    assert abs(ned[0] - 111.32) < 0.05
    assert abs(ned[1]) < 0.01
    assert abs(ned[2]) < 0.01


def test_local_lla_offset_matches_full_chain():
    delta = (1000.0, 500.0, -3.0)
    approx = local_lla_offset(REF[0], REF[1], *delta)
    exact = ned_to_lla(np.array(delta), *REF)
    # Flat-earth approximation error stays below ~1 m over a 1.1 km offset.
    assert abs(approx[0] - exact[0]) < 2e-5
    assert abs(approx[1] - exact[1]) < 2e-5


def test_ned_rotation_is_orthonormal():
    rot = ned_rotation(REF[0], REF[1])
    assert np.allclose(rot @ rot.T, np.eye(3), atol=1e-12)
    assert abs(np.linalg.det(rot) - 1.0) < 1e-12


def test_euler_quaternion_round_trip():
    for roll, pitch, yaw in [(0.1, -0.2, 0.3), (1.5, 0.0, -3.0), (0.0, 0.0, 3.14159)]:
        q = euler_to_quaternion(roll, pitch, yaw)
        assert abs(np.linalg.norm(q) - 1.0) < 1e-12
        back = quaternion_to_euler(q)
        assert abs(back[0] - roll) < 1e-9
        assert abs(back[1] - pitch) < 1e-9
        assert abs(wrap_angle(back[2] - yaw)) < 1e-9


def test_rotation_from_euler_maps_body_up_to_world_up():
    """Body -z (thrust up) must map to world -z at level attitude."""
    rot = rotation_from_euler(0.0, 0.0, 0.0)
    body_up = np.array([0.0, 0.0, -1.0])
    assert np.allclose(rot @ body_up, [0.0, 0.0, -1.0])
    # Yaw rotation of 90 deg: body x (front) -> world y (east).
    rot = rotation_from_euler(0.0, 0.0, math.pi / 2)
    assert np.allclose(rot @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0], atol=1e-12)
