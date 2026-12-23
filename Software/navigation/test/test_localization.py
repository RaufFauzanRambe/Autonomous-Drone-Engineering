"""Tests for localization fusion and the state estimator."""

import sys
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "coordinate-systems"))
sys.path.insert(0, str(BASE / "localization"))
sys.path.insert(0, str(BASE / "state-estimation"))
sys.path.insert(0, str(BASE / "mission-management"))

from coordinate_model import local_lla_offset
from localization_model import LocalizationConfig, LocalizationModel
from state_estimator import EstimationConfig, StateEstimator
from mission_validator import MissionValidator

REF = LocalizationConfig()


def build_mission(offsets_m):
    home = {"latitude_deg": 52.3718, "longitude_deg": 4.8962, "altitude_msl_m": 0.0}
    waypoints = []
    for i, (n, e, alt) in enumerate(offsets_m):
        lat, lon, _ = local_lla_offset(home["latitude_deg"], home["longitude_deg"], n, e)
        waypoints.append({"index": i, "latitude_deg": lat, "longitude_deg": lon,
                          "altitude_msl_m": alt, "action": "fly"})
    return {
        "mission_id": "test-mission",
        "home": home,
        "geofence_m": {"max_radius_m": 500.0, "min_altitude_msl_m": -10.0,
                       "max_altitude_msl_m": 120.0},
        "cruise_speed_mps": 8.0,
        "endurance_min": 8.0,
        "waypoints": waypoints,
    }


def test_localization_tracks_stationary_vehicle():
    model = LocalizationModel(LocalizationConfig())
    for _ in range(20):
        model.propagate(np.zeros(3), dt=0.1)          # no acceleration
        lat, lon = REF.home_latitude_deg, REF.home_longitude_deg
        model.correct_gps(lat, lon, 0.0, np.zeros(3))  # fixes at home
    assert np.linalg.norm(model.solution.position_ned) < 0.5
    assert model.solution.gps_valid


def test_localization_converges_to_moving_gps():
    model = LocalizationModel(LocalizationConfig())
    truth = np.array([50.0, 0.0, -10.0])               # NED, 10 m above origin
    lat, lon, alt = local_lla_offset(REF.home_latitude_deg, REF.home_longitude_deg,
                                     truth[0], truth[1], truth[2])
    for _ in range(50):
        model.propagate(np.zeros(3), dt=0.1)
        model.correct_gps(lat, lon, alt, np.zeros(3))
    error = np.linalg.norm(model.solution.position_ned - truth)
    assert error < 2.0


def test_localization_rejects_far_fix():
    model = LocalizationModel(LocalizationConfig())
    far = local_lla_offset(REF.home_latitude_deg, REF.home_longitude_deg, 5000.0, 0.0)
    model.correct_gps(far[0], far[1], 0.0)
    assert model.solution.rejected_fixes == 1
    assert not model.solution.gps_valid
    assert np.linalg.norm(model.solution.position_ned) < 1e-9


def test_ekf_free_fall_predicts_correct_velocity():
    ekf = StateEstimator()
    dt = 0.01
    for _ in range(100):                                # 1 s of free fall
        ekf.predict(np.array([0.0, 0.0, 9.80665]), dt)  # gravity pulls +z (down)
    assert abs(ekf.velocity[2] - 9.80665) < 0.02
    assert abs(ekf.position[2] - 0.5 * 9.80665) < 0.02


def test_ekf_converges_to_gps_position():
    ekf = StateEstimator(EstimationConfig(pos_sigma_m=1.0, initial_covariance=100.0))
    truth = np.array([30.0, -20.0, -5.0])
    rng = np.random.default_rng(3)
    for _ in range(40):
        ekf.predict(np.zeros(3), dt=0.02)
        ekf.update_position(truth + rng.normal(0, 0.5, 3))
    assert np.linalg.norm(ekf.position - truth) < 1.0
    assert np.all(np.diag(ekf.covariance) > 0)


def test_ekf_gates_bad_fixes():
    ekf = StateEstimator()
    ekf.reset(np.zeros(3))
    ekf.update_position(np.array([30.0, -20.0, -5.0]))  # far fix, rejected
    assert ekf.gps_rejected == 1
    assert np.linalg.norm(ekf.position) < 1e-6


def test_mission_validator_accepts_good_mission():
    mission = build_mission([(0, 0, 20), (100, 0, 25), (100, 100, 30), (0, 0, 5)])
    validation = MissionValidator().validate(mission)
    assert validation.ok, validation.errors


def test_mission_validator_rejects_geofence_breach():
    mission = build_mission([(0, 0, 20), (900, 0, 25)])   # 900 m out, 500 m fence
    validation = MissionValidator().validate(mission)
    assert not validation.ok
    assert any("geofence" in e.message for e in validation.errors)


def test_mission_validator_rejects_endurance_violation():
    mission = build_mission([(0, 0, 20), (2000, 0, 25)])
    mission["cruise_speed_mps"] = 0.5                     # way too slow
    validation = MissionValidator().validate(mission)
    assert not validation.ok
    assert any("endurance" in e.message for e in validation.errors)


def test_mission_validator_rejects_missing_field():
    mission = build_mission([(0, 0, 20)])
    del mission["home"]
    validation = MissionValidator().validate(mission)
    assert not validation.ok
    assert any("home" in e.message for e in validation.errors)
