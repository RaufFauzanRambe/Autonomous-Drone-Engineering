"""Tests for drone model schemas and parameter consistency."""

import json
import sys
from pathlib import Path

import yaml

BASE = Path(__file__).resolve().parents[1]
for sub in ("model-definitions", "geometry", "mass-properties", "components"):
    sys.path.insert(0, str(BASE / sub))

from drone_model import DroneModel, Propulsion          # noqa: E402
from mass_model import MassItem, MassModel               # noqa: E402
from frame_model import FrameModel                       # noqa: E402
from component_model import ComponentCatalog             # noqa: E402

PARAMS_PATH = BASE / "model-definitions" / "drone_parameters.yaml"
MASS_PATH = BASE / "mass-properties" / "mass_properties.yaml"
SCHEMA_PATH = BASE / "model-definitions" / "drone_schema.json"


def test_drone_parameters_load_and_match_schema():
    parameters = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    for key in schema["required"]:
        assert key in parameters
    vehicle = parameters["vehicle"]
    assert vehicle["name"] == "ade-450"
    assert len(vehicle["inertia"]) == 3
    for key in schema["properties"]["propulsion"]["required"]:
        assert key in parameters["propulsion"]


def test_mass_budget_matches_declared_total():
    mass_cfg = yaml.safe_load(MASS_PATH.read_text(encoding="utf-8"))
    parameters = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))
    mass = MassModel()
    for entry in mass_cfg["items"]:
        mass.add(MassItem(
            name=entry["name"],
            mass_kg=float(entry["mass_kg"]),
            position_m=tuple(float(v) for v in entry["position_m"]),
            inertia_diag=tuple(float(v) for v in entry.get("inertia_diag", (0, 0, 0))),
        ))
    assert abs(mass.total_mass() - parameters["vehicle"]["mass_kg"]) < 0.002
    assert len(mass.items) == 15


def test_reference_drone_is_plausible():
    drone = DroneModel()
    issues = drone.validate()
    assert issues == [], issues
    assert 1.5 < drone.max_thrust_to_weight() < 6.0
    assert 600 < drone.hover_motor_omega() < 700


def test_frame_motor_positions_match_firmware_map():
    """Geometry motor offsets must match the firmware hardware profile."""
    frame = FrameModel()
    profile = json.loads((BASE / "../../software/firmware/config/hardware_profile.json")
                         .resolve().read_text(encoding="utf-8"))
    firmware = sorted(
        tuple(round(v, 3) for v in motor["position_body_m"])
        for motor in profile["motor_map"].values())
    geometry = sorted(tuple(round(v, 3) for v in pos[:2]) + (0.0,)
                      for pos in frame.motor_positions())
    assert geometry == firmware


def test_prop_clearance_is_positive():
    frame = FrameModel()
    assert frame.tip_clearance_between_props() > 0.01


def test_component_catalog_loads():
    catalog = ComponentCatalog.from_json()
    assert len(catalog) >= 10
    motors = catalog.by_category("motor")
    assert len(motors) == 1 and motors[0].quantity == 4
    assert catalog.total_power_w() > 0
    # Catalog motor mass x 4 matches the mass budget motor entries.
    assert abs(motors[0].mass_kg * 4 - 4 * 0.078) < 1e-9


def test_mass_inertia_is_symmetric_and_positive():
    mass_cfg = yaml.safe_load(MASS_PATH.read_text(encoding="utf-8"))
    mass = MassModel()
    for entry in mass_cfg["items"]:
        mass.add(MassItem(name=entry["name"], mass_kg=float(entry["mass_kg"]),
                          position_m=tuple(float(v) for v in entry["position_m"]),
                          inertia_diag=tuple(float(v) for v in entry.get(
                              "inertia_diag", (0, 0, 0)))))
    tensor = mass.inertia_about_com()
    assert tensor[0][0] > 0 and tensor[1][1] > 0 and tensor[2][2] > 0
    assert tensor[2][2] > tensor[0][0]   # Izz > Ixx for a quadrotor
    # Off-diagonal terms are small (roughly symmetric build).
    assert abs(tensor[0][1]) < 0.005 and abs(tensor[0][2]) < 0.005
