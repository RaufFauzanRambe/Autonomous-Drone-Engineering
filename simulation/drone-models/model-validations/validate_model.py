"""CLI: validate drone-model consistency against the parameter files.

Checks:
  1. mass_properties.yaml component sum == drone_parameters.yaml mass (+/- 2 g)
  2. physical plausibility (inertia, thrust-to-weight, hover throttle)
  3. geometry consistency (wheelbase vs motor offsets, prop clearance)

Exit code 0 = valid, 1 = issues found.
"""

from __future__ import annotations

import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]


def load_yaml(path):
    import yaml
    with open(path, encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def main() -> int:
    # sys.path setup: flat imports of the sibling model modules.
    for sub in ("model-definitions", "geometry", "mass-properties", "components"):
        sys.path.insert(0, str(BASE / sub))

    from drone_model import DroneModel, Propulsion          # noqa: E402
    from mass_model import MassItem, MassModel               # noqa: E402
    from frame_model import FrameModel                       # noqa: E402
    from component_model import ComponentCatalog             # noqa: E402

    parameters = load_yaml(BASE / "model-definitions" / "drone_parameters.yaml")
    mass_cfg = load_yaml(BASE / "mass-properties" / "mass_properties.yaml")

    vehicle = parameters["vehicle"]
    propulsion_cfg = parameters["propulsion"]
    environment = parameters["environment"]

    drone = DroneModel(
        name=vehicle["name"],
        mass_kg=float(vehicle["mass_kg"]),
        inertia=[float(v) for v in vehicle["inertia"]],
        arm_length_m=float(propulsion_cfg["arm_length_m"]),
        gravity_mps2=float(environment["gravity_mps2"]),
        propulsion=Propulsion(
            kt=float(propulsion_cfg["thrust_coefficient_n_per_rps2"]),
            kq=float(propulsion_cfg["torque_coefficient_nm_per_rps2"]),
            max_motor_omega=float(propulsion_cfg["max_motor_omega_rps"]),
        ),
    )

    mass = MassModel()
    for entry in mass_cfg["items"]:
        mass.add(MassItem(
            name=entry["name"],
            mass_kg=float(entry["mass_kg"]),
            position_m=tuple(float(v) for v in entry["position_m"]),
            inertia_diag=tuple(float(v) for v in entry.get("inertia_diag", (0, 0, 0))),
        ))

    frame = FrameModel({
        # Wheelbase = 2 x arm length (CoG-to-motor) for a symmetric X frame.
        "wheelbase_m": 2.0 * float(propulsion_cfg["arm_length_m"]),
    })

    issues: list[str] = []

    # 1. Mass budget consistency.
    component_sum = mass.total_mass()
    declared = float(vehicle["mass_kg"])
    if abs(component_sum - declared) > 0.002:
        issues.append(f"component mass sum {component_sum:.3f} kg != declared "
                      f"{declared:.3f} kg (tolerance 2 g)")

    # 2. Physical plausibility.
    issues += [f"drone: {issue}" for issue in drone.validate()]
    issues += [f"mass: {issue}" for issue in mass.validate()]

    # 3. Geometry consistency.
    motor_offsets = {tuple(round(v, 3) for v in position[:2])
                     for position in frame.motor_positions()}
    if len(motor_offsets) != 4:
        issues.append("frame must have 4 distinct motor positions")
    clearance = frame.tip_clearance_between_props()
    if clearance < 0.005:
        issues.append(f"propeller tip clearance {clearance:.3f} m < 5 mm")

    # 4. Inertia cross-check: analytic vs component build-up.
    ix, iy, iz = mass.inertia_diag_about_com()
    for axis, (built, declared_i) in zip(("x", "y", "z"), zip((ix, iy, iz), drone.inertia)):
        if abs(built - declared_i) > 0.5 * declared_i + 0.002:
            issues.append(f"I{axis} build-up {built:.4f} vs declared "
                          f"{declared_i:.4f} kg*m^2 differ by more than 50%")

    # 5. Component catalog sanity.
    catalog = ComponentCatalog.from_json(BASE / "components" / "component_catalog.json")
    if len(catalog) == 0:
        issues.append("component catalog is empty")
    hover_power = catalog.by_category("motor")
    if hover_power and abs(hover_power[0].power_w * 4 - 413.2) > 60:
        issues.append("motor catalog hover power inconsistent with power budget")

    print(f"model: {drone.name}")
    print(f"  mass: {component_sum:.3f} kg (declared {declared:.3f} kg)")
    print(f"  CoG:  ({mass.center_of_mass()[0]:+.3f}, "
          f"{mass.center_of_mass()[1]:+.3f}, {mass.center_of_mass()[2]:+.3f}) m")
    print(f"  thrust-to-weight: {drone.max_thrust_to_weight():.2f}")
    print(f"  hover throttle:    {drone.hover_throttle_fraction():.2f}")
    print(f"  catalog components: {len(catalog)}")

    if issues:
        print("issues:")
        for issue in issues:
            print(f"  - {issue}")
        print("RESULT: INVALID")
        return 1
    print("RESULT: VALID")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
