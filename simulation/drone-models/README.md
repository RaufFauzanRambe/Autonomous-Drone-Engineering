# Drone Models

Parameterised vehicle model of the ADE-450: geometry, mass properties,
components and visual proxies.

## Layout

| Path | Contents |
| --- | --- |
| `model-definitions/` | `DroneModel` aggregate + `drone_parameters.yaml` + schema |
| `geometry/` | `FrameModel`: wheelbase, motor positions, bounding box |
| `mass-properties/` | `MassModel`: components -> CoG, inertia tensor (parallel axis) |
| `components/` | `ComponentModel` + catalog (motors, ESCs, battery, avionics) |
| `visual-models/` | `VisualModel` proxy for rendering assets |
| `model-validation/` | `validate_model.py` CLI + `test_model_schema.py` |

## Consistency rules

1. `mass_properties.yaml` component masses sum to the `mass_kg` declared in
   `drone_parameters.yaml` (+/- 2 g tolerance).
2. Motor positions in `geometry/geometry_config.yaml` match the FRD map in
   `software/firmware/config/hardware_profile.json` (motor_map).
3. `kt`/`kq` thrust/torque coefficients match
   `software/control-system/models/simulation_parameters.yaml`.

`validate_model.py` checks all three (exit code 0/1) and runs in CI.
