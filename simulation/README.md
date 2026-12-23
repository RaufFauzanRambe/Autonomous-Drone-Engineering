# Simulation

Simulation suite for the ADE-450: environments, vehicle models, physics,
sensor models, scenarios and validation tests.

```
environments/      worlds: terrain, weather, lighting, obstacles, assets
drone-models/      parameterised vehicle (geometry, mass, components, visuals)
physics-simulation/ rigid-body dynamics, ISA environment models, integrators
sensor-simulation/ IMU / GPS / barometer / camera models with noise
scenarios/        scenario schema, validator and scenario library
common/           shared types, config, clock, coordinates, constants
interfaces/       C++ bridge interfaces (pybind11-ready)
results/          generated data (raw, processed, plots, reports)
tests/            unit / integration / validation tests + fixtures
```

## Installation

```bash
pip install -r requirements.txt
```

## Quick start

```bash
# 1. Validate a scenario description
python scenarios/scenario-validator.py scenarios/basic/basic_simulation.yaml

# 2. Run the model consistency checks
python drone-models/model-validation/validate_model.py

# 3. Run the physics sanity checks
python physics-simulation/validation/physics_validation.py

# 4. Run the full test suite
python -m pytest tests -q

# 5. Regression suite (validates and smoke-runs all scenarios)
python scenarios/regression/regression_test.py
```

## Conventions

* World frame NED (x north, y east, z down); body frame FRD.
* Vehicle parameters mirror `software/control-system/models/simulation_parameters.yaml`
  and `hardware/` documentation; the regression suite checks consistency.
* Every model class accepts an optional config dict and falls back to
  built-in ADE-450 defaults, so tests run without loading YAML.
* Randomness is seed-driven for reproducibility (see `common/simulation_config.py`).
