# Software

The ADE-450 software stack: real-time firmware, guidance/navigation/control
(GNC), sensor processing, telemetry and diagnostics.

## Modules

| Module | Purpose | Language |
| --- | --- | --- |
| `firmware/` | Flight-controller application skeleton: init, configuration, status, driver contracts | C++17 |
| `control-system/` | Cascaded PID controllers (rate / attitude / position) and vehicle model | Python + C++ |
| `sensor-processing/` | Acquisition, filtering (moving average, low-pass, Kalman), calibration, validation | Python |
| `navigation/` | Coordinate transforms, localization, state estimation (EKF), mapping, mission management | Python |
| `telemetry/` | Message schema, framed protocol, logging, export and monitoring | Python |
| `diagnostics/` | Health monitoring, error catalog, logging, performance metrics, reports | Python |

## Data flow

```
sensors -> sensor-processing (filter/calibrate/validate) -> navigation (EKF, mission)
       -> control-system (cascade PIDs) -> mixer -> firmware (DShot out) -> motors
                     telemetry (downlink) <- diagnostics (health/errors) <-+
```

## Running the tests

```bash
pytest                     # every Python unit/integration test in software/ and simulation/
# firmware host tests only:
cmake -S software/firmware -B build/fw -DADE_HOST_BUILD=ON
cmake --build build/fw && ctest --test-dir build/fw
```

## Conventions

* Units: SI (m, m/s, rad, rad/s, kg, s). Degrees only at configuration
  boundaries.
* Frames: NED world, FRD body - see `navigation/coordinate-systems/coordinate_reference.md`.
* All public interfaces are declared once (`.hpp` for C++, module docstrings
  for Python) and documented with intended use and failure behaviour.
* Configuration is external: YAML for parameters, JSON for hardware profiles
  and schemas.
