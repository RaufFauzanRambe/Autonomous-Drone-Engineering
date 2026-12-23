# Common

Shared foundations of the simulation suite.

| File | Contents |
| --- | --- |
| `constants.py` | Physical constants (WGS-84, ISA, Earth rate) |
| `coordinate_systems.py` | LLA/ECEF/NED transforms, quaternion utilities |
| `simulation_config.py` | `SimulationConfig` dataclass + YAML loading/validation |
| `simulation_clock.py` | Fixed-step clock with event scheduling |
| `data-types.py` | Shared data types (reference listing; see note) |

Note: `data-types.py` carries a hyphenated filename (project convention for
reference documents); it is loaded via ``importlib`` in tests, not by a
regular import statement.

## Conventions

NED world, FRD body, SI units, Hamilton quaternions [w, x, y, z] - identical
to `software/navigation/coordinate-systems/coordinate_reference.md`.
