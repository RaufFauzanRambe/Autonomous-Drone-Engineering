# Navigation

Coordinate transforms, localization, state estimation, mapping and mission
management for the ADE-450.

## Layout

| Path | Contents |
| --- | --- |
| `coordinate-systems/` | WGS-84 / ECEF / NED transforms and the frame reference |
| `localization/` | GPS+IMU localization fusion model |
| `state-estimation/` | 6-state position/velocity EKF |
| `mapping/` | Occupancy grid model and its JSON format |
| `mission-management/` | Mission schema (JSON Schema) and validator |
| `tests/` | Unit tests for coordinates and localization |

## Conventions

See `coordinate-systems/coordinate_reference.md` - NED world frame, FRD
body frame, WGS-84 ellipsoid for geodetic data, Hamilton quaternions.

## Quick start

```bash
pytest tests/
```

```python
import sys; sys.path.insert(0, "coordinate-systems")
from coordinate_model import lla_to_ecef
print(lla_to_ecef(52.3, 4.9, 0.0))
```
