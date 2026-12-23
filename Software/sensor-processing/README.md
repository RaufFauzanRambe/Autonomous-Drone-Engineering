# Sensor Processing

Acquisition, filtering, calibration and validation of raw sensor data,
feeding the navigation stack with clean, consistent samples.

## Layout

| Path | Contents |
| --- | --- |
| `interfaces/` | Sensor sample data types (Python) and reader contract (C++) |
| `acquisition/` | Threaded sensor readers and synchronised acquisition bus |
| `filtering/` | Moving average, first-order low-pass, linear Kalman filter |
| `calibration/` | Accelerometer 6-position calibration, bias/scale model |
| `validation/` | Range, freshness and stuck-value checks; data quality scoring |
| `tests/` | Unit tests for filtering and validation |

## Pipeline

```
driver -> SensorReader (rate, callback) -> DataAcquisitionBus (sync stamps)
  -> SensorValidator (range/freshness/stuck) -> filters (moving avg / LPF / KF)
  -> QualityScorer -> navigation (EKF) and telemetry
```

## Quick start

```bash
pytest tests/

python - <<'PY'
import sys; sys.path.insert(0, "filtering")
from low_pass_filter import LowPassFilter
lpf = LowPassFilter(cutoff_hz=30.0)
print(lpf.update(1.0, dt=0.001))
PY
```

## Units

Every sample carries SI values in the vehicle frames (FRD body for the IMU,
NED world for GPS-derived quantities); see
`../navigation/coordinate-systems/coordinate_reference.md`.
