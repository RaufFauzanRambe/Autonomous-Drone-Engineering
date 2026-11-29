# Control Architecture

## Overview

The ADE-450 uses a classic cascaded structure. Each inner loop is an order
of magnitude faster than its outer loop, which lets them be tuned and
analysed independently.

```
                    +-------------------------------------------------+
 mission commands   |  Position controller (50 Hz)                    |  velocity setpoint (NED, m/s)
 (waypoints) ----->|  position error -> PD -> velocity setpoint -----> |
                    +-------------------------------------------------+
                    |  Attitude controller (500 Hz)                   |  body rate setpoint (rad/s)
                    |  attitude error (Euler) -> PID -> rate setpoint ->|
                    +-------------------------------------------------+
                    |  Rate controller (1 kHz)                        |  torque commands (norm.)
                    |  rate error -> PID -> normalised torque -------->|
                    +-------------------------------------------------+
                    |  Mixer / allocation                             |  motor speeds (rad/s)
                    |  [T, tau_x, tau_y, tau_z] -> sqrt(omega^2) -----> |  -> DShot600 -> ESCs
                    +-------------------------------------------------+
```

## Loop rates and budgets

| Loop | Rate | Worst-case budget | Sensor input |
| --- | --- | --- | --- |
| Rate | 1 kHz | 250 us | gyro 1 kHz |
| Attitude | 500 Hz | 300 us | attitude estimator |
| Position / velocity | 50-100 Hz | 1 ms | EKF position/velocity |
| Mission | 10 Hz | 2 ms | mission manager |

## Modes

| Mode | Active loops | Requires |
| --- | --- | --- |
| Manual | rate | RC only |
| Stabilize | attitude + rate | IMU |
| AltitudeHold | altitude (z velocity) + attitude + rate | IMU + baro/rangefinder |
| PositionHold | position + attitude + rate | + GPS + EKF |
| Mission / RTL | mission + position + attitude + rate | + navigation database |

## Failsafe behaviours

1. **RC loss** (250 ms): hold position 2 s, then land.
2. **GPS loss in PositionHold**: degrade to AltitudeHold, alert pilot.
3. **Low battery** (3.45 V/cell warning, 3.30 V/cell land): forced landing.
4. **IMU failure**: immediate disarm (attitude uncontrollable).

## Design rationale

* PID with anti-windup and derivative filtering is sufficient for the
  well-damped ADE-450 (T/W 3.3); LQR/MPC remain future work (see
  `algorithms/control_models.py` for the extension point).
* The mixer solves the 4x4 allocation matrix analytically; saturation is
  handled by thrust priority (total thrust first, yaw last).
* All gains are bench-validated starting points; tune on the bench, then
  in simulation (`simulation/scenarios/`) before flight.
