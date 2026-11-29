# Drivers

Hardware abstraction contracts for the flight firmware. Concrete
implementations bind these interfaces to the peripherals documented in
`hardware/` (see the flight controller peripheral allocation table).

## Interfaces

| Header | Contract | Bound hardware |
| --- | --- | --- |
| `sensor_interface.hpp` | `ISensor` - periodic sensing with health reporting | BMI088, BMP390, NEO-M8N |
| `communication_interface.hpp` | `ILink` - byte-stream links with state machine | SBUS RC, telemetry radio, blackbox |
| `power_monitor_interface.hpp` | `IPowerMonitor` - battery telemetry | INA226 + PDB shunt |

## Rules

1. Drivers may never block: all reads are non-blocking and return cached or
   DMA-filled data.
2. A driver that fails `init()` or `self_test()` must stay safe to call:
   `read()` returns `valid == false`.
3. Drivers own no global state; the application injects the bus access
   (as in `hardware/sensors/imu/imu_interface.hpp`).
4. Host builds provide stubs (see `src/system_init.cpp`) so the application
   and its unit tests run without hardware.

The bit-level decoders (SBUS channel unpacking, NMEA checksums, INA226
registers) live with their hardware modules under `hardware/`; firmware
drivers reuse those implementations on target.
