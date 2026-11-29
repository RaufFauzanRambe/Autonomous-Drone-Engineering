# Firmware

Host-buildable application skeleton for the ADE-FC-H743 flight controller.
It demonstrates the production structure: configuration, system
initialisation, status management and driver contracts.

## Layout

| Path | Contents |
| --- | --- |
| `include/` | Public types (`firmware_types.hpp`), configuration (`firmware_config.hpp`), version macros |
| `src/` | `main.cpp`, `system_init.cpp`, `system_status.cpp`, `configuration.cpp` |
| `drivers/` | Hardware abstraction contracts (sensor, communication, power) |
| `config/` | `firmware_config.yaml` (runtime parameters), `hardware_profile.json` (pin map) |
| `tests/` | Host unit tests (`test_configuration.cpp`, `test_system_status.cpp`) |

## Build

Host build (unit tests, no target hardware required):

```bash
cmake -S . -B build-host -DADE_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

Cross build for the flight controller (requires `arm-none-eabi-gcc`):

```bash
cmake -S . -B build-fc -DADE_FIRMWARE_TARGET=ON \
      -DCMAKE_TOOLCHAIN_FILE=<your-stm32-toolchain.cmake>
cmake --build build-fc
```

PlatformIO (equivalent cross build):

```bash
pio run -e ade-fc-h743
```

## On-target notes

* The hardware contracts in `drivers/` are implemented by the concrete
  peripherals described in `hardware/`; on the host build they fall back to
  stubs so the full application structure still runs.
* The scheduler in `main.cpp` mirrors the timing budget in
  `hardware/flight-controller/controller_overview.md` (1 kHz rate loop,
  500 Hz attitude, 100 Hz navigation, 10 Hz telemetry).
* The configuration loader parses the flat `key: value` subset of YAML used
  by `config/firmware_config.yaml`; a production build links a full YAML
  parser with identical structure.
