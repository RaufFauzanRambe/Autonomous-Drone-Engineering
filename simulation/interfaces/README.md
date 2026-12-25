# C++ Interfaces

Header-only contracts bridging the Python simulation to firmware-in-the-
loop (FITL) builds. The Python models remain authoritative; these headers
define the ABI a pybind11 wrapper (or native re-implementation) must
provide.

| Header | Contract |
| --- | --- |
| `simulation_interface.hpp` | `ISimulation`: init/step/reset lifecycle |
| `model_interface.hpp` | `IModel`: plug-in vehicle/environment models |
| `sensor_interface.hpp` | `ISimSensor`: truth -> sensor reading |

Build the interface library with CMake:

```bash
cmake -S ../.. -B build -DADE_BUILD_SIM_INTERFACES=ON
```
