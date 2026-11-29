#ifndef ADE_FIRMWARE_POWER_MONITOR_INTERFACE_HPP
#define ADE_FIRMWARE_POWER_MONITOR_INTERFACE_HPP

#include <cstdint>

namespace ade {
namespace drivers {

/** Battery telemetry sample, all SI units. */
struct PowerSample {
  float bus_voltage_v{0.0F};
  float current_a{0.0F};
  float power_w{0.0F};
  float consumed_mah{0.0F};
  float per_cell_v{0.0F};
  bool valid{false};
};

/** Battery monitor contract (INA226 + shunt on the PDB). */
class IPowerMonitor {
 public:
  virtual ~IPowerMonitor() = default;

  virtual bool init() = 0;

  /// Non-blocking read of the latest shunt/bus measurement.
  virtual bool read(PowerSample& out) = 0;

  /// Last known state of charge in percent (0-100).
  virtual float state_of_charge_pct() const = 0;
};

}  // namespace drivers
}  // namespace ade

#endif  // ADE_FIRMWARE_POWER_MONITOR_INTERFACE_HPP
