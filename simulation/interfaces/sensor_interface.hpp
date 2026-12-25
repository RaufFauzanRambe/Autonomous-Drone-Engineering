#ifndef ADE_SIM_SENSOR_INTERFACE_HPP
#define ADE_SIM_SENSOR_INTERFACE_HPP

#include <cstdint>

namespace ade {
namespace sim {

/** Ground-truth block consumed by every sensor model. */
struct TruthState {
  double position_ned_m[3];
  double velocity_ned_mps[3];
  double attitude_quat_wxyz[4];
  double body_rates_rads[3];
  double specific_force_body_mps2[3];
  double altitude_msl_m;
  double time_s;
};

/** Generic measurement block (interpretation per sensor type). */
struct SensorReading {
  static constexpr std::uint8_t kMaxChannels = 16;
  double values[kMaxChannels]{};
  std::uint8_t count{0};
  bool valid{false};
};

/** Abstract sensor model: truth in, measurement out. */
class ISimSensor {
 public:
  virtual ~ISimSensor() = default;

  virtual const char* sensor_id() const = 0;

  /// Configure from a key/value parameter map (sensor *parameters.yaml).
  virtual bool configure(const char* key, double value) = 0;

  /// Produce one measurement for the current truth state.
  virtual SensorReading update(const TruthState& truth, double dt_s) = 0;

  /// Seed the internal RNG for reproducibility.
  virtual void reseed(std::uint32_t seed) = 0;
};

}  // namespace sim
}  // namespace ade

#endif  // ADE_SIM_SENSOR_INTERFACE_HPP
