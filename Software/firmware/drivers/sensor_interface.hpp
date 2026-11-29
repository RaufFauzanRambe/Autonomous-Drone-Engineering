#ifndef ADE_FIRMWARE_SENSOR_INTERFACE_HPP
#define ADE_FIRMWARE_SENSOR_INTERFACE_HPP

#include <cstdint>

namespace ade {
namespace drivers {

/** Generic sensor reading; interpretation depends on the sensor type. */
struct SensorReading {
  static constexpr std::uint8_t kMaxValues = 8;
  float values[kMaxValues] = {0.0F};  ///< channel values, SI units
  std::uint8_t count{0};              ///< number of valid entries in values
  std::uint32_t timestamp_ms{0};
  bool valid{false};
};

/** Periodic sensor contract implemented by all sensor drivers. */
class ISensor {
 public:
  virtual ~ISensor() = default;

  /// Configure and start the sensor. Returns false when unusable.
  virtual bool init() = 0;

  /// Short hardware test (chip id / sanity); false means replace sensor.
  virtual bool self_test() = 0;

  /// Non-blocking read; false when no fresh sample exists.
  virtual bool read(SensorReading& out) = 0;

  /// Health based on last read: false after read errors/timeouts.
  virtual bool is_healthy() const = 0;
};

}  // namespace drivers
}  // namespace ade

#endif  // ADE_FIRMWARE_SENSOR_INTERFACE_HPP
