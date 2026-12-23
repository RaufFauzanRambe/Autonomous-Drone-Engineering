#ifndef ADE_SENSOR_PROC_SENSOR_INTERFACE_HPP
#define ADE_SENSOR_PROC_SENSOR_INTERFACE_HPP

#include <cstdint>

namespace ade {
namespace sensor {

/** Generic timestamped reading (mirrors interfaces/sensor_data.py). */
struct SensorReading {
  static constexpr std::uint8_t kMaxChannels = 8;
  float values[kMaxChannels] = {0.0F};  ///< SI units, frame per sensor type
  std::uint8_t count{0};
  std::uint64_t timestamp_us{0};
  bool valid{false};
};

/** Callback sink for processed samples. */
class ISampleSink {
 public:
  virtual ~ISampleSink() = default;
  virtual void on_sample(const SensorReading& reading) = 0;
};

/** Abstract processing stage: filter, calibrator or validator. */
class IProcessingStage {
 public:
  virtual ~IProcessingStage() = default;

  /// Transform one raw reading; false output marks the sample invalid.
  virtual bool process(SensorReading& io_reading) = 0;

  /// Clear internal state (integral memory, buffers).
  virtual void reset() = 0;
};

}  // namespace sensor
}  // namespace ade

#endif  // ADE_SENSOR_PROC_SENSOR_INTERFACE_HPP
