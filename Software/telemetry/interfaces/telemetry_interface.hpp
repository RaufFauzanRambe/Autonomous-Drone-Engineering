#ifndef ADE_TELEMETRY_INTERFACE_HPP
#define ADE_TELEMETRY_INTERFACE_HPP

#include <cstddef>
#include <cstdint>

namespace ade {
namespace telemetry {

/** Binary frame sink (UART radio, UDP bridge, blackbox). */
class ITelemetrySink {
 public:
  virtual ~ITelemetrySink() = default;

  /// @return bytes accepted, or -1 on link error.
  virtual int send_frame(const std::uint8_t* frame, std::size_t length) = 0;
};

/** Binary frame source (parser side, e.g. ground station link). */
class ITelemetrySource {
 public:
  virtual ~ITelemetrySource() = default;

  /// Non-blocking; false when no complete frame is available.
  virtual bool receive_frame(std::uint8_t* buffer, std::size_t capacity,
                             std::size_t& length) = 0;
};

constexpr std::uint8_t kStartByte0 = 0xA5;
constexpr std::uint8_t kStartByte1 = 0x5A;
constexpr std::uint16_t kMaxPayloadBytes = 1024;

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) as used by protocol v1.
std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t length);

}  // namespace telemetry
}  // namespace ade

#endif  // ADE_TELEMETRY_INTERFACE_HPP
