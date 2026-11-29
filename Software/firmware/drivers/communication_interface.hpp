#ifndef ADE_FIRMWARE_COMMUNICATION_INTERFACE_HPP
#define ADE_FIRMWARE_COMMUNICATION_INTERFACE_HPP

#include <cstddef>
#include <cstdint>

namespace ade {
namespace drivers {

enum class LinkState { Closed, Open, Error };

/** Byte-stream link contract (RC, telemetry radio, blackbox transport). */
class ILink {
 public:
  virtual ~ILink() = default;

  virtual bool open() = 0;
  virtual void close() = 0;
  virtual LinkState state() const = 0;

  /// @return bytes sent, or -1 on error.
  virtual int send(const std::uint8_t* data, std::size_t length) = 0;

  /// Non-blocking receive; false when no bytes are pending.
  virtual bool receive(std::uint8_t* buffer, std::size_t capacity, std::size_t& received) = 0;
};

}  // namespace drivers
}  // namespace ade

#endif  // ADE_FIRMWARE_COMMUNICATION_INTERFACE_HPP
