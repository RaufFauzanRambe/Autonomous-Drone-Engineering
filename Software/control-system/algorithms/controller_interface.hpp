#ifndef ADE_CONTROL_CONTROLLER_INTERFACE_HPP
#define ADE_CONTROL_CONTROLLER_INTERFACE_HPP

#include <array>
#include <cstdint>

namespace ade {
namespace control {

/** Vehicle state sample used by every controller (SI units, FRD body/NED). */
struct VehicleState {
  std::array<float, 3> position_ned_m{};
  std::array<float, 3> velocity_ned_mps{};
  std::array<float, 3> attitude_euler_rad{};    ///< roll, pitch, yaw
  std::array<float, 3> rate_body_rads{};
  float collective_thrust{0.0F};                ///< 0..1 of max thrust
  float dt_s{0.0F};
};

/** Reference (setpoint) for the cascade. */
struct ControlReference {
  std::array<float, 3> position_sp_ned_m{};
  std::array<float, 3> velocity_sp_ned_mps{};
  std::array<float, 3> attitude_sp_euler_rad{};
  std::array<float, 3> rate_sp_body_rads{};
  float collective_thrust_sp{0.5F};
};

/** Output of one controller update. */
struct ControlOutput {
  std::array<float, 3> torque_command{};   ///< normalised [-1, 1]
  float thrust_command{0.5F};              ///< normalised [0, 1]
  std::array<float, 3> rate_sp_rads{};     ///< for the next inner loop
  bool saturated{false};
};

/** Abstract cascade stage. Implemented in firmware; mirrors Python models. */
class IController {
 public:
  virtual ~IController() = default;

  virtual const char* name() const = 0;

  /// One controller step. Must be called at the loop rate of the stage.
  virtual ControlOutput update(const ControlReference& ref, const VehicleState& state) = 0;

  /// Clear integral and derivative memory (arming, mode switch).
  virtual void reset() = 0;
};

}  // namespace control
}  // namespace ade

#endif  // ADE_CONTROL_CONTROLLER_INTERFACE_HPP
