#ifndef ADE_SIM_SIMULATION_INTERFACE_HPP
#define ADE_SIM_SIMULATION_INTERFACE_HPP

#include <cstdint>

namespace ade {
namespace sim {

/** Simulation status codes. */
enum class SimStatus : std::uint8_t {
  Ok = 0,
  NotInitialised,
  InvalidConfig,
  Diverged,        ///< non-finite state detected
  Timeout,
};

/** Immutable simulation step result. */
struct StepResult {
  SimStatus status{SimStatus::Ok};
  double time_s{0.0};
  std::uint64_t steps{0};
};

/** Abstract simulation session. */
class ISimulation {
 public:
  virtual ~ISimulation() = default;

  /// Load a scenario/world/drone description (YAML path or in-memory doc).
  virtual SimStatus init(const char* scenario_path) = 0;

  /// Advance by dt seconds; returns the step outcome.
  virtual StepResult step(double dt_s) = 0;

  /// Run until duration_s or first failure; returns the final result.
  virtual StepResult run(double duration_s) = 0;

  /// Access the current 13-state [pos, vel, quat, omega].
  virtual const double* state13() const = 0;

  virtual double time_s() const = 0;

  /// Reset to the initial conditions of the loaded scenario.
  virtual SimStatus reset() = 0;
};

}  // namespace sim
}  // namespace ade

#endif  // ADE_SIM_SIMULATION_INTERFACE_HPP
