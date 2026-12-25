#ifndef ADE_SIM_MODEL_INTERFACE_HPP
#define ADE_SIM_MODEL_INTERFACE_HPP

#include <cstddef>
#include <cstdint>

namespace ade {
namespace sim {

/** Plug-in model contract (vehicle, environment, physics). */
class IModel {
 public:
  virtual ~IModel() = default;

  /// Stable model identifier, e.g. "physics.quadrotor/1".
  virtual const char* model_id() const = 0;

  /// Semantic version of the model implementation.
  virtual const char* model_version() const = 0;

  /// Reset internal state (seeds, caches) to the initial condition.
  virtual void reset(std::uint32_t seed) = 0;

  /**
   * Advance the model by dt seconds.
   * @param inputs  model-specific input block (owned by the caller).
   * @param outputs model-specific output block (filled by the model).
   * @param dt_s    time step in seconds (> 0).
   */
  virtual bool step(const void* inputs, void* outputs, double dt_s) = 0;
};

/** Registry interface used by the simulation runner. */
class IModelRegistry {
 public:
  virtual ~IModelRegistry() = default;
  virtual std::size_t count() const = 0;
  virtual IModel* at(std::size_t index) const = 0;
  virtual bool add(IModel* model) = 0;
};

}  // namespace sim
}  // namespace ade

#endif  // ADE_SIM_MODEL_INTERFACE_HPP
