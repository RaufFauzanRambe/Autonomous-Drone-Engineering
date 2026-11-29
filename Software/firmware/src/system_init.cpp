#include "firmware_config.hpp"
#include "firmware_types.hpp"

#include "communication_interface.hpp"
#include "power_monitor_interface.hpp"
#include "sensor_interface.hpp"

#include <chrono>
#include <memory>

namespace ade {
namespace {

// ---------------------------------------------------------------------------
// Host-build stub drivers implementing the driver contracts. On the target
// build these are replaced by the concrete peripherals (BMI088, SBUS, ...).
// ---------------------------------------------------------------------------

class StubSensor final : public drivers::ISensor {
 public:
  bool init() override { healthy_ = true; return true; }
  bool self_test() override { return true; }
  bool read(drivers::SensorReading& out) override {
    if (!healthy_) {
      out.valid = false;
      return false;
    }
    // Level vehicle: gravity on body +Z (FRD, z down).
    out.values[0] = 0.0F;
    out.values[1] = 0.0F;
    out.values[2] = -9.80665F;
    out.values[3] = 0.0F;
    out.values[4] = 0.0F;
    out.values[5] = 0.0F;
    out.count = 6;
    out.timestamp_ms = ++ticks_;
    out.valid = true;
    return true;
  }
  bool is_healthy() const override { return healthy_; }

 private:
  bool healthy_{false};
  std::uint32_t ticks_{0};
};

class StubLink final : public drivers::ILink {
 public:
  bool open() override { state_ = drivers::LinkState::Open; return true; }
  void close() override { state_ = drivers::LinkState::Closed; }
  drivers::LinkState state() const override { return state_; }
  int send(const std::uint8_t*, std::size_t) override { return -1; }
  bool receive(std::uint8_t*, std::size_t, std::size_t& received) override {
    received = 0;
    return false;
  }

 private:
  drivers::LinkState state_{drivers::LinkState::Closed};
};

class StubPowerMonitor final : public drivers::IPowerMonitor {
 public:
  bool init() override { return true; }
  bool read(drivers::PowerSample& out) override {
    out.bus_voltage_v = 16.0F;  // 4S, ~4.0 V/cell
    out.per_cell_v = 4.0F;
    out.current_a = 2.0F;
    out.power_w = out.bus_voltage_v * out.current_a;
    out.consumed_mah = 100.0F;
    out.valid = true;
    return true;
  }
  float state_of_charge_pct() const override { return 85.0F; }
};

/** Static system context owned by the lifecycle functions. */
struct SystemContext {
  SystemState state{SystemState::Boot};
  FlightMode mode{FlightMode::Manual};
  FirmwareConfig config{};
  bool drivers_up{false};
  bool configured{false};
  std::chrono::steady_clock::time_point boot_time{std::chrono::steady_clock::now()};
  std::uint32_t loop_count{0};
  std::uint32_t loop_overruns{0};
  std::unique_ptr<StubSensor> imu;
  std::unique_ptr<StubLink> rc_link;
  std::unique_ptr<StubPowerMonitor> power;
};

SystemContext& context() {
  static SystemContext ctx;
  return ctx;
}

bool drivers_ready() {
  const SystemContext& ctx = context();
  return ctx.drivers_up && ctx.imu != nullptr && ctx.imu->is_healthy();
}

/** Allowed transitions of the flight state machine. */
bool transition_allowed(SystemState from, SystemState to) {
  if (from == to) {
    return true;
  }
  switch (from) {
    case SystemState::Boot:
      return to == SystemState::Standby || to == SystemState::Fault;
    case SystemState::Standby:
      return to == SystemState::Ready || to == SystemState::Fault;
    case SystemState::Ready:
      return to == SystemState::Armed || to == SystemState::Standby ||
             to == SystemState::Fault;
    case SystemState::Armed:
      return to == SystemState::Flight || to == SystemState::Standby ||
             to == SystemState::Failsafe || to == SystemState::Fault;
    case SystemState::Flight:
      return to == SystemState::Landing || to == SystemState::Failsafe ||
             to == SystemState::Fault;
    case SystemState::Landing:
      return to == SystemState::Standby || to == SystemState::Failsafe ||
             to == SystemState::Fault;
    case SystemState::Failsafe:
      return to == SystemState::Landing || to == SystemState::Standby ||
             to == SystemState::Fault;
    case SystemState::Fault:
      return to == SystemState::Boot;  // only via reset
  }
  return false;
}

}  // namespace

bool system_init() {
  SystemContext& ctx = context();
  if (ctx.drivers_up) {
    return true;
  }
  ctx.imu = std::make_unique<StubSensor>();
  ctx.rc_link = std::make_unique<StubLink>();
  ctx.power = std::make_unique<StubPowerMonitor>();

  const bool ok = ctx.imu->init() && ctx.power->init() && ctx.rc_link->open();
  if (!ok) {
    ctx.state = SystemState::Fault;
    return false;
  }
  ctx.drivers_up = true;
  ctx.state = SystemState::Standby;
  ctx.boot_time = std::chrono::steady_clock::now();
  return true;
}

void system_shutdown() {
  SystemContext& ctx = context();
  if (ctx.rc_link != nullptr) {
    ctx.rc_link->close();
  }
  ctx.imu.reset();
  ctx.rc_link.reset();
  ctx.power.reset();
  ctx.drivers_up = false;
  ctx.configured = false;
  ctx.state = SystemState::Boot;
}

bool system_configure(const FirmwareConfig& cfg) {
  SystemContext& ctx = context();
  if (!ctx.drivers_up) {
    return false;
  }
  ctx.config = cfg;
  ctx.configured = true;
  return true;
}

bool system_transition(SystemState next) {
  SystemContext& ctx = context();
  if (!transition_allowed(ctx.state, next)) {
    return false;
  }
  // Arming requires healthy drivers; disarm from Armed/Flight stops motors.
  if (next == SystemState::Armed && !drivers_ready()) {
    return false;
  }
  ctx.state = next;
  return true;
}

SystemState system_state() { return context().state; }

std::uint32_t system_uptime_ms() {
  if (!context().drivers_up) {
    return 0;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - context().boot_time);
  return static_cast<std::uint32_t>(ms.count());
}

DriverHealth system_driver_health() {
  DriverHealth health;
  SystemContext& ctx = context();
  health.imu = ctx.imu != nullptr && ctx.imu->is_healthy();
  health.power = ctx.power != nullptr;
  health.rc_link = ctx.rc_link != nullptr && ctx.rc_link->state() == drivers::LinkState::Open;
  // Barometer and GPS ride the same driver contracts on the target build.
  health.baro = ctx.drivers_up;
  health.gps = ctx.drivers_up;
  return health;
}

BatteryStatus system_battery_status() {
  BatteryStatus status;
  SystemContext& ctx = context();
  if (ctx.power == nullptr) {
    status.low = true;
    return status;
  }
  drivers::PowerSample sample;
  if (ctx.power->read(sample) && sample.valid) {
    status.voltage_v = sample.bus_voltage_v;
    status.current_a = sample.current_a;
    status.remaining_pct = ctx.power->state_of_charge_pct();
    status.low = sample.per_cell_v <= ctx.config.battery_warning_cell_v;
  } else {
    status.low = true;
  }
  return status;
}

const char* system_state_name(SystemState state) {
  switch (state) {
    case SystemState::Boot: return "Boot";
    case SystemState::Standby: return "Standby";
    case SystemState::Ready: return "Ready";
    case SystemState::Armed: return "Armed";
    case SystemState::Flight: return "Flight";
    case SystemState::Landing: return "Landing";
    case SystemState::Failsafe: return "Failsafe";
    case SystemState::Fault: return "Fault";
  }
  return "Unknown";
}

const char* flight_mode_name(FlightMode mode) {
  switch (mode) {
    case FlightMode::Manual: return "Manual";
    case FlightMode::Stabilize: return "Stabilize";
    case FlightMode::AltitudeHold: return "AltitudeHold";
    case FlightMode::PositionHold: return "PositionHold";
    case FlightMode::Mission: return "Mission";
    case FlightMode::ReturnToHome: return "ReturnToHome";
  }
  return "Unknown";
}

}  // namespace ade
