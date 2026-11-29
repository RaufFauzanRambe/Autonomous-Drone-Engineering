#ifndef ADE_FIRMWARE_TYPES_HPP
#define ADE_FIRMWARE_TYPES_HPP

#include <cstdint>

namespace ade {

enum class SystemState : std::uint8_t {
  Boot,      ///< initialising drivers and configuration
  Standby,   ///< initialised, disarmed, safe to handle
  Ready,     ///< pre-arm checks passed
  Armed,     ///< motors may spin; awaiting flight
  Flight,    ///< airborne
  Landing,   ///< automated landing sequence
  Failsafe,  ///< link or sensor lost; executing recovery behaviour
  Fault,     ///< unrecoverable fault; motors stopped
};

enum class FlightMode : std::uint8_t {
  Manual,        ///< direct rate control
  Stabilize,     ///< attitude control
  AltitudeHold,  ///< attitude + vertical speed hold
  PositionHold,  ///< full position hold (GPS required)
  Mission,       ///< autonomous waypoint mission
  ReturnToHome,  ///< RTL sequence
};

struct Vec3f {
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

struct BatteryStatus {
  float voltage_v{0.0F};
  float current_a{0.0F};
  float remaining_pct{100.0F};
  bool low{false};
};

struct SystemStatusReport {
  SystemState state{SystemState::Boot};
  FlightMode mode{FlightMode::Manual};
  std::uint32_t uptime_ms{0};
  std::uint32_t loop_count{0};
  std::uint32_t loop_overruns{0};
  BatteryStatus battery;
  bool imu_ok{false};
  bool baro_ok{false};
  bool gps_ok{false};
  bool rc_link_ok{false};
};

// -- lifecycle (implemented in system_init.cpp) ----------------------------

/// Bring up drivers and reach Standby. Idempotent: returns true if already up.
bool system_init();

/// Release drivers and return to Boot.
void system_shutdown();

/// Attempt a state machine transition; false when the step is not allowed.
bool system_transition(SystemState next);

SystemState system_state();
const char* system_state_name(SystemState state);
const char* flight_mode_name(FlightMode mode);

/// Milliseconds since the last successful system_init().
std::uint32_t system_uptime_ms();

/** Health flags of the driver layer (true = healthy). */
struct DriverHealth {
  bool imu{false};
  bool baro{false};
  bool gps{false};
  bool rc_link{false};
  bool power{false};
};

/// Snapshot of driver health used by the status report.
DriverHealth system_driver_health();

/// Latest battery telemetry from the power monitor.
BatteryStatus system_battery_status();

// -- status (implemented in system_status.cpp) ------------------------------

/// Snapshot of the current system status.
SystemStatusReport system_status();

/// Record one completed scheduler cycle; used for loop statistics.
void system_record_loop(bool overrun);

}  // namespace ade

#endif  // ADE_FIRMWARE_TYPES_HPP
