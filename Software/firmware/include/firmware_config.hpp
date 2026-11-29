#ifndef ADE_FIRMWARE_CONFIG_HPP
#define ADE_FIRMWARE_CONFIG_HPP

#include <map>
#include <string>

#include "firmware_types.hpp"

namespace ade {

/** Runtime configuration, mirrored from config/firmware_config.yaml. */
struct FirmwareConfig {
  std::string name{"ade-fc"};
  std::string version{"0.1.0"};

  // Scheduler / loop rates [Hz].
  int rate_loop_hz{1000};
  int attitude_loop_hz{500};
  int navigation_loop_hz{100};
  int telemetry_hz{10};
  int blackbox_hz{250};

  // Watchdog.
  int watchdog_timeout_ms{500};

  // RC failsafe.
  int rc_failsafe_timeout_ms{250};

  // Battery protection (per cell, volts).
  float battery_warning_cell_v{3.45F};
  float battery_land_cell_v{3.30F};

  // Motor output.
  bool motors_enabled{true};
  int dshot_rate{600};
};

/**
 * Parse the flat "key: value" YAML subset used by config/firmware_config.yaml.
 * Comments (# ...) and blank lines are ignored; keys may use dotted names.
 */
std::map<std::string, std::string> parse_simple_yaml(const std::string& text);

/// Fill cfg from a key/value map; unknown keys are ignored.
void config_from_map(const std::map<std::string, std::string>& kv, FirmwareConfig& cfg);

/// Load configuration from a file. Returns false when the file cannot be
/// read; the caller should fall back to compiled-in defaults in that case.
bool load_firmware_config(const char* path, FirmwareConfig& out);

/// Range/consistency validation. Returns false and fills `error` on failure.
bool validate_config(const FirmwareConfig& cfg, std::string& error);

/// Serialise back to the flat YAML subset (used by the configuration test).
std::string config_to_yaml(const FirmwareConfig& cfg);

/// Apply runtime parameters (rates, thresholds) after system_init().
bool system_configure(const FirmwareConfig& cfg);

}  // namespace ade

#endif  // ADE_FIRMWARE_CONFIG_HPP
