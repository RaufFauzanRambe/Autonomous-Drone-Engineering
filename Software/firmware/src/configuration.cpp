#include "firmware_config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace ade {
namespace {

std::string trim(const std::string& s) {
  const auto begin = s.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = s.find_last_not_of(" \t\r\n");
  return s.substr(begin, end - begin + 1);
}

bool parse_bool(const std::string& value, bool& out) {
  if (value == "true" || value == "1" || value == "yes") {
    out = true;
    return true;
  }
  if (value == "false" || value == "0" || value == "no") {
    out = false;
    return true;
  }
  return false;
}

}  // namespace

std::map<std::string, std::string> parse_simple_yaml(const std::string& text) {
  std::map<std::string, std::string> result;
  std::istringstream stream(text);
  std::string line;
  while (std::getline(stream, line)) {
    // Strip comments (whole-line and trailing).
    const auto hash = line.find('#');
    if (hash != std::string::npos) {
      line = line.substr(0, hash);
    }
    line = trim(line);
    if (line.empty()) {
      continue;
    }
    const auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string key = trim(line.substr(0, colon));
    const std::string value = trim(line.substr(colon + 1));
    if (!key.empty()) {
      result[key] = value;
    }
  }
  return result;
}

void config_from_map(const std::map<std::string, std::string>& kv, FirmwareConfig& cfg) {
  auto get = [&kv](const char* key, std::string& out) {
    auto it = kv.find(key);
    if (it != kv.end() && !it->second.empty()) {
      out = it->second;
    }
  };
  auto get_int = [&kv](const char* key, int& out) {
    auto it = kv.find(key);
    if (it == kv.end()) {
      return;
    }
    try {
      out = std::stoi(it->second);
    } catch (...) {  // keep default on malformed values
    }
  };
  auto get_float = [&kv](const char* key, float& out) {
    auto it = kv.find(key);
    if (it == kv.end()) {
      return;
    }
    try {
      out = std::stof(it->second);
    } catch (...) {
    }
  };
  auto get_bool = [&kv](const char* key, bool& out) {
    auto it = kv.find(key);
    if (it == kv.end()) {
      return;
    }
    bool parsed = false;
    if (parse_bool(it->second, parsed)) {
      out = parsed;
    }
  };

  get("firmware.name", cfg.name);
  get("firmware.version", cfg.version);
  get_int("loop.rate_hz", cfg.rate_loop_hz);
  get_int("loop.attitude_hz", cfg.attitude_loop_hz);
  get_int("loop.navigation_hz", cfg.navigation_loop_hz);
  get_int("loop.telemetry_hz", cfg.telemetry_hz);
  get_int("loop.blackbox_hz", cfg.blackbox_hz);
  get_int("watchdog.timeout_ms", cfg.watchdog_timeout_ms);
  get_int("rc.failsafe_timeout_ms", cfg.rc_failsafe_timeout_ms);
  get_float("battery.warning_cell_v", cfg.battery_warning_cell_v);
  get_float("battery.land_cell_v", cfg.battery_land_cell_v);
  get_bool("motors.enabled", cfg.motors_enabled);
  get_int("motors.dshot_rate", cfg.dshot_rate);
}

bool load_firmware_config(const char* path, FirmwareConfig& out) {
  std::ifstream file(path);
  if (!file.is_open()) {
    return false;
  }
  std::stringstream buffer;
  buffer << file.rdbuf();
  config_from_map(parse_simple_yaml(buffer.str()), out);
  return true;
}

bool validate_config(const FirmwareConfig& cfg, std::string& error) {
  if (cfg.rate_loop_hz < 100 || cfg.rate_loop_hz > 8000) {
    error = "loop.rate_hz out of range [100, 8000]";
    return false;
  }
  if (cfg.attitude_loop_hz < 50 || cfg.attitude_loop_hz > cfg.rate_loop_hz) {
    error = "loop.attitude_hz out of range or above loop.rate_hz";
    return false;
  }
  if (cfg.navigation_loop_hz < 10 || cfg.navigation_loop_hz > cfg.attitude_loop_hz) {
    error = "loop.navigation_hz out of range or above loop.attitude_hz";
    return false;
  }
  if (cfg.telemetry_hz <= 0 || cfg.telemetry_hz > 100) {
    error = "loop.telemetry_hz out of range (0, 100]";
    return false;
  }
  if (cfg.watchdog_timeout_ms < 100 || cfg.watchdog_timeout_ms > 10000) {
    error = "watchdog.timeout_ms out of range [100, 10000]";
    return false;
  }
  if (cfg.rc_failsafe_timeout_ms < 50 || cfg.rc_failsafe_timeout_ms > 2000) {
    error = "rc.failsafe_timeout_ms out of range [50, 2000]";
    return false;
  }
  if (cfg.battery_warning_cell_v < 3.0F || cfg.battery_warning_cell_v > 4.5F) {
    error = "battery.warning_cell_v out of range [3.0, 4.5]";
    return false;
  }
  if (cfg.battery_land_cell_v < 2.8F || cfg.battery_land_cell_v >= cfg.battery_warning_cell_v) {
    error = "battery.land_cell_v must be >= 2.8 and below the warning threshold";
    return false;
  }
  if (cfg.dshot_rate != 150 && cfg.dshot_rate != 300 && cfg.dshot_rate != 600 &&
      cfg.dshot_rate != 1200) {
    error = "motors.dshot_rate must be one of 150/300/600/1200";
    return false;
  }
  return true;
}

std::string config_to_yaml(const FirmwareConfig& cfg) {
  std::ostringstream out;
  out << "firmware.name: " << cfg.name << "\n";
  out << "firmware.version: " << cfg.version << "\n";
  out << "loop.rate_hz: " << cfg.rate_loop_hz << "\n";
  out << "loop.attitude_hz: " << cfg.attitude_loop_hz << "\n";
  out << "loop.navigation_hz: " << cfg.navigation_loop_hz << "\n";
  out << "loop.telemetry_hz: " << cfg.telemetry_hz << "\n";
  out << "loop.blackbox_hz: " << cfg.blackbox_hz << "\n";
  out << "watchdog.timeout_ms: " << cfg.watchdog_timeout_ms << "\n";
  out << "rc.failsafe_timeout_ms: " << cfg.rc_failsafe_timeout_ms << "\n";
  out.precision(2);
  out << std::fixed;
  out << "battery.warning_cell_v: " << cfg.battery_warning_cell_v << "\n";
  out << "battery.land_cell_v: " << cfg.battery_land_cell_v << "\n";
  out << "motors.enabled: " << (cfg.motors_enabled ? "true" : "false") << "\n";
  out << "motors.dshot_rate: " << cfg.dshot_rate << "\n";
  return out.str();
}

}  // namespace ade
