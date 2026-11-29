#include "firmware_config.hpp"

#include <cassert>
#include <cstdio>
#include <fstream>
#include <string>

using ade::FirmwareConfig;

static int g_failures = 0;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                              \
    }                                                            \
  } while (0)

static void write_temp_config(const char* path, const std::string& text) {
  std::ofstream out(path);
  out << text;
}

int main() {
  // 1. Defaults are valid.
  {
    FirmwareConfig cfg;
    std::string error;
    CHECK(ade::validate_config(cfg, error));
  }

  // 2. Parsing: comments, blank lines, dotted keys, quoted values.
  {
    const std::string text =
        "# ADE firmware configuration\n"
        "\n"
        "firmware.name: test-fc\n"
        "loop.rate_hz: 2000   # scheduler\n"
        "battery.warning_cell_v: 3.50\n"
        "motors.enabled: false\n";
    const auto kv = ade::parse_simple_yaml(text);
    CHECK(kv.size() == 4);
    CHECK(kv.at("firmware.name") == "test-fc");
    CHECK(kv.at("loop.rate_hz") == "2000");

    FirmwareConfig cfg;
    ade::config_from_map(kv, cfg);
    CHECK(cfg.name == "test-fc");
    CHECK(cfg.rate_loop_hz == 2000);
    CHECK(cfg.battery_warning_cell_v > 3.49F && cfg.battery_warning_cell_v < 3.51F);
    CHECK(cfg.motors_enabled == false);
    std::string error;
    CHECK(ade::validate_config(cfg, error));
  }

  // 3. Malformed numeric values keep defaults; validation catches range errors.
  {
    const auto kv = ade::parse_simple_yaml("loop.rate_hz: abc\nbattery.land_cell_v: 3.9\n");
    FirmwareConfig cfg;
    ade::config_from_map(kv, cfg);
    CHECK(cfg.rate_loop_hz == 1000);  // default kept
    std::string error;
    CHECK(!ade::validate_config(cfg, error));  // land >= warning threshold
    CHECK(!error.empty());
  }

  // 4. Round trip: serialize -> parse -> equal.
  {
    FirmwareConfig cfg;
    cfg.rate_loop_hz = 4000;
    cfg.battery_warning_cell_v = 3.40F;
    cfg.motors_enabled = false;
    const std::string text = ade::config_to_yaml(cfg);
    FirmwareConfig parsed;
    ade::config_from_map(ade::parse_simple_yaml(text), parsed);
    CHECK(parsed.rate_loop_hz == cfg.rate_loop_hz);
    CHECK(parsed.battery_warning_cell_v == cfg.battery_warning_cell_v);
    CHECK(parsed.motors_enabled == cfg.motors_enabled);
  }

  // 5. File loading: missing file keeps defaults, real file overrides them.
  {
    FirmwareConfig cfg;
    CHECK(!ade::load_firmware_config("/nonexistent/ade_config.yaml", cfg));
    CHECK(cfg.rate_loop_hz == 1000);

    const char* tmp = "/tmp/ade_test_config.yaml";
    write_temp_config(tmp, "loop.telemetry_hz: 5\nwatchdog.timeout_ms: 900\n");
    FirmwareConfig loaded;
    CHECK(ade::load_firmware_config(tmp, loaded));
    CHECK(loaded.telemetry_hz == 5);
    CHECK(loaded.watchdog_timeout_ms == 900);
  }

  if (g_failures == 0) {
    std::printf("test_configuration: ALL PASS\n");
    return 0;
  }
  std::printf("test_configuration: %d failure(s)\n", g_failures);
  return 1;
}
