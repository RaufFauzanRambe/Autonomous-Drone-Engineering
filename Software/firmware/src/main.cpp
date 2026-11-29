#include "firmware_config.hpp"
#include "firmware_types.hpp"
#include "version.hpp"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>

namespace {

volatile std::sig_atomic_t g_running = 1;

void handle_signal(int) { g_running = 0; }

void print_banner(const ade::FirmwareConfig& cfg) {
  std::printf("ADE firmware %s (build %s)\n", ADE_FIRMWARE_VERSION_STRING,
              ADE_FIRMWARE_BUILD_ID);
  std::printf("config: %s v%s | rate %d Hz | attitude %d Hz | nav %d Hz\n", cfg.name.c_str(),
              cfg.version.c_str(), cfg.rate_loop_hz, cfg.attitude_loop_hz,
              cfg.navigation_loop_hz);
}

}  // namespace

int main() {
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  ade::FirmwareConfig config;
  if (!ade::load_firmware_config("config/firmware_config.yaml", config)) {
    std::printf("[boot] config/firmware_config.yaml not found, using defaults\n");
  }
  std::string error;
  if (!ade::validate_config(config, error)) {
    std::printf("[boot] invalid configuration: %s\n", error.c_str());
    return 1;
  }

  if (!ade::system_init()) {
    std::printf("[boot] driver init failed -> Fault\n");
    return 1;
  }
  ade::system_configure(config);
  print_banner(config);
  std::printf("[boot] state: %s\n", ade::system_state_name(ade::system_state()));

  const auto cycle = std::chrono::microseconds(1000000 / config.rate_loop_hz);
  std::uint32_t cycles = 0;
  auto next_tick = std::chrono::steady_clock::now();
  while (g_running != 0) {
    // 1 kHz scheduling skeleton: on target this loop is driven by the
    // gyro data-ready interrupt and the IWDG is kicked every cycle.
    ade::system_record_loop(false /* overrun */);

    if (ade::system_state() == ade::SystemState::Standby) {
      // Pre-arm checks, then allow Ready -> Armed via RC switch.
      ade::system_transition(ade::SystemState::Ready);
    }

    ++cycles;
    if (cycles % static_cast<std::uint32_t>(config.rate_loop_hz) == 0) {
      const ade::SystemStatusReport status = ade::system_status();
      std::printf("[status] %s | cycles %u | up %u ms\n",
                  ade::system_state_name(status.state), cycles, status.uptime_ms);
      std::fflush(stdout);
    }

    next_tick += cycle;
    std::this_thread::sleep_until(next_tick);
  }

  std::printf("[shutdown] %s\n", ade::system_state_name(ade::system_state()));
  ade::system_shutdown();
  return 0;
}
