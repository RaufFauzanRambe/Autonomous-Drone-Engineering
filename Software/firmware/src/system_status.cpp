#include "firmware_types.hpp"

#include <atomic>

namespace ade {
namespace {

// Scheduler statistics owned by this translation unit; system_record_loop()
// is called once per scheduler cycle from main.cpp.
std::atomic<std::uint32_t> g_loop_count{0};
std::atomic<std::uint32_t> g_loop_overruns{0};

}  // namespace

SystemStatusReport system_status() {
  SystemStatusReport report;

  report.state = system_state();
  report.uptime_ms = system_uptime_ms();

  const DriverHealth health = system_driver_health();
  report.imu_ok = health.imu;
  report.baro_ok = health.baro;
  report.gps_ok = health.gps;
  report.rc_link_ok = health.rc_link;

  report.battery = system_battery_status();

  report.loop_count = g_loop_count.load();
  report.loop_overruns = g_loop_overruns.load();
  return report;
}

void system_record_loop(bool overrun) {
  g_loop_count.fetch_add(1);
  if (overrun) {
    g_loop_overruns.fetch_add(1);
  }
}

}  // namespace ade
