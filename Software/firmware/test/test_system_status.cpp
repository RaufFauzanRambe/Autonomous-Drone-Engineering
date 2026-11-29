#include "firmware_config.hpp"
#include "firmware_types.hpp"

#include <cstdio>
#include <string>

using ade::SystemState;

static int g_failures = 0;

#define CHECK(cond)                                               \
  do {                                                            \
    if (!(cond)) {                                                \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);  \
      ++g_failures;                                               \
    }                                                             \
  } while (0)

int main() {
  ade::system_shutdown();
  CHECK(ade::system_state() == SystemState::Boot);

  // Init brings the system to Standby and is idempotent.
  CHECK(ade::system_init());
  CHECK(ade::system_state() == SystemState::Standby);
  CHECK(ade::system_init());

  // Configure only after init.
  ade::FirmwareConfig cfg;
  cfg.rate_loop_hz = 1000;
  CHECK(ade::system_configure(cfg));

  // State machine: only allowed transitions succeed.
  CHECK(ade::system_transition(SystemState::Armed) == false);  // Standby -> Armed denied
  CHECK(ade::system_state() == SystemState::Standby);

  CHECK(ade::system_transition(SystemState::Ready));
  CHECK(ade::system_transition(SystemState::Armed));
  CHECK(ade::system_transition(SystemState::Flight));
  CHECK(ade::system_transition(SystemState::Landing));
  CHECK(ade::system_transition(SystemState::Standby));

  CHECK(!ade::system_transition(SystemState::Flight));  // Standby -> Flight denied
  CHECK(ade::system_state() == SystemState::Standby);

  // Fault is terminal until a full reset (Boot only via shutdown/init).
  CHECK(ade::system_transition(SystemState::Fault));
  CHECK(!ade::system_transition(SystemState::Standby));

  // Names never return null.
  for (int i = 0; i < 8; ++i) {
    const auto state = static_cast<SystemState>(i);
    CHECK(ade::system_state_name(state) != nullptr);
  }
  CHECK(std::string(ade::flight_mode_name(ade::FlightMode::PositionHold)) ==
        "PositionHold");

  // Status snapshot reflects the current state.
  const ade::SystemStatusReport report = ade::system_status();
  CHECK(report.state == ade::system_state());

  ade::system_shutdown();
  CHECK(ade::system_state() == SystemState::Boot);

  if (g_failures == 0) {
    std::printf("test_system_status: ALL PASS\n");
    return 0;
  }
  std::printf("test_system_status: %d failure(s)\n", g_failures);
  return 1;
}
