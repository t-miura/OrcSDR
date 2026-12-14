// Host test for LoRa receiver wedge watchdog (lora_rx_watchdog.cpp).
// Build from the repository root with:
//   g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Iapps/orcsdr-tab5/ui \
//     tests/lora_rx_watchdog_tests.cpp apps/orcsdr-tab5/ui/lora_rx_watchdog.cpp -o /tmp/lora_rx_watchdog_tests
#include "lora_rx_watchdog.hpp"

#include <cstdio>

using namespace orcsdr::lora_rx_watchdog;

namespace {

int g_failures = 0;
#define CHECK(cond)                                                                      \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);                                \
      ++g_failures;                                                                      \
    }                                                                                    \
  } while (0)

Sample healthy_sample() {
  Sample s{};
  s.lora_usb_receiving = true;
  s.capture_active = false;
  s.frequency_hz = 922800000u;
  s.gain_auto = false;
  s.gain_tenth_db = 197;
  s.noise_dbfs = -44.0f;
  s.pd_fires = 10;
  s.crc_ok = 5;
  return s;
}

Action advance(uint32_t& now_ms, uint32_t duration_ms, uint32_t step_ms, const Sample& s) {
  Action fired = Action::none;
  const uint32_t end = now_ms + duration_ms;
  while (now_ms < end) {
    now_ms += step_ms;
    const Action a = tick(now_ms, s);
    if (a != Action::none) {
      CHECK(fired == Action::none);
      fired = a;
    }
  }
  return fired;
}

}  // namespace

int main() {
  uint32_t now_ms = 1000;

  // 1. Quiet RF band with normal noise floor (-44 dBFS) and zero packets for 2 hours must NEVER trigger.
  reset();
  Sample s = healthy_sample();
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  CHECK(status(now_ms).stage == Stage::monitoring);
  CHECK(status(now_ms).baseline_valid);
  CHECK(advance(now_ms, 7200000, 10000, s) == Action::none);
  CHECK(status(now_ms).soft_restarts == 0);
  CHECK(status(now_ms).usb_resets == 0);

  // 2. Manual gain increase (+14 dB -> floor jumps -56 -> -40 dBFS) resets baseline and must NEVER trigger.
  reset();
  s = healthy_sample();
  s.gain_tenth_db = 58;
  s.noise_dbfs = -56.0f;
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  CHECK(status(now_ms).stage == Stage::monitoring);
  s.gain_tenth_db = 197;
  s.noise_dbfs = -39.0f;
  CHECK(advance(now_ms, 600000, 5000, s) == Action::none);
  CHECK(status(now_ms).soft_restarts == 0);
  CHECK(status(now_ms).usb_resets == 0);

  // 3. Elevated floor while packets/preambles STILL arrive must NOT trigger.
  reset();
  s = healthy_sample();
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  s.noise_dbfs = -23.0f;  // +21 dB jump
  for (int i = 0; i < 10; ++i) {
    CHECK(advance(now_ms, 120000, 5000, s) == Action::none);
    ++s.pd_fires;
    CHECK(tick(now_ms += 1000, s) == Action::none);
  }
  CHECK(status(now_ms).soft_restarts == 0);

  // 4. Genuine FC0013 wedge (-44 -> -23 dBFS, 0 preambles) -> soft restart after 5 min -> recovers!
  reset();
  s = healthy_sample();
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  s.noise_dbfs = -23.1f;
  CHECK(advance(now_ms, 295000, 5000, s) == Action::none);
  CHECK(advance(now_ms, 10000, 1000, s) == Action::soft_restart);
  CHECK(status(now_ms).stage == Stage::verifying_soft_restart);
  CHECK(status(now_ms).soft_restarts == 1);
  // Stream stops briefly during soft restart, then resumes healthy at -43.7 dBFS.
  s.lora_usb_receiving = false;
  CHECK(advance(now_ms, 1000, 500, s) == Action::none);
  s.lora_usb_receiving = true;
  s.noise_dbfs = -43.7f;
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  CHECK(status(now_ms).stage == Stage::monitoring);
  CHECK(status(now_ms).recoveries == 1);
  CHECK(status(now_ms).usb_resets == 0);

  // 5. Persistent wedge where soft restart fails -> escalates to ONE USB-A 5V power-cycle, then rate-limits!
  reset();
  s = healthy_sample();
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  s.noise_dbfs = -23.1f;
  CHECK(advance(now_ms, 305000, 5000, s) == Action::soft_restart);
  // Soft restart runs, stream resumes, but dongle is STILL wedged at -23.1 dBFS.
  s.lora_usb_receiving = false;
  CHECK(advance(now_ms, 1000, 500, s) == Action::none);
  s.lora_usb_receiving = true;
  // 20 s settle + 120 s persistent anomaly -> Action::usb_power_cycle.
  CHECK(advance(now_ms, 135000, 5000, s) == Action::none);
  CHECK(advance(now_ms, 15000, 1000, s) == Action::usb_power_cycle);
  CHECK(status(now_ms).usb_resets == 1);
  CHECK(status(now_ms).stage == Stage::learning);
  CHECK(!status(now_ms).baseline_valid);

  // Cold-booted dongle re-attaches healthy at -44 dBFS, learns baseline, then wedges again 5 min later.
  // Second USB power-cycle must be BLOCKED by 30-min cooldown (enters Stage::cooldown instead of looping).
  s.lora_usb_receiving = false;
  CHECK(advance(now_ms, 2000, 500, s) == Action::none);
  s.lora_usb_receiving = true;
  s.noise_dbfs = -44.0f;
  CHECK(advance(now_ms, 25000, 1000, s) == Action::none);
  CHECK(status(now_ms).stage == Stage::monitoring);
  s.noise_dbfs = -23.1f;
  CHECK(advance(now_ms, 305000, 5000, s) == Action::soft_restart);
  s.lora_usb_receiving = false;
  CHECK(advance(now_ms, 1000, 500, s) == Action::none);
  s.lora_usb_receiving = true;
  CHECK(advance(now_ms, 160000, 5000, s) == Action::none);
  CHECK(status(now_ms).usb_resets == 1);  // rate-limited!
  CHECK(status(now_ms).stage == Stage::cooldown);

  // 6. Never triggers when not on local USB LoRa (e.g. rtl_tcp remote stream -> lora_usb_receiving=false).
  reset();
  s = healthy_sample();
  s.lora_usb_receiving = false;
  s.noise_dbfs = -15.0f;
  CHECK(advance(now_ms, 600000, 5000, s) == Action::none);
  CHECK(status(now_ms).soft_restarts == 0 && status(now_ms).usb_resets == 0);

  if (g_failures == 0) {
    std::puts("PASS: lora_rx_watchdog baseline anchoring, quiet safety, 2-stage recovery, and 30m rate limit");
  }
  return g_failures == 0 ? 0 : 1;
}
