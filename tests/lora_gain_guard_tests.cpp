// Host test for LoRa clipping guard (lora_gain_guard.cpp), including FC0013 clustered gain ladder
// behavior, burst rejection during packet captures, negative-gain hysteresis, and upward probing.
// Build from the repository root with:
//   g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Iapps/orcsdr-tab5/ui \
//     tests/lora_gain_guard_tests.cpp apps/orcsdr-tab5/ui/lora_gain_guard.cpp -o /tmp/lora_gain_guard_tests
#include "lora_gain_guard.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace orcsdr::lora_gain_guard;

namespace {

int g_failures = 0;
#define CHECK(cond)                                                                      \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);                                \
      ++g_failures;                                                                      \
    }                                                                                    \
  } while (0)

// Exact 23-step Fitipower FC0013 gain table from esp-rtl-sdr (tenths of dB).
constexpr int kFc0013Gains[] = {
    -99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67,
    68,  70,  71,  179, 181, 182, 184, 186, 188, 191, 197};

bool g_receiving = false;
bool g_capturing = false;
float g_clip = 0.0f;
std::vector<int> g_set_gains;
int g_auto_calls = 0;
std::vector<std::string> g_logs;

Hooks make_hooks() {
  Hooks h{};
  h.lora_receiving = [] { return g_receiving; };
  h.clipping_percent = [] { return g_clip; };
  h.gains = [](int* out, size_t capacity) -> size_t {
    const size_t n = sizeof(kFc0013Gains) / sizeof(kFc0013Gains[0]);
    const size_t count = n < capacity ? n : capacity;
    std::memcpy(out, kFc0013Gains, count * sizeof(int));
    return count;
  };
  h.set_manual_gain = [](int tenth_db) -> bool {
    g_set_gains.push_back(tenth_db);
    return true;
  };
  h.set_tuner_auto = []() -> bool {
    ++g_auto_calls;
    return true;
  };
  h.write_line = [](const char* text) { g_logs.emplace_back(text); };
  h.capture_active = [] { return g_capturing; };
  return h;
}

void reset_scenario(uint32_t& now_ms, const Hooks& h) {
  g_receiving = false;
  g_capturing = false;
  g_clip = 0.0f;
  configure(Config{});
  tick(now_ms, h);
  release(h);
  g_set_gains.clear();
  g_auto_calls = 0;
  g_logs.clear();
  now_ms += 10000;
  g_receiving = true;
  // Pass arm_delay_ms (8000 ms) cleanly.
  tick(now_ms, h);
  now_ms += 9000;
  tick(now_ms, h);
}

void advance(uint32_t& now_ms, uint32_t duration_ms, uint32_t step_ms, const Hooks& h) {
  const uint32_t end = now_ms + duration_ms;
  while (now_ms < end) {
    now_ms += step_ms;
    tick(now_ms, h);
  }
}

}  // namespace

int main() {
  const Hooks h = make_hooks();
  uint32_t now_ms = 1000;

  // 1. Transient 2.5 s LoRa packet bursts (< 4000 ms engage_ms) must NOT engage guard.
  reset_scenario(now_ms, h);
  g_clip = 4.5f;
  advance(now_ms, 2500, 250, h);
  CHECK(status().phase == Phase::watching);
  CHECK(g_set_gains.empty());
  g_clip = 0.0f;
  advance(now_ms, 500, 250, h);
  // Second burst right after must also start fresh from 0.
  g_clip = 4.5f;
  advance(now_ms, 3000, 250, h);
  CHECK(status().phase == Phase::watching);
  CHECK(g_set_gains.empty());

  // 2. Active IQ capture clears clipping timer and defers guard actions.
  reset_scenario(now_ms, h);
  g_clip = 5.0f;
  advance(now_ms, 3500, 250, h);
  CHECK(status().phase == Phase::watching);
  g_capturing = true;
  advance(now_ms, 2000, 250, h);
  CHECK(status().phase == Phase::watching);
  CHECK(g_set_gains.empty());
  g_capturing = false;
  // Timer was cleared by capturing, so another 3000 ms still does not engage.
  advance(now_ms, 3000, 250, h);
  CHECK(status().phase == Phase::watching);
  CHECK(g_set_gains.empty());

  // 3. Sustained clipping (>= 4000 ms) engages at 19.7 dB, steps to 7.1 dB, and does NOT plunge
  //    into negative attenuation on residual 0.5% clipping (holds at 7.1 dB instead).
  reset_scenario(now_ms, h);
  g_clip = 3.0f;
  advance(now_ms, 4250, 250, h);
  CHECK(status().phase == Phase::reducing);
  CHECK(g_set_gains.size() == 1 && g_set_gains.back() == 197);
  // Still clipping heavily after step_interval_ms (2500 ms) -> jumps cluster 197 -> 71.
  advance(now_ms, 2750, 250, h);
  CHECK(status().phase == Phase::reducing);
  CHECK(g_set_gains.size() == 2 && g_set_gains.back() == 71);
  // Residual smoothing clipping (0.5%, between release 0.2% and engage 1.0%) -> holds at 71!
  g_clip = 0.5f;
  advance(now_ms, 2750, 250, h);
  CHECK(status().phase == Phase::holding);
  CHECK(status().gain_tenth_db == 71);
  CHECK(g_set_gains.size() == 2);

  // 4. Genuine heavy clipping (> 1.0%) while holding requires sustained engage_ms (4000 ms)
  //    before re-entering reducing; brief 2 s packet bursts do NOT force reduction.
  g_clip = 3.5f;
  advance(now_ms, 2500, 250, h);
  CHECK(status().phase == Phase::holding);
  CHECK(status().gain_tenth_db == 71);
  g_clip = 0.0f;
  advance(now_ms, 1000, 250, h);
  // Now sustained heavy clipping (> 1.0% for > 4000 ms + step_interval 2500 ms) DOES drop < 0 dB.
  g_clip = 6.0f;
  advance(now_ms, 4250, 250, h);
  CHECK(status().phase == Phase::reducing);
  advance(now_ms, 2750, 250, h);
  CHECK(g_set_gains.back() == -54);

  // 5. Upward probing skips tiny intra-cluster steps (71 -> 179 -> 197), survives brief bursts
  //    during probe_settle_ms, and restores probe_prev_index on sustained probe failure.
  reset_scenario(now_ms, h);
  g_clip = 3.0f;
  advance(now_ms, 4250, 250, h);  // engage at 197
  advance(now_ms, 2750, 250, h);  // reduce to 71
  g_clip = 0.0f;
  advance(now_ms, 2750, 250, h);  // hold at 71
  CHECK(status().phase == Phase::holding);
  CHECK(status().gain_tenth_db == 71);
  // Wait probe_up_ms (60000 ms) clean -> probes directly to 179 (skips nothing needed since 71->179).
  advance(now_ms, 60500, 500, h);
  CHECK(g_set_gains.back() == 179);
  // Brief 1.5 s burst during probe_settle_ms (< 2500 ms probe_fail_ms) must NOT abort probe.
  g_clip = 2.5f;
  advance(now_ms, 1500, 250, h);
  g_clip = 0.0f;
  advance(now_ms, 5000, 500, h);
  CHECK(status().gain_tenth_db == 179);  // probe succeeded!
  // Next probe after 60 s skips 181..191 cluster straight to top of ladder (197).
  advance(now_ms, 60500, 500, h);
  CHECK(g_set_gains.back() == 197);
  // Sustained clipping (>= 2500 ms) during probe fails back to probe_prev_index (179), NOT 191!
  g_clip = 4.0f;
  advance(now_ms, 2750, 250, h);
  CHECK(g_set_gains.back() == 179);
  CHECK(status().gain_tenth_db == 179);
  CHECK(status().phase == Phase::holding);

  // 6. Release restores tuner AGC when guard owned manual gain.
  const int auto_before = g_auto_calls;
  release(h);
  CHECK(g_auto_calls == auto_before + 1);
  CHECK(status().phase == Phase::watching);
  CHECK(status().gain_tenth_db == -1);

  if (g_failures == 0) {
    std::puts("PASS: lora_gain_guard burst rejection, cluster stepping, negative-gain hysteresis, and probing");
  }
  return g_failures == 0 ? 0 : 1;
}
