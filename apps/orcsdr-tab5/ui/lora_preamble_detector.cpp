#include "lora_preamble_detector.hpp"

#include <dsps_fft2r.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <numeric>

namespace orcsdr::lora_preamble {
namespace {

constexpr uint32_t kMinBandwidthHz = 7000;
constexpr uint32_t kMaxBandwidthHz = 500000;

// Peak / mean-of-the-other-bins. Noise alone has a median of about 8 and the
// peak bin moves at random, so firing needs a run of windows whose peaks agree.
// 5 consecutive windows catches both 8-symbol and 16-symbol LoRa preambles.
constexpr float kFireRatio = 9.0f;
constexpr uint8_t kFireRun = 5;
// Windows above this ratio count as "chirp activity" for end-of-packet timing.
// It sits well above the noise tail so noise cannot keep a capture open.
constexpr float kActivityRatio = 16.0f;
constexpr uint8_t kReleaseWindows = 4;

constexpr size_t kMaxN = 4096;  // SF12

struct State {
  float* fft = nullptr;       // 2 * N floats, complex
  float* ref = nullptr;       // 2 * N floats, conj chirp
  float* twiddle = nullptr;   // N floats
  uint8_t sf = 0;
  uint32_t bw_hz = 0;
  uint32_t sample_rate_sps = 0;
  uint32_t input_units = 25;
  uint32_t output_units = 96;
  size_t n = 0;
  // Decimator and window fill.
  uint32_t phase = 0;
  float acc_re = 0;
  float acc_im = 0;
  size_t fill = 0;
  // Detection.
  uint8_t run = 0;
  uint8_t idle = 0;
  bool latched = false;
  uint16_t prev_bin = 0;
  uint32_t quiet_samples = 0;
  // Telemetry.
  uint32_t windows = 0;
  uint32_t fires = 0;
  uint32_t max_window_us = 0;
  uint16_t last_bin = 0;
  float last_ratio = 0;
};

State g;

// configure() and reset() are called from other tasks (channel changes, band switches) while
// feed() runs on the DSP task, so they only post a request; feed() applies it at a block
// boundary. The first configure, before any buffers exist, runs inline because feed() returns
// early until ready().
// Packed tuple: bits 56..63 = sf, bits 28..55 = bw_hz, bits 0..27 = sample_rate_sps.
std::atomic<uint64_t> g_pending_config{0};
std::atomic<bool> g_pending_reset{false};

constexpr uint64_t pack_config(uint8_t sf, uint32_t bw_hz, uint32_t sps) {
  return (static_cast<uint64_t>(sf) << 56) |
         ((static_cast<uint64_t>(bw_hz) & 0x0fffffffULL) << 28) |
         (static_cast<uint64_t>(sps) & 0x0fffffffULL);
}

void reset_now() {
  g.phase = 0;
  g.acc_re = g.acc_im = 0.0f;
  g.fill = 0;
  g.run = 0;
  g.idle = 0;
  g.latched = false;
  g.quiet_samples = 0;
}

void free_all() {
  heap_caps_free(g.fft);
  heap_caps_free(g.ref);
  heap_caps_free(g.twiddle);
  g.fft = g.ref = g.twiddle = nullptr;
  g.sf = 0;
  g.bw_hz = 0;
  g.sample_rate_sps = 0;
  g.n = 0;
}

bool near_bin(uint16_t a, uint16_t b, size_t n) {
  const size_t d = a > b ? a - b : b - a;
  return (d < n - d ? d : n - d) <= 1;
}

// One full window is in g.fft (already multiplied by the reference chirp).
void evaluate(Result* out) {
  const int64_t started = esp_timer_get_time();
  const size_t n = g.n;
  if (dsps_fft2r_fc32_arp4_(g.fft, static_cast<int>(n), g.twiddle) != ESP_OK ||
      dsps_bit_rev_fc32(g.fft, static_cast<int>(n)) != ESP_OK) {
    g.fill = 0;
    return;
  }
  float best = 0.0f;
  float sum = 0.0f;
  size_t best_bin = 0;
  for (size_t bin = 0; bin < n; ++bin) {
    const float re = g.fft[bin * 2];
    const float im = g.fft[bin * 2 + 1];
    const float power = re * re + im * im;
    sum += power;
    if (power > best) {
      best = power;
      best_bin = bin;
    }
  }
  const float others = (sum - best) / static_cast<float>(n - 1);
  const float ratio = others > 0.0f ? best / others : 0.0f;
  const uint16_t bin = static_cast<uint16_t>(best_bin);

  ++g.windows;
  ++out->windows;
  g.last_bin = bin;
  g.last_ratio = ratio;

  const bool strong = ratio > kFireRatio;
  if (strong && g.run > 0 && near_bin(bin, g.prev_bin, n)) {
    if (g.run < 255) ++g.run;
  } else {
    g.run = strong ? 1 : 0;
  }
  g.prev_bin = bin;

  if (strong) {
    g.idle = 0;
  } else if (g.idle < 255 && ++g.idle >= kReleaseWindows) {
    g.latched = false;
  }
  if (g.run >= kFireRun && !g.latched) {
    g.latched = true;
    ++g.fires;
    out->fired = true;
  }
  // quiet_samples marks the end of a packet. Once a preamble is confirmed, a window that
  // still clears the detection ratio counts as activity, so a weak packet whose windows sit
  // between the two ratios is not reported as already over.
  if (ratio > kActivityRatio || (g.latched && strong)) g.quiet_samples = 0;

  const uint32_t elapsed = static_cast<uint32_t>(esp_timer_get_time() - started);
  if (elapsed > g.max_window_us) g.max_window_us = elapsed;
}

}  // namespace

namespace {

bool apply_configure(uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t sample_rate_sps) {
  if (g.fft != nullptr && g.sf == spreading_factor && g.bw_hz == bandwidth_hz &&
      g.sample_rate_sps == sample_rate_sps)
    return true;
  constexpr uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  if (g.fft == nullptr) {
    g.fft = static_cast<float*>(heap_caps_malloc(sizeof(float) * kMaxN * 2, caps));
    g.ref = static_cast<float*>(heap_caps_malloc(sizeof(float) * kMaxN * 2, caps));
    g.twiddle = static_cast<float*>(heap_caps_malloc(sizeof(float) * kMaxN, caps));
    if (g.fft == nullptr || g.ref == nullptr || g.twiddle == nullptr) {
      free_all();
      return false;
    }
  }
  const size_t n = static_cast<size_t>(1u) << spreading_factor;
  if (g.sf != spreading_factor || g.n != n) {
    if (dsps_gen_w_r2_fc32(g.twiddle, static_cast<int>(n)) != ESP_OK ||
        dsps_bit_rev_fc32_ansi(g.twiddle, static_cast<int>(n / 2)) != ESP_OK) {
      free_all();
      return false;
    }
    // Conjugate chirp at one sample per chip: exp(-j*pi*k*(k-N)/N).
    for (size_t k = 0; k < n; ++k) {
      const double phase = M_PI * static_cast<double>(k) * (static_cast<double>(k) - n) / n;
      g.ref[k * 2] = static_cast<float>(std::cos(phase));
      g.ref[k * 2 + 1] = static_cast<float>(-std::sin(phase));
    }
  }
  const uint32_t div = std::gcd(sample_rate_sps, bandwidth_hz);
  g.input_units = bandwidth_hz / div;
  g.output_units = sample_rate_sps / div;
  g.sf = spreading_factor;
  g.bw_hz = bandwidth_hz;
  g.sample_rate_sps = sample_rate_sps;
  g.n = n;
  reset_now();
  return true;
}

}  // namespace

bool configure(uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t sample_rate_sps) {
  if (spreading_factor < 7 || spreading_factor > 12 ||
      bandwidth_hz < kMinBandwidthHz || bandwidth_hz > kMaxBandwidthHz ||
      sample_rate_sps < bandwidth_hz)
    return false;
  if (g.fft == nullptr) return apply_configure(spreading_factor, bandwidth_hz, sample_rate_sps);
  const bool unchanged = g.sf == spreading_factor && g.bw_hz == bandwidth_hz &&
                         g.sample_rate_sps == sample_rate_sps;
  g_pending_config.store(unchanged ? 0ULL : pack_config(spreading_factor, bandwidth_hz, sample_rate_sps),
                         std::memory_order_release);
  return true;
}

bool ready() { return g.fft != nullptr && g.n != 0; }

void reset() { g_pending_reset.store(true, std::memory_order_release); }

Result feed(const uint8_t* iq, size_t bytes) {
  Result out{};
  const uint64_t pending = g_pending_config.exchange(0, std::memory_order_acq_rel);
  if (pending != 0) {
    const uint8_t sf = static_cast<uint8_t>((pending >> 56) & 0xffu);
    const uint32_t bw = static_cast<uint32_t>((pending >> 28) & 0x0fffffffu);
    const uint32_t sps = static_cast<uint32_t>(pending & 0x0fffffffu);
    (void)apply_configure(sf, bw, sps);
  }
  if (g_pending_reset.exchange(false, std::memory_order_acq_rel)) reset_now();
  if (!ready() || iq == nullptr) return out;
  const size_t n = g.n;
  const uint32_t input_units = g.input_units;
  const uint32_t output_units = g.output_units;
  for (size_t i = 0; i + 1 < bytes; i += 2) {
    const float re = static_cast<float>(iq[i]) - 127.5f;
    const float im = static_cast<float>(iq[i + 1]) - 127.5f;
    uint32_t remaining = input_units;
    while (remaining > 0) {
      const uint32_t room = output_units - g.phase;
      const uint32_t take = room < remaining ? room : remaining;
      g.acc_re += re * static_cast<float>(take);
      g.acc_im += im * static_cast<float>(take);
      g.phase += take;
      remaining -= take;
      if (g.phase == output_units) {
        // Mix with the reference chirp and store; the 1/output_units scale is irrelevant
        // because detection uses a ratio.
        const float cr = g.ref[g.fill * 2];
        const float ci = g.ref[g.fill * 2 + 1];
        g.fft[g.fill * 2] = g.acc_re * cr - g.acc_im * ci;
        g.fft[g.fill * 2 + 1] = g.acc_re * ci + g.acc_im * cr;
        g.acc_re = g.acc_im = 0.0f;
        g.phase = 0;
        if (++g.fill == n) {
          evaluate(&out);
          g.fill = 0;
        }
      }
    }
    if (g.quiet_samples < 0xffffffffu) ++g.quiet_samples;
  }
  out.quiet_samples = g.quiet_samples;
  return out;
}

Status status() {
  Status s{};
  s.windows = g.windows;
  s.fires = g.fires;
  s.max_window_us = g.max_window_us;
  s.last_bin = g.last_bin;
  s.last_ratio = g.last_ratio;
  s.run = g.run;
  s.spreading_factor = g.sf;
  s.bandwidth_hz = g.bw_hz;
  return s;
}

}  // namespace orcsdr::lora_preamble
