#pragma once

#include <cstdint>

// Conservative LoRa receiver wedge watchdog for local USB RTL-SDR dongles.
//
// Some low-cost tuners (e.g. Fitipower FC0013) can wedge mid-stream: the RF front-end
// stops decoding real signals while the baseband noise floor jumps by ~+15..+25 dB
// (spurious oscillation/hump) with zero preambles or packets arriving.
//
// This module learns a healthy quiet noise floor anchored to the active RF configuration
// (frequency and gain). It never triggers on a quiet RF band with a normal floor, and
// resets its baseline on any intentional frequency or gain change. Only when the quiet
// floor jumps >= +15 dB above baseline AND zero preambles/packets arrive continuously
// for several minutes does it act:
//   1. Request a soft stream restart (which cold-resets the RTL2832U demod/ADC and tuner).
//   2. If the elevated floor + deafness persists after the soft restart settles, request
//      one rate-limited USB-A 5V power-cycle (at most once per 30 minutes).

namespace orcsdr::lora_rx_watchdog {

struct Config {
  bool enabled = true;
  float floor_jump_db = 15.0f;
  float clear_margin_db = 8.0f;
  float max_auto_baseline_dbfs = -30.0f;
  uint32_t baseline_learn_ms = 20000;
  uint32_t soft_restart_ms = 300000;        // 5 min sustained wedge before soft restart
  uint32_t verify_settle_ms = 20000;        // settle after soft restart before judging floor
  uint32_t hard_reset_ms = 120000;          // 2 min persistent wedge after soft restart -> 5V cycle
  uint32_t usb_reset_cooldown_ms = 1800000; // 30 min minimum between automatic 5V cycles
};

enum class Stage : uint8_t {
  off,
  learning,
  monitoring,
  verifying_soft_restart,
  cooldown,
};

enum class Action : uint8_t {
  none,
  soft_restart,
  usb_power_cycle,
};

struct Sample {
  bool lora_usb_receiving = false;  // local USB dongle actively streaming LoRa (not survey / RF Lab / rtl_tcp)
  bool capture_active = false;      // IQ capture in progress
  uint32_t frequency_hz = 0;
  bool gain_auto = true;
  int gain_tenth_db = 0;
  float noise_dbfs = -90.0f;
  uint32_t pd_fires = 0;
  uint32_t crc_ok = 0;
};

struct Status {
  bool enabled = true;
  Stage stage = Stage::learning;
  bool baseline_valid = false;
  float baseline_dbfs = -90.0f;
  float last_noise_dbfs = -90.0f;
  uint32_t anomaly_ms = 0;
  uint32_t soft_restarts = 0;
  uint32_t usb_resets = 0;
  uint32_t recoveries = 0;
};

void configure(const Config& config);
Config config();
void set_enabled(bool enabled);
void reset();
void note_usb_power_cycle(uint32_t now_ms);
Status status();
Status status(uint32_t now_ms);
const char* stage_name(Stage stage);

Action tick(uint32_t now_ms, const Sample& sample);

}  // namespace orcsdr::lora_rx_watchdog
