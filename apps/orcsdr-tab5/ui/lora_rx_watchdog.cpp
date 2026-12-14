#include "lora_rx_watchdog.hpp"

#include <cmath>

namespace orcsdr::lora_rx_watchdog {
namespace {

constexpr float kMinValidFloorDbfs = -115.0f;
constexpr float kMaxPacketBaselineDbfs = -10.0f;
constexpr float kHealthyTrackMarginDb = 6.0f;

struct State {
  Config config{};
  Stage stage = Stage::learning;
  bool counters_seeded = false;
  uint32_t last_pd_fires = 0;
  uint32_t last_crc_ok = 0;
  bool cfg_seeded = false;
  uint32_t cfg_frequency_hz = 0;
  bool cfg_gain_auto = true;
  int cfg_gain_tenth_db = 0;
  bool baseline_valid = false;
  float baseline_dbfs = -90.0f;
  float learning_floor_dbfs = -90.0f;
  float last_noise_dbfs = -90.0f;
  uint32_t learning_since_ms = 0;
  uint32_t anomaly_since_ms = 0;
  uint32_t verify_receiving_since_ms = 0;
  uint32_t last_usb_reset_ms = 0;
  uint32_t last_tick_ms = 0;
  uint32_t soft_restarts = 0;
  uint32_t usb_resets = 0;
  uint32_t recoveries = 0;
} g;

uint32_t non_zero_ms(uint32_t now_ms) { return now_ms == 0 ? 1u : now_ms; }

bool valid_floor(float dbfs) { return std::isfinite(dbfs) && dbfs > kMinValidFloorDbfs && dbfs <= 0.0f; }

void clear_baseline_to_learning() {
  g.baseline_valid = false;
  g.learning_since_ms = 0;
  g.anomaly_since_ms = 0;
  g.verify_receiving_since_ms = 0;
  g.stage = Stage::learning;
}

bool config_changed(const Sample& s) {
  if (!g.cfg_seeded) return false;
  if (s.frequency_hz != g.cfg_frequency_hz) return true;
  if (s.gain_auto != g.cfg_gain_auto) return true;
  if (!s.gain_auto && s.gain_tenth_db != g.cfg_gain_tenth_db) return true;
  return false;
}

void record_config(const Sample& s) {
  g.cfg_seeded = true;
  g.cfg_frequency_hz = s.frequency_hz;
  g.cfg_gain_auto = s.gain_auto;
  g.cfg_gain_tenth_db = s.gain_tenth_db;
}

}  // namespace

void configure(const Config& config) { g.config = config; }
Config config() { return g.config; }

void set_enabled(bool enabled) {
  g.config.enabled = enabled;
  if (!enabled) {
    g.anomaly_since_ms = 0;
    g.learning_since_ms = 0;
    g.verify_receiving_since_ms = 0;
    if (g.stage == Stage::verifying_soft_restart) g.stage = Stage::learning;
  }
}

void reset() {
  const Config saved = g.config;
  g = State{};
  g.config = saved;
}

void note_usb_power_cycle(uint32_t now_ms) {
  g.last_usb_reset_ms = non_zero_ms(now_ms);
  clear_baseline_to_learning();
}

const char* stage_name(Stage stage) {
  switch (stage) {
    case Stage::off: return "off";
    case Stage::learning: return "learning";
    case Stage::monitoring: return "monitoring";
    case Stage::verifying_soft_restart: return "verifying_soft_restart";
    case Stage::cooldown: return "cooldown";
  }
  return "unknown";
}

Status status() { return status(g.last_tick_ms); }

Status status(uint32_t now_ms) {
  Status s{};
  s.enabled = g.config.enabled;
  s.stage = g.config.enabled ? g.stage : Stage::off;
  s.baseline_valid = g.baseline_valid;
  s.baseline_dbfs = g.baseline_dbfs;
  s.last_noise_dbfs = g.last_noise_dbfs;
  s.anomaly_ms = g.anomaly_since_ms != 0 ? (now_ms - g.anomaly_since_ms) : 0;
  s.soft_restarts = g.soft_restarts;
  s.usb_resets = g.usb_resets;
  s.recoveries = g.recoveries;
  return s;
}

Action tick(uint32_t now_ms, const Sample& sample) {
  g.last_tick_ms = now_ms;
  if (!g.counters_seeded) {
    g.counters_seeded = true;
    g.last_pd_fires = sample.pd_fires;
    g.last_crc_ok = sample.crc_ok;
  }
  const bool preamble_seen = sample.pd_fires != g.last_pd_fires;
  const bool packet_seen = sample.crc_ok != g.last_crc_ok;
  g.last_pd_fires = sample.pd_fires;
  g.last_crc_ok = sample.crc_ok;

  if (!g.config.enabled) return Action::none;

  if (!sample.lora_usb_receiving) {
    g.learning_since_ms = 0;
    g.anomaly_since_ms = 0;
    if (g.stage == Stage::verifying_soft_restart) {
      g.verify_receiving_since_ms = 0;
    } else if (g.stage == Stage::cooldown &&
               (g.last_usb_reset_ms == 0 ||
                now_ms - g.last_usb_reset_ms >= g.config.usb_reset_cooldown_ms)) {
      clear_baseline_to_learning();
    }
    return Action::none;
  }

  g.last_noise_dbfs = sample.noise_dbfs;

  // An intentional RF configuration change resets the learned floor so manual gain or
  // channel changes never false-trigger the watchdog. During post-soft-restart verification,
  // only a frequency change cancels verification (gain mode may revert to AUTO on restart).
  if (g.stage == Stage::verifying_soft_restart) {
    if (g.cfg_seeded && sample.frequency_hz != g.cfg_frequency_hz) {
      record_config(sample);
      clear_baseline_to_learning();
      return Action::none;
    }
  } else {
    if (config_changed(sample)) {
      record_config(sample);
      clear_baseline_to_learning();
      return Action::none;
    }
    record_config(sample);
  }

  if (sample.capture_active) {
    if (packet_seen || preamble_seen) g.anomaly_since_ms = 0;
    return Action::none;
  }

  if (g.stage == Stage::learning) {
    if (packet_seen && valid_floor(sample.noise_dbfs) &&
        sample.noise_dbfs <= kMaxPacketBaselineDbfs) {
      g.baseline_dbfs = sample.noise_dbfs;
      g.baseline_valid = true;
      g.learning_since_ms = 0;
      g.anomaly_since_ms = 0;
      g.stage = Stage::monitoring;
      return Action::none;
    }
    if (valid_floor(sample.noise_dbfs) && sample.noise_dbfs <= g.config.max_auto_baseline_dbfs) {
      if (g.learning_since_ms == 0) {
        g.learning_since_ms = non_zero_ms(now_ms);
        g.learning_floor_dbfs = sample.noise_dbfs;
      } else {
        g.learning_floor_dbfs = 0.85f * g.learning_floor_dbfs + 0.15f * sample.noise_dbfs;
      }
      if (now_ms - g.learning_since_ms >= g.config.baseline_learn_ms) {
        g.baseline_dbfs = g.learning_floor_dbfs;
        g.baseline_valid = true;
        g.learning_since_ms = 0;
        g.anomaly_since_ms = 0;
        g.stage = Stage::monitoring;
      }
    } else {
      g.learning_since_ms = 0;
    }
    return Action::none;
  }

  if (g.stage == Stage::monitoring) {
    if (!g.baseline_valid) {
      clear_baseline_to_learning();
      return Action::none;
    }
    if (packet_seen || preamble_seen) {
      g.anomaly_since_ms = 0;
      if (packet_seen && valid_floor(sample.noise_dbfs) &&
          sample.noise_dbfs <= kMaxPacketBaselineDbfs) {
        g.baseline_dbfs = 0.8f * g.baseline_dbfs + 0.2f * sample.noise_dbfs;
      }
      return Action::none;
    }
    if (!valid_floor(sample.noise_dbfs)) {
      g.anomaly_since_ms = 0;
      return Action::none;
    }
    if (sample.noise_dbfs < g.baseline_dbfs + kHealthyTrackMarginDb) {
      g.anomaly_since_ms = 0;
      if (sample.noise_dbfs < g.baseline_dbfs) {
        g.baseline_dbfs = 0.95f * g.baseline_dbfs + 0.05f * sample.noise_dbfs;
      }
      return Action::none;
    }
    if (sample.noise_dbfs >= g.baseline_dbfs + g.config.floor_jump_db) {
      if (g.anomaly_since_ms == 0) g.anomaly_since_ms = non_zero_ms(now_ms);
      if (now_ms - g.anomaly_since_ms >= g.config.soft_restart_ms) {
        g.stage = Stage::verifying_soft_restart;
        g.verify_receiving_since_ms = 0;
        g.anomaly_since_ms = 0;
        ++g.soft_restarts;
        return Action::soft_restart;
      }
    } else {
      g.anomaly_since_ms = 0;
    }
    return Action::none;
  }

  if (g.stage == Stage::verifying_soft_restart) {
    if (g.verify_receiving_since_ms == 0) g.verify_receiving_since_ms = non_zero_ms(now_ms);
    if (packet_seen || preamble_seen) {
      ++g.recoveries;
      record_config(sample);
      if (valid_floor(sample.noise_dbfs) && sample.noise_dbfs <= kMaxPacketBaselineDbfs) {
        g.baseline_dbfs = sample.noise_dbfs;
        g.baseline_valid = true;
      }
      g.anomaly_since_ms = 0;
      g.verify_receiving_since_ms = 0;
      g.stage = Stage::monitoring;
      return Action::none;
    }
    if (now_ms - g.verify_receiving_since_ms < g.config.verify_settle_ms) return Action::none;
    if (!valid_floor(sample.noise_dbfs)) return Action::none;
    if (sample.noise_dbfs < g.baseline_dbfs + g.config.clear_margin_db) {
      ++g.recoveries;
      record_config(sample);
      g.baseline_dbfs = sample.noise_dbfs;
      g.baseline_valid = true;
      g.anomaly_since_ms = 0;
      g.verify_receiving_since_ms = 0;
      g.stage = Stage::monitoring;
      return Action::none;
    }
    if (sample.noise_dbfs >= g.baseline_dbfs + g.config.floor_jump_db) {
      if (g.anomaly_since_ms == 0) g.anomaly_since_ms = non_zero_ms(now_ms);
      if (now_ms - g.anomaly_since_ms >= g.config.hard_reset_ms) {
        const bool cooldown_ok =
            g.last_usb_reset_ms == 0 ||
            (now_ms - g.last_usb_reset_ms) >= g.config.usb_reset_cooldown_ms;
        if (cooldown_ok) {
          g.last_usb_reset_ms = non_zero_ms(now_ms);
          ++g.usb_resets;
          clear_baseline_to_learning();
          return Action::usb_power_cycle;
        }
        g.stage = Stage::cooldown;
        g.anomaly_since_ms = 0;
        g.verify_receiving_since_ms = 0;
      }
    } else {
      g.anomaly_since_ms = 0;
    }
    return Action::none;
  }

  // Stage::cooldown: wait for natural recovery or cooldown expiry.
  if (packet_seen ||
      (g.baseline_valid && valid_floor(sample.noise_dbfs) &&
       sample.noise_dbfs < g.baseline_dbfs + g.config.clear_margin_db)) {
    ++g.recoveries;
    g.stage = Stage::monitoring;
    g.anomaly_since_ms = 0;
    return Action::none;
  }
  if (g.last_usb_reset_ms == 0 ||
      (now_ms - g.last_usb_reset_ms) >= g.config.usb_reset_cooldown_ms) {
    clear_baseline_to_learning();
  }
  return Action::none;
}

}  // namespace orcsdr::lora_rx_watchdog
