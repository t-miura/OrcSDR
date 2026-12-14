#include "lora_channel_control.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <string>

#include "freertos/FreeRTOS.h"
#include "lora_channel_power.hpp"
#include "nvs_store.hpp"

namespace orcsdr::lora_channel {
namespace {

constexpr uint8_t kDefaultMeshtasticPsk[16] = {
    0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59,
    0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01,
};

// All 16 official Meshtastic sub-GHz modem presets (matching MeshRadio.h + DisplayFormatters.cpp).
constexpr PresetInfo kPresets[] = {
    {Preset::long_fast,     "LONG_FAST",     "LongFast",    250000, 250.0f, 11, 5},
    {Preset::long_slow,     "LONG_SLOW",     "LongSlow",    125000, 125.0f, 12, 8},
    {Preset::long_moderate, "LONG_MODERATE", "LongMod",     125000, 125.0f, 11, 8},
    {Preset::medium_slow,   "MEDIUM_SLOW",   "MediumSlow",  250000, 250.0f, 10, 5},
    {Preset::medium_fast,   "MEDIUM_FAST",   "MediumFast",  250000, 250.0f,  9, 5},
    {Preset::short_slow,    "SHORT_SLOW",    "ShortSlow",   250000, 250.0f,  8, 5},
    {Preset::short_fast,    "SHORT_FAST",    "ShortFast",   250000, 250.0f,  7, 5},
    {Preset::short_turbo,   "SHORT_TURBO",   "ShortTurbo",  500000, 500.0f,  7, 5},
    {Preset::long_turbo,    "LONG_TURBO",    "LongTurbo",   500000, 500.0f, 11, 8},
    {Preset::medium_turbo,  "MEDIUM_TURBO",  "MediumTurbo", 500000, 500.0f,  9, 5},
    {Preset::lite_fast,     "LITE_FAST",     "LiteFast",    125000, 125.0f,  9, 5},
    {Preset::lite_slow,     "LITE_SLOW",     "LiteSlow",    125000, 125.0f, 10, 5},
    {Preset::narrow_fast,   "NARROW_FAST",   "NarrowFast",   62500,  62.5f,  7, 6},
    {Preset::narrow_slow,   "NARROW_SLOW",   "NarrowSlow",   62500,  62.5f,  8, 6},
    {Preset::tiny_fast,     "TINY_FAST",     "TinyFast",     15625,  15.6f,  7, 5},
    {Preset::tiny_slow,     "TINY_SLOW",     "TinySlow",     15625,  15.6f,  8, 6},
};

static_assert(std::size(kPresets) == static_cast<size_t>(Preset::count), "Preset table size mismatch");

// All 10 discrete Semtech / Meshtastic sub-GHz bandwidths (matching MeshRadio.h bwCodeToKHz).
constexpr BandwidthOption kManualBandwidths[] = {
    {8,   7812,   7.8f,   "7.8 kHz"},
    {10,  10417,  10.4f,  "10.4 kHz"},
    {16,  15625,  15.6f,  "15.6 kHz"},
    {21,  20833,  20.8f,  "20.8 kHz"},
    {31,  31250,  31.25f, "31.25 kHz"},
    {42,  41667,  41.7f,  "41.7 kHz"},
    {62,  62500,  62.5f,  "62.5 kHz"},
    {125, 125000, 125.0f, "125 kHz"},
    {250, 250000, 250.0f, "250 kHz"},
    {500, 500000, 500.0f, "500 kHz"},
};

// All 34 sub-2GHz Meshtastic regions (matching RadioInterface.cpp), including both
// JP (legacy/current official unrastered mapping: LongFast slot 12 = 923.375 MHz)
// and JP_ARIB (proposed ARIB STD-T108 200 kHz raster + 922.3 MHz split: LongFast slot 6 = 922.900 MHz).
constexpr Region kRegions[] = {
    {"US",         902000000, 928000000, 902.0f,   928.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"EU_433",     433000000, 434000000, 433.0f,   434.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"EU_868",     869400000, 869650000, 869.4f,   869.65f,  0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"EU_866",     865600000, 867600000, 865.6f,   867.6f,   0.4f, 0.0375f,  0.0f, 0.0f,   Preset::lite_fast,   0,   "Lite 866"},
    {"EU_N_868",   869400000, 869650000, 869.4f,   869.65f,  0.0f, 0.0104f,  0.0f, 0.0f,   Preset::narrow_slow, 1,   "Narrow 868"},
    {"CN",         470000000, 510000000, 470.0f,   510.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"JP",         920500000, 923500000, 920.5f,   923.5f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   "Legacy"},
    {"JP_ARIB",    920500000, 923500000, 920.5f,   923.5f,   0.0f, 0.0f,     0.2f, 922.3f, Preset::long_fast,   0,   "ARIB T108"},
    {"ANZ",        915000000, 928000000, 915.0f,   928.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"ANZ_433",    433050000, 434790000, 433.05f,  434.79f,  0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"RU",         868700000, 869200000, 868.7f,   869.2f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"KR",         920000000, 923000000, 920.0f,   923.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"TW",         920000000, 925000000, 920.0f,   925.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"IN",         865000000, 867000000, 865.0f,   867.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"NZ_865",     864000000, 868000000, 864.0f,   868.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"TH",         920000000, 925000000, 920.0f,   925.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"UA_433",     433000000, 434700000, 433.0f,   434.7f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"MY_433",     433000000, 435000000, 433.0f,   435.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"MY_919",     919000000, 924000000, 919.0f,   924.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"SG_923",     917000000, 925000000, 917.0f,   925.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"PH_433",     433000000, 434700000, 433.0f,   434.7f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"PH_868",     868000000, 869400000, 868.0f,   869.4f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"PH_915",     915000000, 918000000, 915.0f,   918.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"KZ_433",     433075000, 434775000, 433.075f, 434.775f, 0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"KZ_863",     863000000, 868000000, 863.0f,   868.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"NP_865",     865000000, 868000000, 865.0f,   868.0f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"BR_902",     902000000, 907500000, 902.0f,   907.5f,   0.0f, 0.0f,     0.0f, 0.0f,   Preset::long_fast,   0,   ""},
    {"ITU1_2M",    144000000, 146000000, 144.0f,   146.0f,   0.0f, 0.0022f,  0.0f, 0.0f,   Preset::tiny_fast,   26,  "Ham 2m"},
    {"ITU2_2M",    144000000, 148000000, 144.0f,   148.0f,   0.0f, 0.0022f,  0.0f, 0.0f,   Preset::tiny_fast,   51,  "Ham 2m"},
    {"ITU3_2M",    144000000, 148000000, 144.0f,   148.0f,   0.0f, 0.0022f,  0.0f, 0.0f,   Preset::tiny_fast,   33,  "Ham 2m"},
    {"ITU2_125CM", 220000000, 225000000, 220.0f,   225.0f,   0.0f, 0.01875f, 0.0f, 0.0f,   Preset::narrow_slow, 37,  "Ham 1.25m"},
    {"ITU1_70CM",  430000000, 440000000, 430.0f,   440.0f,   0.0f, 0.01875f, 0.0f, 0.0f,   Preset::narrow_slow, 37,  "Ham 70cm"},
    {"ITU2_70CM",  420000000, 450000000, 420.0f,   450.0f,   0.0f, 0.01875f, 0.0f, 0.0f,   Preset::narrow_slow, 137, "Ham 70cm"},
    {"ITU3_70CM",  430000000, 450000000, 430.0f,   450.0f,   0.0f, 0.01875f, 0.0f, 0.0f,   Preset::narrow_slow, 37,  "Ham 70cm"},
};

// Legacy 24-region table order for migrating saved `lora_region` u8 indices cleanly.
constexpr const char* kLegacyRegionCodes[] = {
    "US",     "EU_433", "EU_868", "CN",     "JP",     "ANZ",
    "ANZ_433","RU",     "KR",     "TW",     "IN",     "NZ_865",
    "TH",     "UA_433", "MY_433", "MY_919", "SG_923", "PH_433",
    "PH_868", "PH_915", "KZ_433", "KZ_863", "NP_865", "BR_902",
};

Selection current{};
std::atomic<uint32_t> active_bandwidth_hz{kLongFastBandwidthHz};
bool scanning = false;
uint8_t survey_next_span = 0;
uint8_t survey_results_count = 0;
uint32_t survey_next_ms = 0;
uint32_t survey_restore_hz = 0;
uint32_t survey_frequency_hz = 0;
bool survey_waiting_for_sample = false;
SurveyResult survey_results[14]{};
uint32_t survey_sample_deadline_ms = 0;

// Band-limited power of the span being measured. The DSP task adds IQ blocks; the receiver task reads and re-arms.
constexpr uint32_t kSettleMs = 300;
constexpr uint32_t kMinSettledMs = 200;
constexpr uint32_t kSampleWaitMs = 2500;
portMUX_TYPE g_power_mux = portMUX_INITIALIZER_UNLOCKED;
bool power_armed = false;
uint32_t power_generation = 0;
uint32_t power_settle_at_ms = 0;
uint32_t power_rate_sps = 0;
power::Sums power_sums{};

void arm_power() {
  portENTER_CRITICAL(&g_power_mux);
  power_armed = true;
  power_settle_at_ms = 0;
  power_rate_sps = 0;
  power_sums = {};
  ++power_generation;
  portEXIT_CRITICAL(&g_power_mux);
}

void disarm_power() {
  portENTER_CRITICAL(&g_power_mux);
  power_armed = false;
  power_settle_at_ms = 0;
  power_rate_sps = 0;
  power_sums = {};
  ++power_generation;
  portEXIT_CRITICAL(&g_power_mux);
}

bool ranks_above(const SurveyResult& a, const SurveyResult& b) {
  if (a.settled != b.settled) return a.settled;
  return a.level_dbfs > b.level_dbfs;
}

void retain_survey_result(uint32_t freq_hz, float level_dbfs, bool settled) {
  if (survey_results_count >= std::size(survey_results)) return;
  uint8_t index = survey_results_count++;
  survey_results[index] = {freq_hz, level_dbfs, settled};
  while (index > 0 && ranks_above(survey_results[index], survey_results[index - 1])) {
    std::swap(survey_results[index], survey_results[index - 1]);
    --index;
  }
}

void recompute_active_params() {
  if (current.use_preset) {
    const auto& p = preset_info(current.preset);
    current.bandwidth_hz = p.bandwidth_hz;
    current.bw_khz = p.bw_khz;
    current.sf = p.sf;
    current.cr = p.cr;
    const int bw_idx = find_bandwidth_option_hz(p.bandwidth_hz);
    if (bw_idx >= 0) current.bw_option_index = static_cast<uint8_t>(bw_idx);
  } else {
    const auto& bw = bandwidth_option(current.bw_option_index);
    current.bandwidth_hz = bw.bandwidth_hz;
    current.bw_khz = bw.bw_khz;
    current.sf = std::clamp<uint8_t>(current.sf, 7, 12);
    current.cr = std::clamp<uint8_t>(current.cr, 5, 8);
  }
  const uint16_t max_slots = slot_count(current.region_index, current.bw_khz);
  if (max_slots == 0) {
    current.slot = 1;
  } else if (current.slot < 1 || current.slot > max_slots) {
    current.slot = default_slot(current.region_index, current.bw_khz,
                                effective_channel_name(current));
  }
  const uint32_t base_hz =
      current.override_frequency_hz != 0
          ? current.override_frequency_hz
          : frequency_hz(current.region_index, current.slot, current.bw_khz);
  const int64_t tuned = static_cast<int64_t>(base_hz) + static_cast<int64_t>(current.frequency_offset_hz);
  current.frequency_hz = static_cast<uint32_t>(std::clamp<int64_t>(tuned, 24000000LL, 1766000000LL));
  active_bandwidth_hz.store(current.bandwidth_hz, std::memory_order_relaxed);
}

int hex_val(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}

int b64_val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return 26 + (c - 'a');
  if (c >= '0' && c <= '9') return 52 + (c - '0');
  if (c == '+' || c == '-') return 62;
  if (c == '/' || c == '_') return 63;
  return -1;
}

bool decode_base64(const char* text, uint8_t* out, size_t cap, size_t* out_len) {
  if (text == nullptr || out == nullptr || out_len == nullptr) return false;
  size_t len = 0;
  uint32_t acc = 0;
  int bits = 0;
  for (const char* p = text; *p != '\0'; ++p) {
    if (*p == '=' || std::isspace(static_cast<unsigned char>(*p))) continue;
    const int v = b64_val(*p);
    if (v < 0) return false;
    acc = (acc << 6) | static_cast<uint32_t>(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (len >= cap) return false;
      out[len++] = static_cast<uint8_t>((acc >> bits) & 0xffu);
    }
  }
  *out_len = len;
  return len > 0;
}

bool iequals_alnum(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) return false;
  while (true) {
    while (*a == '_' || *a == '-' || *a == ' ') ++a;
    while (*b == '_' || *b == '-' || *b == ' ') ++b;
    const char ca = static_cast<char>(std::tolower(static_cast<unsigned char>(*a)));
    const char cb = static_cast<char>(std::tolower(static_cast<unsigned char>(*b)));
    if (ca != cb) return false;
    if (ca == '\0') return true;
    ++a;
    ++b;
  }
}

}  // namespace

size_t region_count() { return std::size(kRegions); }

const Region& region(size_t index) {
  return kRegions[std::min(index, std::size(kRegions) - 1)];
}

int find_region(const char* code) {
  if (code == nullptr || *code == '\0') return -1;
  for (size_t i = 0; i < std::size(kRegions); ++i) {
    if (std::strcmp(kRegions[i].code, code) == 0) return static_cast<int>(i);
  }
  // Case-insensitive fallback (e.g. "jp_arib", "jp-arib").
  for (size_t i = 0; i < std::size(kRegions); ++i) {
    if (iequals_alnum(kRegions[i].code, code)) return static_cast<int>(i);
  }
  return -1;
}

size_t preset_count() { return std::size(kPresets); }

const PresetInfo& preset_info(Preset preset) {
  const size_t idx = static_cast<size_t>(preset);
  return kPresets[idx < std::size(kPresets) ? idx : 0];
}

const PresetInfo& preset_info(size_t index) {
  return kPresets[index < std::size(kPresets) ? index : 0];
}

int find_preset(const char* name) {
  if (name == nullptr || *name == '\0') return -1;
  for (size_t i = 0; i < std::size(kPresets); ++i) {
    if (iequals_alnum(kPresets[i].enum_name, name) ||
        iequals_alnum(kPresets[i].display_name, name))
      return static_cast<int>(i);
  }
  return -1;
}

size_t bandwidth_option_count() { return std::size(kManualBandwidths); }

const BandwidthOption& bandwidth_option(size_t index) {
  return kManualBandwidths[index < std::size(kManualBandwidths) ? index : 8];
}

int find_bandwidth_option_hz(uint32_t bandwidth_hz) {
  int best = -1;
  uint32_t best_diff = 0xffffffffu;
  for (size_t i = 0; i < std::size(kManualBandwidths); ++i) {
    const uint32_t d = kManualBandwidths[i].bandwidth_hz > bandwidth_hz
                           ? kManualBandwidths[i].bandwidth_hz - bandwidth_hz
                           : bandwidth_hz - kManualBandwidths[i].bandwidth_hz;
    if (d < best_diff) {
      best_diff = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

int find_bandwidth_option_code(uint16_t code) {
  for (size_t i = 0; i < std::size(kManualBandwidths); ++i) {
    if (kManualBandwidths[i].code == code) return static_cast<int>(i);
  }
  return -1;
}

uint32_t djb2_hash(const char* text) {
  uint32_t hash = 5381;
  if (text == nullptr) return hash;
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(text); *p != '\0'; ++p)
    hash = ((hash << 5) + hash) + *p;
  return hash;
}

const char* effective_channel_name(const Selection& sel) {
  if (sel.channel_name[0] != '\0') return sel.channel_name;
  if (sel.use_preset) return preset_info(sel.preset).display_name;
  return "Custom";
}

SlotPlan slot_plan(size_t region_index, float bw_khz) {
  SlotPlan out{};
  const Region& r = region(region_index);
  if (bw_khz <= 0.0f || r.freq_end_mhz <= r.freq_start_mhz) return out;

  // Exact float32 slot-count and split arithmetic matching Meshtastic MeshRadio.h RegionInfo::getSlotPlan().
  const float bw_mhz = bw_khz / 1000.0f;
  const float spacing = r.spacing_mhz;
  float padding = r.padding_mhz;
  uint32_t num_units = 0;
  if (r.unit_channel_mhz > 0.0f) {
    num_units = static_cast<uint32_t>((bw_mhz / r.unit_channel_mhz) * (1.0f - 1e-6f)) + 1u;
    const float slot_span = static_cast<float>(num_units) * r.unit_channel_mhz;
    padding = slot_span > bw_mhz ? (slot_span - bw_mhz) * 0.5f : 0.0f;
  }
  const float width = spacing + (padding * 2.0f) + bw_mhz;
  const float center_offset = (bw_mhz * 0.5f) + padding;
  const float lower_first = r.freq_start_mhz + center_offset;
  if (width <= 0.0f) return out;

  // High-precision doubles for exact Hz frequencies (avoiding float32 ~24 Hz ULP jitter at 922 MHz).
  const double start_d = static_cast<double>(r.start_hz) / 1.0e6;
  const double bw_d = static_cast<double>(bw_khz) / 1000.0;
  const double spacing_d = static_cast<double>(spacing);
  double padding_d = static_cast<double>(r.padding_mhz);
  if (r.unit_channel_mhz > 0.0f) {
    const double unit_d = std::round(static_cast<double>(r.unit_channel_mhz) * 1000.0) / 1000.0;
    const double span_d = static_cast<double>(num_units) * unit_d;
    padding_d = span_d > bw_d ? (span_d - bw_d) * 0.5 : 0.0;
  }
  const double width_d = spacing_d + padding_d * 2.0 + bw_d;
  const double center_offset_d = bw_d * 0.5 + padding_d;
  const double lower_first_d = start_d + center_offset_d;

  auto count_sub_band = [&](float sub_start, float sub_end) -> uint32_t {
    const float span = sub_end - sub_start;
    if ((span + spacing) <= 0.0f) return 0;
    const float endpoint_eps = sub_end * 1.5e-7f;
    const float max_eps = width * 0.25f;
    const float tol = endpoint_eps < max_eps ? endpoint_eps : max_eps;
    return static_cast<uint32_t>((((span + spacing) + tol) / width) * (1.0f + 1e-6f));
  };

  out.width_mhz = width;
  out.num_units = static_cast<uint8_t>(std::min<uint32_t>(num_units, 255));
  out.width_d = width_d;

  if (r.band_split_mhz > r.freq_start_mhz && r.band_split_mhz < r.freq_end_mhz) {
    const uint32_t lower_count = count_sub_band(r.freq_start_mhz, r.band_split_mhz);
    const uint32_t upper_count = count_sub_band(r.band_split_mhz, r.freq_end_mhz);
    const uint32_t total = lower_count + upper_count;
    const float upper_first = r.band_split_mhz + center_offset;
    const double split_d = std::round(static_cast<double>(r.band_split_mhz) * 1000.0) / 1000.0;
    const double upper_first_d = split_d + center_offset_d;
    out.count = static_cast<uint16_t>(std::min<uint32_t>(total, 65535));
    out.lower_count = static_cast<uint16_t>(std::min<uint32_t>(lower_count, 65535));
    out.first_center_mhz = (lower_count > 0 || upper_count == 0) ? lower_first : upper_first;
    out.upper_first_center_mhz = upper_first;
    out.first_center_d = (lower_count > 0 || upper_count == 0) ? lower_first_d : upper_first_d;
    out.upper_first_center_d = upper_first_d;
    return out;
  }

  if (r.unit_channel_mhz <= 0.0f) {
    const float span = r.freq_end_mhz - r.freq_start_mhz;
    const uint32_t cnt = span < width ? 0u : static_cast<uint32_t>(std::round((span + spacing) / width));
    out.count = static_cast<uint16_t>(std::min<uint32_t>(cnt, 65535));
    out.lower_count = out.count;
    out.first_center_mhz = lower_first;
    out.upper_first_center_mhz = lower_first;
    out.first_center_d = lower_first_d;
    out.upper_first_center_d = lower_first_d;
    return out;
  }

  const uint32_t cnt = count_sub_band(r.freq_start_mhz, r.freq_end_mhz);
  out.count = static_cast<uint16_t>(std::min<uint32_t>(cnt, 65535));
  out.lower_count = out.count;
  out.first_center_mhz = lower_first;
  out.upper_first_center_mhz = lower_first;
  out.first_center_d = lower_first_d;
  out.upper_first_center_d = lower_first_d;
  return out;
}

uint16_t slot_count(size_t region_index, float bw_khz) {
  return slot_plan(region_index, bw_khz).count;
}

uint16_t default_slot(size_t region_index, float bw_khz, const char* channel_name) {
  const Region& r = region(region_index);
  const uint16_t count = slot_count(region_index, bw_khz);
  if (count == 0) return 1;
  if (r.override_slot > 0 && r.override_slot <= count) return r.override_slot;
  const char* name = (channel_name != nullptr && *channel_name != '\0') ? channel_name : "LongFast";
  return static_cast<uint16_t>(djb2_hash(name) % count + 1u);
}

uint32_t frequency_hz(size_t region_index, uint16_t slot, float bw_khz) {
  const Region& r = region(region_index);
  const SlotPlan plan = slot_plan(region_index, bw_khz);
  if (plan.count == 0) {
    // Bandwidth wider than region span (e.g. 500 kHz on EU_868): center on band midpoint.
    return r.start_hz + (r.end_hz - r.start_hz) / 2u;
  }
  const uint16_t clamped = std::clamp<uint16_t>(slot == 0 ? 1 : slot, 1, plan.count);
  const uint32_t idx = static_cast<uint32_t>(clamped - 1u);
  const double center_mhz = (plan.lower_count < plan.count && idx >= plan.lower_count)
                                ? (plan.upper_first_center_d +
                                   static_cast<double>(idx - plan.lower_count) * plan.width_d)
                                : (plan.first_center_d + static_cast<double>(idx) * plan.width_d);
  return static_cast<uint32_t>(std::llround(center_mhz * 1.0e6));
}

uint16_t slot_for_frequency(size_t region_index, uint32_t frequency, float bw_khz) {
  const SlotPlan plan = slot_plan(region_index, bw_khz);
  if (plan.count == 0) return 0;
  for (uint16_t s = 1; s <= plan.count; ++s) {
    const uint32_t f = frequency_hz(region_index, s, bw_khz);
    const uint32_t diff = f > frequency ? f - frequency : frequency - f;
    if (diff <= 500u) return s;
  }
  return 0;
}

size_t jp_arib_unit_channels(size_t region_index, uint16_t slot, float bw_khz,
                             uint8_t* out_channels, size_t capacity) {
  const Region& r = region(region_index);
  if (r.unit_channel_mhz <= 0.0f || out_channels == nullptr || capacity == 0) return 0;
  const SlotPlan plan = slot_plan(region_index, bw_khz);
  if (plan.count == 0 || plan.num_units == 0 || slot < 1 || slot > plan.count) return 0;
  constexpr uint32_t kBaseCh = 24;   // ARIB STD-T108 ch 24 = 920.6 MHz .. ch 38 = 923.4 MHz
  constexpr uint32_t kLowerCh = 9;   // ch 24..32 (920.5..922.3 MHz)
  const uint32_t idx = static_cast<uint32_t>(slot - 1u);
  const uint32_t start_ch = (plan.lower_count < plan.count && idx >= plan.lower_count)
                                ? (kBaseCh + kLowerCh + (idx - plan.lower_count) * plan.num_units)
                                : (kBaseCh + idx * plan.num_units);
  const size_t n = std::min<size_t>(plan.num_units, capacity);
  for (size_t i = 0; i < n; ++i) out_channels[i] = static_cast<uint8_t>(start_ch + i);
  return n;
}

uint16_t slot_count(size_t region_index) {
  return slot_count(region_index, current.bw_khz);
}

uint16_t default_slot(size_t region_index) {
  return default_slot(region_index, current.bw_khz, effective_channel_name(current));
}

uint32_t frequency_hz(size_t region_index, uint16_t slot) {
  return frequency_hz(region_index, slot, current.bw_khz);
}

uint16_t slot_for_frequency(size_t region_index, uint32_t frequency) {
  return slot_for_frequency(region_index, frequency, current.bw_khz);
}

void resolve_psk(const Selection& sel, uint8_t out_key[32], size_t* out_len,
                 bool* out_try_default) {
  if (out_key == nullptr || out_len == nullptr || out_try_default == nullptr) return;
  std::memset(out_key, 0, 32);
  *out_len = 0;
  *out_try_default = true;
  switch (sel.psk_mode) {
    case PskMode::none:
      *out_try_default = false;
      return;
    case PskMode::default_aq:
      std::memcpy(out_key, kDefaultMeshtasticPsk, sizeof(kDefaultMeshtasticPsk));
      *out_len = sizeof(kDefaultMeshtasticPsk);
      return;
    case PskMode::simple:
      if (sel.simple_psk_id == 0) {
        *out_try_default = false;
        return;
      }
      std::memcpy(out_key, kDefaultMeshtasticPsk, sizeof(kDefaultMeshtasticPsk));
      out_key[15] = static_cast<uint8_t>(kDefaultMeshtasticPsk[15] + (sel.simple_psk_id - 1u));
      *out_len = sizeof(kDefaultMeshtasticPsk);
      return;
    case PskMode::custom:
      if (sel.custom_psk_len == 16 || sel.custom_psk_len == 32) {
        std::memcpy(out_key, sel.custom_psk, sel.custom_psk_len);
        *out_len = sel.custom_psk_len;
      }
      return;
  }
}

bool parse_psk_text(const char* text, PskMode* out_mode, uint8_t* out_simple_id,
                    uint8_t out_key[32], uint8_t* out_len) {
  if (text == nullptr || out_mode == nullptr || out_simple_id == nullptr ||
      out_key == nullptr || out_len == nullptr)
    return false;
  while (std::isspace(static_cast<unsigned char>(*text))) ++text;
  if (*text == '\0' || iequals_alnum(text, "none")) {
    *out_mode = PskMode::none;
    *out_simple_id = 0;
    *out_len = 0;
    return true;
  }
  if (iequals_alnum(text, "default") || std::strcmp(text, "AQ==") == 0) {
    *out_mode = PskMode::default_aq;
    *out_simple_id = 1;
    *out_len = 0;
    return true;
  }
  if (std::strncmp(text, "simple:", 7) == 0 || std::strncmp(text, "SIMPLE:", 7) == 0) {
    char* end = nullptr;
    const unsigned long id = std::strtoul(text + 7, &end, 10);
    if (end == text + 7 || id > 255) return false;
    if (id == 0) {
      *out_mode = PskMode::none;
      *out_simple_id = 0;
    } else if (id == 1) {
      *out_mode = PskMode::default_aq;
      *out_simple_id = 1;
    } else {
      *out_mode = PskMode::simple;
      *out_simple_id = static_cast<uint8_t>(id);
    }
    *out_len = 0;
    return true;
  }
  // Check raw hex (32 or 64 hex digits, optional 0x prefix).
  const char* hex = (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) ? text + 2 : text;
  const size_t hex_len = std::strlen(hex);
  if (hex_len == 32 || hex_len == 64) {
    uint8_t decoded[32]{};
    bool ok = true;
    for (size_t i = 0; i < hex_len / 2; ++i) {
      const int hi = hex_val(hex[i * 2]);
      const int lo = hex_val(hex[i * 2 + 1]);
      if (hi < 0 || lo < 0) {
        ok = false;
        break;
      }
      decoded[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    if (ok) {
      *out_mode = PskMode::custom;
      *out_simple_id = 0;
      std::memcpy(out_key, decoded, hex_len / 2);
      *out_len = static_cast<uint8_t>(hex_len / 2);
      return true;
    }
  }
  // Base64 (supports Meshtastic 1-byte simple keys like "AQ==", "Ag==", or 16B / 32B AES keys).
  uint8_t decoded[32]{};
  size_t dlen = 0;
  if (!decode_base64(text, decoded, sizeof(decoded), &dlen)) return false;
  if (dlen == 1) {
    if (decoded[0] == 0) {
      *out_mode = PskMode::none;
      *out_simple_id = 0;
    } else if (decoded[0] == 1) {
      *out_mode = PskMode::default_aq;
      *out_simple_id = 1;
    } else {
      *out_mode = PskMode::simple;
      *out_simple_id = decoded[0];
    }
    *out_len = 0;
    return true;
  }
  if (dlen == 16 || dlen == 32) {
    *out_mode = PskMode::custom;
    *out_simple_id = 0;
    std::memcpy(out_key, decoded, dlen);
    *out_len = static_cast<uint8_t>(dlen);
    return true;
  }
  return false;
}

void format_psk_summary(const Selection& sel, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return;
  switch (sel.psk_mode) {
    case PskMode::default_aq:
      std::snprintf(out, out_size, "DEFAULT (AQ==)");
      break;
    case PskMode::none:
      std::snprintf(out, out_size, "NONE (PLAIN)");
      break;
    case PskMode::simple:
      std::snprintf(out, out_size, "SIMPLE #%u", static_cast<unsigned>(sel.simple_psk_id));
      break;
    case PskMode::custom:
      if (sel.custom_psk_len == 16 || sel.custom_psk_len == 32) {
        std::snprintf(out, out_size, "AES-%u %02X%02X..%02X",
                      static_cast<unsigned>(sel.custom_psk_len * 8u),
                      static_cast<unsigned>(sel.custom_psk[0]),
                      static_cast<unsigned>(sel.custom_psk[1]),
                      static_cast<unsigned>(sel.custom_psk[sel.custom_psk_len - 1]));
      } else {
        std::snprintf(out, out_size, "CUSTOM (EMPTY)");
      }
      break;
  }
}

const Selection& selection() { return current; }

bool save(NvsStore& store) {
  bool ok = true;
  ok &= store.put_string("lora_reg_code", region(current.region_index).code);
  ok &= store.put_u8("lora_region", current.region_index);
  ok &= store.put_u16("lora_slot", current.slot);
  ok &= store.put_bool("lora_use_pre", current.use_preset);
  ok &= store.put_u8("lora_preset", static_cast<uint8_t>(current.preset));
  ok &= store.put_u8("lora_bw_idx", current.bw_option_index);
  ok &= store.put_u8("lora_sf", current.sf);
  ok &= store.put_u8("lora_cr", current.cr);
  ok &= store.put_u32("lora_ov_hz", current.override_frequency_hz);
  ok &= store.put_i32("lora_off_hz", current.frequency_offset_hz);
  ok &= store.put_u8("lora_ldro", current.ldro_mode);
  ok &= store.put_u8("lora_prelen", current.preamble_length);
  ok &= store.put_u8("lora_sw", current.sync_word);
  ok &= store.put_string("lora_chname", current.channel_name);
  ok &= store.put_u8("lora_pskm", static_cast<uint8_t>(current.psk_mode));
  ok &= store.put_u8("lora_psks", current.simple_psk_id);
  if (current.psk_mode == PskMode::custom &&
      (current.custom_psk_len == 16 || current.custom_psk_len == 32)) {
    ok &= store.put_bytes("lora_pskc", current.custom_psk, current.custom_psk_len);
  } else {
    store.remove("lora_pskc");
  }
  ok &= store.put_i32("lora_ppm", current.dongle_ppm);
  current.persisted = ok;
  return ok;
}

void load(NvsStore& store) {
  const bool has_new = store.is_key("lora_reg_code");
  const bool has_legacy = store.is_key("lora_region") && store.is_key("lora_slot");
  current.persisted = has_new || has_legacy;
  if (!current.persisted) {
    recompute_active_params();
    return;
  }

  int region_index = 0;
  if (has_new) {
    const std::string code = store.get_string("lora_reg_code", "US");
    region_index = find_region(code.c_str());
    if (region_index < 0) region_index = 0;
  } else {
    // Migrate legacy 24-region u8 index (e.g. legacy 4 = "JP") to new table index.
    const uint8_t legacy_idx = store.get_u8("lora_region", 0);
    if (legacy_idx < std::size(kLegacyRegionCodes)) {
      region_index = find_region(kLegacyRegionCodes[legacy_idx]);
    }
    if (region_index < 0) region_index = 0;
  }
  current.region_index = static_cast<uint8_t>(region_index);
  current.use_preset = store.get_bool("lora_use_pre", true);
  const uint8_t raw_preset = store.get_u8("lora_preset", static_cast<uint8_t>(Preset::long_fast));
  current.preset = raw_preset < static_cast<uint8_t>(Preset::count)
                       ? static_cast<Preset>(raw_preset)
                       : Preset::long_fast;
  const uint8_t raw_bw = store.get_u8("lora_bw_idx", 8);
  current.bw_option_index = raw_bw < std::size(kManualBandwidths) ? raw_bw : 8;
  current.sf = std::clamp<uint8_t>(store.get_u8("lora_sf", 11), 7, 12);
  current.cr = std::clamp<uint8_t>(store.get_u8("lora_cr", 5), 5, 8);
  current.override_frequency_hz = store.get_u32("lora_ov_hz", 0);
  current.frequency_offset_hz = std::clamp<int32_t>(store.get_i32("lora_off_hz", 0), -500000, 500000);
  current.ldro_mode = std::min<uint8_t>(store.get_u8("lora_ldro", 0), 2);
  current.preamble_length = store.get_u8("lora_prelen", 0);
  current.sync_word = store.get_u8("lora_sw", 0);
  const std::string ch = store.get_string("lora_chname", "");
  std::strncpy(current.channel_name, ch.c_str(), sizeof(current.channel_name) - 1);
  current.channel_name[sizeof(current.channel_name) - 1] = '\0';
  const uint8_t raw_pskm = store.get_u8("lora_pskm", 0);
  current.psk_mode = raw_pskm <= static_cast<uint8_t>(PskMode::custom)
                         ? static_cast<PskMode>(raw_pskm)
                         : PskMode::default_aq;
  current.simple_psk_id = store.get_u8("lora_psks", 1);
  current.custom_psk_len = 0;
  if (current.psk_mode == PskMode::custom) {
    const size_t blen = store.bytes_length("lora_pskc");
    if ((blen == 16 || blen == 32) && store.get_bytes("lora_pskc", current.custom_psk, blen) == blen) {
      current.custom_psk_len = static_cast<uint8_t>(blen);
    } else {
      current.psk_mode = PskMode::default_aq;
    }
  }
  current.dongle_ppm = static_cast<int16_t>(std::clamp<int32_t>(store.get_i32("lora_ppm", 0), -200, 200));
  current.slot = store.get_u16("lora_slot", 0);
  recompute_active_params();
  if (!has_new) (void)save(store);  // persist migrated region code
}

bool adopt(const char* region_code, uint32_t configured_frequency_hz) {
  if (current.persisted) return false;
  int region_index = find_region(region_code);
  if (region_index < 0 && region_code != nullptr && std::strncmp(region_code, "US", 2) == 0)
    region_index = 0;
  if (region_index < 0) return false;
  const uint16_t slot =
      slot_for_frequency(static_cast<size_t>(region_index), configured_frequency_hz, current.bw_khz);
  if (slot == 0) return false;
  current.region_index = static_cast<uint8_t>(region_index);
  current.slot = slot;
  current.override_frequency_hz = 0;
  recompute_active_params();
  return true;
}

bool choose(size_t region_index, uint16_t slot, NvsStore& store) {
  if (region_index >= region_count()) return false;
  const uint16_t count = slot_count(region_index, current.bw_khz);
  if (slot == 0) {
    slot = default_slot(region_index, current.bw_khz, effective_channel_name(current));
  } else if (count > 0 && slot > count) {
    return false;
  }
  current.region_index = static_cast<uint8_t>(region_index);
  current.slot = slot == 0 ? 1 : slot;
  current.override_frequency_hz = 0;
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_preset(Preset preset, uint16_t slot, NvsStore& store) {
  if (static_cast<size_t>(preset) >= preset_count()) return false;
  current.use_preset = true;
  current.preset = preset;
  const auto& p = preset_info(preset);
  current.bw_khz = p.bw_khz;
  current.bandwidth_hz = p.bandwidth_hz;
  current.sf = p.sf;
  current.cr = p.cr;
  current.override_frequency_hz = 0;
  if (slot == 0) {
    current.slot = default_slot(current.region_index, current.bw_khz,
                                effective_channel_name(current));
  } else {
    const uint16_t max_slots = slot_count(current.region_index, current.bw_khz);
    current.slot = max_slots == 0 ? 1 : std::clamp<uint16_t>(slot, 1, max_slots);
  }
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_use_preset(bool use_preset, NvsStore& store) {
  current.use_preset = use_preset;
  if (use_preset) {
    current.slot = default_slot(current.region_index, preset_info(current.preset).bw_khz,
                                effective_channel_name(current));
  } else {
    current.slot = default_slot(current.region_index, bandwidth_option(current.bw_option_index).bw_khz,
                                effective_channel_name(current));
  }
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_manual_bandwidth(size_t bw_option_index, NvsStore& store) {
  if (bw_option_index >= bandwidth_option_count()) return false;
  current.use_preset = false;
  current.bw_option_index = static_cast<uint8_t>(bw_option_index);
  current.slot = default_slot(current.region_index, bandwidth_option(bw_option_index).bw_khz,
                              effective_channel_name(current));
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_manual_sf(uint8_t sf, NvsStore& store) {
  if (sf < 7 || sf > 12) return false;
  current.use_preset = false;
  current.sf = sf;
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_manual_cr(uint8_t cr, NvsStore& store) {
  if (cr < 5 || cr > 8) return false;
  current.use_preset = false;
  current.cr = cr;
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_override_frequency(uint32_t freq_hz, NvsStore& store) {
  if (freq_hz != 0 && (freq_hz < 24000000u || freq_hz > 1766000000u)) return false;
  current.override_frequency_hz = freq_hz;
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_frequency_offset(int32_t offset_hz, NvsStore& store) {
  current.frequency_offset_hz = std::clamp<int32_t>(offset_hz, -500000, 500000);
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_ldro_mode(uint8_t ldro_mode, NvsStore& store) {
  if (ldro_mode > 2) return false;
  current.ldro_mode = ldro_mode;
  (void)save(store);
  return true;
}

bool set_preamble_length(uint8_t preamble_length, NvsStore& store) {
  if (preamble_length != 0 && (preamble_length < 4 || preamble_length > 64)) return false;
  current.preamble_length = preamble_length;
  (void)save(store);
  return true;
}

bool set_sync_word(uint8_t sync_word, NvsStore& store) {
  current.sync_word = sync_word;
  (void)save(store);
  return true;
}

bool set_channel_name(const char* name, NvsStore& store) {
  if (name == nullptr) {
    current.channel_name[0] = '\0';
  } else {
    std::strncpy(current.channel_name, name, sizeof(current.channel_name) - 1);
    current.channel_name[sizeof(current.channel_name) - 1] = '\0';
  }
  if (current.override_frequency_hz == 0) {
    current.slot = default_slot(current.region_index, current.bw_khz,
                                effective_channel_name(current));
  }
  recompute_active_params();
  (void)save(store);
  return true;
}

bool set_psk_simple(PskMode mode, uint8_t simple_id, NvsStore& store) {
  if (mode == PskMode::custom) return false;
  current.psk_mode = mode;
  current.simple_psk_id = mode == PskMode::default_aq ? 1 : mode == PskMode::none ? 0 : simple_id;
  (void)save(store);
  return true;
}

bool set_psk_custom(const uint8_t* key, size_t len, NvsStore& store) {
  if (key == nullptr || (len != 16 && len != 32)) return false;
  current.psk_mode = PskMode::custom;
  std::memcpy(current.custom_psk, key, len);
  current.custom_psk_len = static_cast<uint8_t>(len);
  (void)save(store);
  return true;
}

bool set_dongle_ppm(int16_t ppm, NvsStore& store) {
  current.dongle_ppm = static_cast<int16_t>(std::clamp<int>(ppm, -200, 200));
  (void)save(store);
  return true;
}

void start_survey(uint32_t restore_frequency_hz, uint32_t now_ms) {
  survey_restore_hz = restore_frequency_hz;
  survey_next_span = 0;
  survey_results_count = 0;
  survey_next_ms = now_ms;
  survey_frequency_hz = 0;
  survey_waiting_for_sample = false;
  scanning = true;
}

uint32_t cancel_survey() {
  scanning = false;
  survey_waiting_for_sample = false;
  disarm_power();
  return survey_restore_hz;
}

SurveyStep service_survey(uint32_t now_ms, bool receiver_is_lora, ChannelReading reading) {
  if (!scanning || !receiver_is_lora || now_ms < survey_next_ms) return {};
  const uint8_t spans = survey_span_count();
  SurveyStep step{};
  if (survey_waiting_for_sample) {
    if (!reading.ready && now_ms < survey_sample_deadline_ms) return {};
    retain_survey_result(survey_frequency_hz, reading.dbfs, reading.ready);
    step.sampled_frequency_hz = survey_frequency_hz;
    step.sampled_level_dbfs = reading.dbfs;
    step.span = survey_results_count;
    step.sampled = true;
    step.settled = reading.ready;
    survey_waiting_for_sample = false;
    disarm_power();
    if (survey_next_span >= spans) {
      scanning = false;
      step.frequency_hz = survey_restore_hz;
      step.restore = true;
      return step;
    }
  }
  const uint16_t slots = std::max<uint16_t>(1, slot_count(current.region_index));
  const uint16_t slot = spans <= 1
                            ? 1
                            : static_cast<uint16_t>(
                                  1u + static_cast<uint32_t>(survey_next_span) * (slots - 1u) /
                                           (spans - 1u));
  ++survey_next_span;
  survey_frequency_hz = frequency_hz(current.region_index, slot);
  survey_waiting_for_sample = true;
  survey_next_ms = now_ms + 750;
  survey_sample_deadline_ms = now_ms + kSampleWaitMs;
  arm_power();
  step.frequency_hz = survey_frequency_hz;
  return step;
}

void note_survey_tuned(uint32_t now_ms) {
  portENTER_CRITICAL(&g_power_mux);
  if (power_armed && power_settle_at_ms == 0) power_settle_at_ms = now_ms + kSettleMs;
  portEXIT_CRITICAL(&g_power_mux);
}

ChannelReading survey_channel_reading(uint32_t) {
  portENTER_CRITICAL(&g_power_mux);
  const bool armed = power_armed;
  const uint32_t settle_at = power_settle_at_ms;
  const uint32_t rate = power_rate_sps;
  const power::Sums sums = power_sums;
  portEXIT_CRITICAL(&g_power_mux);
  ChannelReading reading;
  if (!armed || sums.count == 0) return reading;
  reading.dbfs = power::dbfs(sums);
  reading.ready = settle_at != 0 && rate != 0 &&
                  static_cast<uint64_t>(sums.count) * 1000u >= static_cast<uint64_t>(rate) * kMinSettledMs;
  return reading;
}

void offer_survey_iq(const uint8_t* iq, size_t bytes, uint32_t sample_rate_sps, uint32_t now_ms) {
  portENTER_CRITICAL(&g_power_mux);
  const bool open = power_armed && power_settle_at_ms != 0 && now_ms >= power_settle_at_ms;
  const uint32_t generation = power_generation;
  portEXIT_CRITICAL(&g_power_mux);
  if (!open) return;
  const uint32_t bw = active_bandwidth_hz.load(std::memory_order_relaxed);
  const power::Sums block = power::accumulate_cu8(iq, bytes, power::taps_for(sample_rate_sps, bw));
  portENTER_CRITICAL(&g_power_mux);
  if (power_armed && power_generation == generation && power::merge(power_sums, block)) power_rate_sps = sample_rate_sps;
  portEXIT_CRITICAL(&g_power_mux);
}

bool survey_active() { return scanning; }
uint8_t survey_progress() { return survey_results_count; }
uint8_t survey_span_count() {
  const uint16_t slots = std::max<uint16_t>(1, slot_count(current.region_index));
  return static_cast<uint8_t>(std::min<uint16_t>(14, slots));
}
uint8_t survey_result_count() { return survey_results_count; }
SurveyResult survey_result(uint8_t index) {
  return index < survey_results_count ? survey_results[index] : SurveyResult{};
}

bool self_check() {
  const int us = find_region("US");
  const int eu433 = find_region("EU_433");
  const int eu868 = find_region("EU_868");
  const int eu866 = find_region("EU_866");
  const int eun868 = find_region("EU_N_868");
  const int jp = find_region("JP");
  const int jp_arib = find_region("JP_ARIB");
  const int ph868 = find_region("PH_868");
  const int itu1_2m = find_region("ITU1_2M");
  const int itu1_70cm = find_region("ITU1_70CM");

  uint8_t arib_ch[4]{};
  const size_t arib_ch_n = jp_arib_unit_channels(jp_arib, 6, 250.0f, arib_ch, std::size(arib_ch));

  const bool channels_ok =
      region_count() == 34 && preset_count() == 16 && bandwidth_option_count() == 10 &&
      us == 0 && slot_count(us, 250.0f) == 104 && default_slot(us, 250.0f, "LongFast") == 20 &&
      frequency_hz(us, 20, 250.0f) == 906875000 &&
      slot_for_frequency(us, 906875000, 250.0f) == 20 &&
      slot_for_frequency(us, 906800000, 250.0f) == 0 &&
      default_slot(eu433, 250.0f, "LongFast") == 4 &&
      frequency_hz(eu433, 4, 250.0f) == 433875000 &&
      default_slot(eu868, 250.0f, "LongFast") == 1 &&
      frequency_hz(eu868, 1, 250.0f) == 869525000 &&
      eu866 >= 0 && slot_count(eu866, 125.0f) == 4 &&
      frequency_hz(eu866, 1, 125.0f) == 865700000 &&
      frequency_hz(eu866, 4, 125.0f) == 867500000 &&
      eun868 >= 0 && slot_count(eun868, 62.5f) == 3 &&
      default_slot(eun868, 62.5f, "NarrowSlow") == 1 &&
      frequency_hz(eun868, 1, 62.5f) == 869441650 &&
      // Legacy JP (official): LongFast 12 slots, default slot 12 = 923.375 MHz
      jp >= 0 && slot_count(jp, 250.0f) == 12 &&
      default_slot(jp, 250.0f, "LongFast") == 12 &&
      frequency_hz(jp, 12, 250.0f) == 923375000 &&
      // Proposed JP_ARIB (ARIB STD-T108): LongFast 7 slots (4+3), default slot 6 = 922.900 MHz (ch 35,36)
      jp_arib >= 0 && slot_count(jp_arib, 250.0f) == 7 &&
      slot_plan(jp_arib, 250.0f).lower_count == 4 &&
      default_slot(jp_arib, 250.0f, "LongFast") == 6 &&
      frequency_hz(jp_arib, 6, 250.0f) == 922900000 &&
      arib_ch_n == 2 && arib_ch[0] == 35 && arib_ch[1] == 36 &&
      // JP_ARIB ShortTurbo (500 kHz): 5 slots (3+2), default slot 1 = 920.800 MHz
      slot_count(jp_arib, 500.0f) == 5 && default_slot(jp_arib, 500.0f, "ShortTurbo") == 1 &&
      frequency_hz(jp_arib, 1, 500.0f) == 920800000 &&
      // JP_ARIB LiteSlow (125 kHz): 15 slots (9+6), default slot 11 = 922.600 MHz
      slot_count(jp_arib, 125.0f) == 15 && default_slot(jp_arib, 125.0f, "LiteSlow") == 11 &&
      frequency_hz(jp_arib, 11, 125.0f) == 922600000 &&
      // JP_ARIB NarrowSlow (62.5 kHz): 15 slots, default slot 2 = 920.800 MHz
      slot_count(jp_arib, 62.5f) == 15 && default_slot(jp_arib, 62.5f, "NarrowSlow") == 2 &&
      frequency_hz(jp_arib, 2, 62.5f) == 920800000 &&
      // Official Meshtastic uses round((1.4)/0.25) = 6 slots for PH_868
      ph868 >= 0 && slot_count(ph868, 250.0f) == 6 &&
      frequency_hz(ph868, 1, 250.0f) == 868125000 &&
      itu1_2m >= 0 && default_slot(itu1_2m, 15.6f, "TinyFast") == 26 &&
      frequency_hz(itu1_2m, 26, 15.6f) == 144510000 &&
      itu1_70cm >= 0 && default_slot(itu1_70cm, 62.5f, "NarrowSlow") == 37 &&
      frequency_hz(itu1_70cm, 37, 62.5f) == 433650000;
  if (!channels_ok) return false;

  // Verify PSK parsing & simple key expansion.
  PskMode pm = PskMode::none;
  uint8_t sid = 0, pkey[32]{}, plen = 0;
  if (!parse_psk_text("AQ==", &pm, &sid, pkey, &plen) || pm != PskMode::default_aq) return false;
  if (!parse_psk_text("Ag==", &pm, &sid, pkey, &plen) || pm != PskMode::simple || sid != 2) return false;
  if (!parse_psk_text("none", &pm, &sid, pkey, &plen) || pm != PskMode::none) return false;
  Selection s_simple{};
  s_simple.psk_mode = PskMode::simple;
  s_simple.simple_psk_id = 2;
  uint8_t resolved[32]{};
  size_t rlen = 0;
  bool try_def = false;
  resolve_psk(s_simple, resolved, &rlen, &try_def);
  if (rlen != 16 || resolved[15] != 0x02 || !try_def) return false;

  const uint8_t spans = survey_span_count();
  const uint16_t slots = std::max<uint16_t>(1, slot_count(current.region_index));
  const uint32_t first_hz = frequency_hz(current.region_index, 1);
  const uint16_t second_slot = spans <= 1
                                   ? 1
                                   : static_cast<uint16_t>(1u + (slots - 1u) / (spans - 1u));
  const uint32_t second_hz = frequency_hz(current.region_index, second_slot);
  start_survey(current.frequency_hz, 1000);
  const SurveyStep first = service_survey(1000, true, ChannelReading{false, -90.0f});
  const SurveyStep early = service_survey(1749, true, ChannelReading{true, -60.0f});
  const SurveyStep first_sample = service_survey(1750, true, ChannelReading{true, -60.0f});
  const SurveyStep second_sample = service_survey(2500, true, ChannelReading{true, -40.0f});
  const bool survey_ok = first.frequency_hz == first_hz && !first.sampled &&
                         early.frequency_hz == 0 && first_sample.sampled &&
                         first_sample.sampled_frequency_hz == first_hz &&
                         first_sample.frequency_hz == second_hz && second_sample.sampled &&
                         survey_progress() == 2 && survey_result_count() == 2 &&
                         survey_result(0).frequency_hz == second_hz &&
                         survey_result(0).level_dbfs == -40.0f &&
                         survey_result(1).frequency_hz == first_hz;
  bool unsettled_ok = true;
  if (spans >= 3) {
    const uint16_t third_slot = static_cast<uint16_t>(1u + 2u * (slots - 1u) / (spans - 1u));
    const uint32_t third_hz = frequency_hz(current.region_index, third_slot);
    const SurveyStep waiting = service_survey(4999, true, ChannelReading{false, -20.0f});
    const SurveyStep gave_up = service_survey(5000, true, ChannelReading{false, -20.0f});
    unsettled_ok = !waiting.sampled && gave_up.sampled && !gave_up.settled &&
                   gave_up.sampled_frequency_hz == third_hz && survey_result_count() == 3 &&
                   survey_result(0).frequency_hz == second_hz && survey_result(2).frequency_hz == third_hz &&
                   !survey_result(2).settled;
  }
  start_survey(current.frequency_hz, 3000);
  (void)cancel_survey();
  return survey_ok && unsettled_ok && survey_result_count() == 0;
}

}  // namespace orcsdr::lora_channel
