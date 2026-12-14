#pragma once

#include <cstddef>
#include <cstdint>

namespace orcsdr {
class NvsStore;
}

namespace orcsdr::lora_channel {

constexpr uint32_t kLongFastBandwidthHz = 250000;

enum class Preset : uint8_t {
  long_fast = 0,
  long_slow,
  long_moderate,
  medium_slow,
  medium_fast,
  short_slow,
  short_fast,
  short_turbo,
  long_turbo,
  medium_turbo,
  lite_fast,
  lite_slow,
  narrow_fast,
  narrow_slow,
  tiny_fast,
  tiny_slow,
  count
};

struct PresetInfo {
  Preset id;
  const char* enum_name;     // e.g. "LONG_FAST"
  const char* display_name;  // exact Meshtastic DisplayFormatters name used in djb2 hash
  uint32_t bandwidth_hz;     // exact Semtech/DSP bandwidth in Hz
  float bw_khz;              // exact float32 kHz used by Meshtastic RegionInfo::getSlotPlan
  uint8_t sf;                // 7..12
  uint8_t cr;                // coding rate denominator 5..8 (4/5..4/8)
};

struct BandwidthOption {
  uint16_t code;             // Meshtastic LoRa bwCode (8, 10, 16, 21, 31, 42, 62, 125, 250, 500)
  uint32_t bandwidth_hz;     // exact Semtech/DSP bandwidth in Hz
  float bw_khz;              // exact float32 kHz used by getSlotPlan
  const char* label;         // e.g. "62.5 kHz", "250 kHz"
};

struct Region {
  const char* code;
  uint32_t start_hz;
  uint32_t end_hz;
  float freq_start_mhz;
  float freq_end_mhz;
  float spacing_mhz;
  float padding_mhz;
  float unit_channel_mhz;
  float band_split_mhz;
  Preset default_preset;
  uint16_t override_slot;
  const char* note;          // short UI hint (e.g. "Legacy", "ARIB T108")
};

struct SlotPlan {
  float width_mhz = 0.0f;
  uint16_t count = 0;
  float first_center_mhz = 0.0f;
  uint16_t lower_count = 0;
  float upper_first_center_mhz = 0.0f;
  uint8_t num_units = 0;     // bonded unit channels when unit_channel_mhz > 0
  double width_d = 0.0;
  double first_center_d = 0.0;
  double upper_first_center_d = 0.0;
};

enum class PskMode : uint8_t {
  default_aq = 0,  // AQ== (Meshtastic default 16-byte PSK)
  none = 1,        // unencrypted only
  simple = 2,      // Meshtastic 1-byte simple key 2..255
  custom = 3,      // custom 16-byte or 32-byte key
};

struct Selection {
  uint8_t region_index = 0;
  bool use_preset = true;
  Preset preset = Preset::long_fast;
  uint8_t bw_option_index = 8;        // 8 = 250 kHz
  uint32_t bandwidth_hz = 250000;
  float bw_khz = 250.0f;
  uint8_t sf = 11;
  uint8_t cr = 5;                     // 5..8 (4/5..4/8)
  uint16_t slot = 20;
  uint32_t override_frequency_hz = 0; // 0 = slot plan, >0 = verbatim MHz override
  int32_t frequency_offset_hz = 0;    // added to slot or override frequency
  uint32_t frequency_hz = 906875000;
  uint8_t ldro_mode = 0;              // 0 = Auto, 1 = On, 2 = Off (matches lora_native::LdroMode)
  uint8_t preamble_length = 0;        // 0 = Auto, or 8, 12, 16, 32
  uint8_t sync_word = 0;              // 0 = Any, or 0x2B, 0x12, 0x34, etc.
  char channel_name[16]{};            // empty = preset display name (or "Custom" when manual)
  PskMode psk_mode = PskMode::default_aq;
  uint8_t simple_psk_id = 1;          // 1 = AQ==, 2..255 = simple key
  uint8_t custom_psk[32]{};
  uint8_t custom_psk_len = 0;         // 0, 16, or 32
  int16_t dongle_ppm = 0;             // -200..+200 ppm persisted local RTL-SDR calibration
  bool persisted = false;
};

struct SurveyStep {
  uint32_t frequency_hz = 0;
  uint32_t sampled_frequency_hz = 0;
  float sampled_level_dbfs = -120.0f;
  uint8_t span = 0;
  bool sampled = false;
  bool settled = false;   // the level is from IQ taken after the retune settled; false: no settled IQ arrived in time
  bool restore = false;
};

// The channel's band-limited level for the span being sampled (see lora_channel_power.hpp).
struct ChannelReading {
  bool ready = false;     // enough settled IQ has arrived for this span
  float dbfs = -120.0f;
};

struct SurveyResult {
  uint32_t frequency_hz = 0;
  float level_dbfs = -120.0f;
  bool settled = true;    // false: the span gave up waiting for settled IQ; it ranks after every settled span
};

size_t region_count();
const Region& region(size_t index);
int find_region(const char* code);

size_t preset_count();
const PresetInfo& preset_info(Preset preset);
const PresetInfo& preset_info(size_t index);
int find_preset(const char* name);

size_t bandwidth_option_count();
const BandwidthOption& bandwidth_option(size_t index);
int find_bandwidth_option_hz(uint32_t bandwidth_hz);
int find_bandwidth_option_code(uint16_t code);

uint32_t djb2_hash(const char* text);
const char* effective_channel_name(const Selection& sel);

// Explicit multi-BW Meshtastic slot math (exact mirror of MeshRadio.h RegionInfo::getSlotPlan).
SlotPlan slot_plan(size_t region_index, float bw_khz);
uint16_t slot_count(size_t region_index, float bw_khz);
uint16_t default_slot(size_t region_index, float bw_khz, const char* channel_name);
uint32_t frequency_hz(size_t region_index, uint16_t slot, float bw_khz);
uint16_t slot_for_frequency(size_t region_index, uint32_t frequency_hz, float bw_khz);

// For JP_ARIB (unit_channel_mhz == 0.2f), returns bonded ARIB STD-T108 unit channel numbers (24..38).
size_t jp_arib_unit_channels(size_t region_index, uint16_t slot, float bw_khz,
                             uint8_t* out_channels, size_t capacity);

// Backwards-compatible overloads using the currently active BW & channel name.
uint16_t slot_count(size_t region_index);
uint16_t default_slot(size_t region_index);
uint32_t frequency_hz(size_t region_index, uint16_t slot);
uint16_t slot_for_frequency(size_t region_index, uint32_t frequency_hz);

// Resolves effective AES key (0, 16, or 32 bytes) and whether default AQ== fallback is allowed.
void resolve_psk(const Selection& sel, uint8_t out_key[32], size_t* out_len, bool* out_try_default);
// Parses "none", "default", "AQ==", "simple:N", Base64 (1/16/32B), or Hex (32/64 chars).
bool parse_psk_text(const char* text, PskMode* out_mode, uint8_t* out_simple_id,
                    uint8_t out_key[32], uint8_t* out_len);
void format_psk_summary(const Selection& sel, char* out, size_t out_size);

const Selection& selection();
void load(NvsStore& store);
bool save(NvsStore& store);
bool adopt(const char* region_code, uint32_t frequency_hz);
bool choose(size_t region_index, uint16_t slot, NvsStore& store);
bool set_preset(Preset preset, uint16_t slot, NvsStore& store);
bool set_use_preset(bool use_preset, NvsStore& store);
bool set_manual_bandwidth(size_t bw_option_index, NvsStore& store);
bool set_manual_sf(uint8_t sf, NvsStore& store);
bool set_manual_cr(uint8_t cr, NvsStore& store);
bool set_override_frequency(uint32_t freq_hz, NvsStore& store);
bool set_frequency_offset(int32_t offset_hz, NvsStore& store);
bool set_ldro_mode(uint8_t ldro_mode, NvsStore& store);
bool set_preamble_length(uint8_t preamble_length, NvsStore& store);
bool set_sync_word(uint8_t sync_word, NvsStore& store);
bool set_channel_name(const char* name, NvsStore& store);
bool set_psk_simple(PskMode mode, uint8_t simple_id, NvsStore& store);
bool set_psk_custom(const uint8_t* key, size_t len, NvsStore& store);
bool set_dongle_ppm(int16_t ppm, NvsStore& store);

void start_survey(uint32_t restore_frequency_hz, uint32_t now_ms);
uint32_t cancel_survey();
// Receiver task. `reading` is survey_channel_reading() for the current span; the span is retained only once it is ready.
SurveyStep service_survey(uint32_t now_ms, bool receiver_is_lora, ChannelReading reading);
// Receiver task, after esp_rtl_sdr_retune_hz() returned ESP_OK (the call waits out the driver's drain, so now_ms is after the
// retune). Starts the settle window of the span being measured. Ignored unless a span is armed and not yet settled.
void note_survey_tuned(uint32_t now_ms);
// Receiver task: the channel reading for the span being sampled. ready is false until enough IQ from the settled window has arrived.
ChannelReading survey_channel_reading(uint32_t now_ms);
// DSP task, once per IQ block: adds the block to the current span's channel sums while the span's window is open. Cheap when no
// survey is waiting for a sample.
void offer_survey_iq(const uint8_t* iq, size_t bytes, uint32_t sample_rate_sps, uint32_t now_ms);
bool survey_active();
uint8_t survey_progress();
uint8_t survey_span_count();
uint8_t survey_result_count();
SurveyResult survey_result(uint8_t index);

bool self_check();

}  // namespace orcsdr::lora_channel
