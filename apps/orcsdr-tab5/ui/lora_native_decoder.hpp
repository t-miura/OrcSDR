#pragma once

#include <cstddef>
#include <climits>
#include <cstdint>

namespace orcsdr::lora_native {

constexpr size_t kMaxPacketsPerCapture = 8;
constexpr size_t kPacketTextBytes = 112;
constexpr size_t kMaxChannelKeys = 8;

enum class LdroMode : uint8_t { auto_mode = 0, on = 1, off = 2 };

struct ChannelKey {
  uint8_t index = 0;   // Meshtastic channel slot 0..7
  uint8_t hash = 0;    // 8-bit xorHash(name) ^ xorHash(expanded_key)
  uint8_t key[32]{};
  uint8_t key_len = 0; // 0 = plaintext/NONE, 16 = AES-128, 32 = AES-256
};

struct Config {
  const uint8_t* authorized_psk = nullptr;
  size_t authorized_psk_bytes = 0;
  const ChannelKey* channel_keys = nullptr;
  size_t channel_key_count = 0;
  size_t candidate_samples = 0;
  bool trace = false;
  LdroMode ldro_mode = LdroMode::auto_mode;
  uint8_t preamble_length = 0;   // 0 = auto (accept 6..32+ symbols)
  uint8_t sync_word = 0;         // 0 = accept any; >0 = filter to matching LoRa sync word (e.g. 0x2B)
  int16_t dongle_ppm = 0;        // applied software tuner LO ppm (for exact ADC clock SFO compensation)
  bool try_default_psk = true;   // legacy fallback only when channel_keys == nullptr
};

struct Packet {
  uint32_t sender = 0;
  uint32_t destination = 0;
  uint32_t packet_id = 0;
  int32_t latitude_e7 = INT32_MAX;
  int32_t longitude_e7 = INT32_MAX;
  int32_t cfo_tenths_hz = 0;
  int16_t snr_tenths = INT16_MAX;
  int16_t signal_tenths = INT16_MAX;
  uint16_t port = 0;
  uint8_t hop_limit = 0;
  uint8_t hop_start = 0;
  uint8_t hops = UINT8_MAX;
  uint8_t channel_index = UINT8_MAX;  // 0..7 matched Meshtastic channel slot; UINT8_MAX = unmatched
  uint8_t channel_hash = 0;
  uint8_t coding_rate = 0;      // 1..4 (4/5..4/8)
  uint8_t sync_word = 0;        // decoded sync word (e.g. 0x2B, 0x12, 0x34)
  uint8_t battery_percent = UINT8_MAX;
  bool encrypted = false;
  bool ldro = false;
  char short_name[8]{};
  char long_name[32]{};
  char text[kPacketTextBytes]{};
};

struct PreprocessTracePoint {
  uint32_t output_index = 0;
  uint32_t source_index = 0;
  uint32_t source_remainder = 0;
  uint8_t raw[4]{};
  uint8_t filtered[4]{};
  uint8_t resampled[2]{};
  bool filtered_valid = false;
};

struct FftTracePoint {
  uint16_t symbol_index = 0;
  uint16_t best_bin = 0;
  uint16_t second_bin = 0;
  float best_magnitude = 0;
  float second_magnitude = 0;
  float neighbors[5]{};
};

struct SymbolAlternateTracePoint {
  uint16_t symbol_index = 0;
  uint16_t alternate_symbol = 0;
  uint16_t ratio_milli = 0;
};

struct SymbolAlternateMetric {
  uint16_t symbol_index = 0;
  uint16_t alternate_symbol = 0;
  uint16_t ratio_milli = 0;
  float primary_magnitude = 0;
  float alternate_magnitude = 0;
};

struct Stats {
  bool workspace_failed = false;
  uint32_t captures = 0;
  uint32_t preambles = 0;
  uint32_t header_failures = 0;
  uint32_t crc_ok = 0;
  uint32_t crc_failures = 0;
  uint32_t encrypted = 0;
  uint32_t candidate_millis = 0;
  uint32_t decode_millis = 0;
  uint32_t preparation_millis = 0;
  int8_t align_shift = 0;     // sample shift from the header alignment that passed the CRC
  uint32_t filter_millis = 0;
  uint32_t resample_millis = 0;
  uint32_t preamble_search_millis = 0;
  uint32_t sync_cfo_millis = 0;
  uint32_t timing_header_millis = 0;
  uint32_t payload_symbols_millis = 0;
  uint32_t payload_decode_millis = 0;
  uint32_t payload_fec_millis = 0;
  uint32_t crc_millis = 0;
  uint32_t mesh_millis = 0;
  uint32_t fft_calls = 0;
  uint32_t preamble_windows = 0;
  uint32_t timing_offsets = 0;
  uint32_t cfo_hypotheses = 0;
  uint32_t clock_hypotheses = 0;
  uint32_t header_candidates = 0;
  uint32_t payload_candidates = 0;
  uint32_t symbols_processed = 0;
  uint32_t candidate_passes = 0;
  uint32_t full_capture_passes = 0;
  uint32_t full_fallbacks = 0;
  uint32_t cfo_retry_passes = 0;
  uint32_t recovery_attempted = 0;
  uint32_t recovery_symbols_considered = 0;
  uint32_t recovery_candidates_tested = 0;
  uint32_t recovery_success = 0;
  bool recovery_exhausted = false;
  uint16_t trace_symbols[128]{};
  uint16_t trace_symbol_count = 0;
  uint32_t trace_data_start = 0;
  int8_t trace_timing_adjustment = 0;
  uint16_t trace_preamble_peak = 0;
  uint32_t trace_preprocess_fnv1a = 0;
  PreprocessTracePoint trace_preprocess[8]{};
  uint8_t trace_preprocess_count = 0;
  FftTracePoint trace_fft[5]{};
  uint8_t trace_fft_count = 0;
  SymbolAlternateTracePoint trace_alternates[128]{};
  uint8_t trace_alternate_count = 0;
  const SymbolAlternateMetric* trace_alternate_metrics = nullptr;
  bool candidate_accepted = false;
  bool candidate_rejected = false;
  bool candidate_truncated = false;
  int32_t raw_cfo_tenths_hz = 0;
  int32_t cfo_tenths_hz = 0;
  int16_t clock_skew_ppm = 0;
  bool truncated = false;
  bool ready = false;
};

bool auto_ldro_for(uint8_t spreading_factor, uint32_t bandwidth_hz);

// Allocates fixed decoder scratch space once. Call before starting RTL streaming.
bool initialize();
void set_search_padding(size_t padding);  // 1 = fast search, 4 = legacy 4x search
size_t search_padding();
void set_timing_bias(int samples);  // diagnostic: shift the header timing search centre
int timing_bias();
size_t psram_bytes();
size_t fft_table_bytes();
size_t recovery_workspace_bytes();
size_t task_workspace_bytes();
bool fft_table_in_psram();
bool recovery_workspace_in_psram();
bool task_workspace_in_psram();
// Release only after the application's capture/decoder ownership guards confirm
// the buffers are idle. Immutable replay may retain a temporary workspace.
size_t capture_workspace_bytes();
void release_capture_workspace();
Packet* task_packets();
Stats* task_stats();

// Decodes an immutable CU8 capture. This function is intentionally task-only:
// it may take milliseconds and must never run from the RTL IQ callback.
size_t decode_capture(const uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                      uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t frequency_hz,
                      const Config& config, Packet* packets, size_t packet_capacity,
                      Stats* stats);

// Consumes an exclusively owned automatic capture. Preprocessing writes only
// behind consumed input and needs no additional capture-sized allocation.
// Raw diagnostic replay/export must use decode_capture instead.
size_t decode_capture_in_place(uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                               uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t frequency_hz,
                               const Config& config, Packet* packets, size_t packet_capacity, Stats* stats);

bool self_check();

}  // namespace orcsdr::lora_native
