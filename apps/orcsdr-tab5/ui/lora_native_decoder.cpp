#include "lora_native_decoder.hpp"

#include "rf_analysis.hpp"

#include <dsps_fft2r.h>
#include <esp_heap_caps.h>
#include <esp_memory_utils.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mbedtls/aes.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <iterator>
#include <numeric>

namespace orcsdr::lora_native {
namespace {

bool candidate_is_conclusive(size_t found, const Stats& stats) {
  return found != 0 || stats.crc_ok != 0 ||
         (!stats.truncated && (stats.preambles != 0 || stats.header_failures != 0));
}

void merge_profile(Stats* destination, const Stats& source) {
  if (destination == nullptr) return;
#define ADD_PROFILE(field) destination->field += source.field
  ADD_PROFILE(preparation_millis);
  ADD_PROFILE(filter_millis);
  ADD_PROFILE(resample_millis);
  ADD_PROFILE(preamble_search_millis);
  ADD_PROFILE(sync_cfo_millis);
  ADD_PROFILE(timing_header_millis);
  ADD_PROFILE(payload_symbols_millis);
  ADD_PROFILE(payload_decode_millis);
  ADD_PROFILE(payload_fec_millis);
  ADD_PROFILE(crc_millis);
  ADD_PROFILE(mesh_millis);
  ADD_PROFILE(fft_calls);
  ADD_PROFILE(preamble_windows);
  ADD_PROFILE(timing_offsets);
  ADD_PROFILE(cfo_hypotheses);
  ADD_PROFILE(clock_hypotheses);
  ADD_PROFILE(header_candidates);
  ADD_PROFILE(payload_candidates);
  ADD_PROFILE(symbols_processed);
  ADD_PROFILE(candidate_passes);
  ADD_PROFILE(full_capture_passes);
  ADD_PROFILE(full_fallbacks);
  ADD_PROFILE(cfo_retry_passes);
  ADD_PROFILE(recovery_attempted);
  ADD_PROFILE(recovery_symbols_considered);
  ADD_PROFILE(recovery_candidates_tested);
  ADD_PROFILE(recovery_success);
#undef ADD_PROFILE
  destination->candidate_accepted |= source.candidate_accepted;
  destination->candidate_rejected |= source.candidate_rejected;
  destination->candidate_truncated |= source.candidate_truncated;
  destination->recovery_exhausted |= source.recovery_exhausted;
  destination->workspace_failed |= source.workspace_failed;
}

constexpr uint32_t kMinBandwidthHz = 7000;
constexpr uint32_t kMaxBandwidthHz = 500000;
constexpr uint8_t kMinSf = 7;
constexpr uint8_t kMaxSf = 12;
constexpr size_t kFftPadding = 4;
// The preamble search only needs a peak bin that stays constant from window to
// window, so it runs a 1x FFT (1/4 the data of the padded one the sync, header and
// payload stages use for fractional-bin accuracy).
constexpr size_t kSearchPadding = 1;
constexpr size_t kMaxFft = (1u << (kMaxSf + 1u)) * kFftPadding;
constexpr int kTimingSearchSamples = 4;
constexpr int16_t kPayloadClockPpm[] = {0, -25, 25, -50, 50, -100, 100};
constexpr float kPreamblePeakRatio = 2.7f;
constexpr float kSfdPeakRatio = 2.4f;
constexpr size_t kMaxSfdSearchSymbols = 48;

struct BiquadSection {
  float b0 = 1.0f;
  float b1 = 0.0f;
  float b2 = 0.0f;
  float a1 = 0.0f;
  float a2 = 0.0f;
};

// 4th-order Butterworth lowpass (two cascaded biquads via bilinear transform).
// Returns false when cutoff is close to Nyquist and filtering should be bypassed.
bool design_butterworth_4th(uint32_t sample_rate, float cutoff_hz, BiquadSection sections[2]) {
  if (sample_rate == 0 || cutoff_hz <= 0.0f) return false;
  const float nyquist = 0.5f * static_cast<float>(sample_rate);
  if (cutoff_hz >= 0.45f * static_cast<float>(sample_rate)) return false;
  constexpr float kPi = 3.14159265358979323846f;
  constexpr float kQ[2] = {0.5411961001f, 1.3065629649f};
  const float clamped_cutoff = std::min(cutoff_hz, 0.90f * nyquist);
  const float k = tanf(kPi * clamped_cutoff / static_cast<float>(sample_rate));
  const float k2 = k * k;
  for (size_t i = 0; i < 2; ++i) {
    const float norm = 1.0f / (1.0f + k / kQ[i] + k2);
    sections[i].b0 = k2 * norm;
    sections[i].b1 = 2.0f * sections[i].b0;
    sections[i].b2 = sections[i].b0;
    sections[i].a1 = 2.0f * (k2 - 1.0f) * norm;
    sections[i].a2 = (1.0f - k / kQ[i] + k2) * norm;
  }
  return true;
}

constexpr size_t kMaxBytes = 257;
constexpr size_t kMaxNibbles = kMaxBytes * 2;
constexpr size_t kMaxSymbols = 864;
constexpr size_t kRecoveryAlternateCapacity = kMaxSymbols;
constexpr uint32_t kMaxWeakRecoveryCandidates = 1;
constexpr uint8_t kDefaultPsk[] = {
    0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59,
    0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01,
};

struct TaskWorkspace {
  Packet packets[kMaxPacketsPerCapture]{};
  Stats stats{};
};

struct Scratch {
  TaskWorkspace* task = nullptr;
  float* fft = nullptr;
  float* downchirp = nullptr;
  float* twiddle = nullptr;
  float* twiddle_coarse = nullptr;
  size_t coarse_fft_size = 0;
  uint8_t* resampled = nullptr;
  size_t resampled_capacity = 0;
  uint8_t sf = 0;
  size_t symbol_samples = 0;
  size_t fft_size = 0;
  uint16_t* symbols = nullptr;
  uint16_t* gray = nullptr;
  SymbolAlternateMetric* recovery_alternates = nullptr;
  SymbolAlternateMetric* trace_alternate_metrics = nullptr;
};

Scratch g_scratch{};

using ScratchAllocator = void* (*)(size_t, uint32_t);
bool allocate_fixed_scratch(Scratch* scratch, ScratchAllocator allocator);

uint32_t g_failed_allocation_calls = 0;
uint32_t g_failed_allocation_caps = 0;

void* fail_scratch_allocation(size_t, uint32_t caps) {
  ++g_failed_allocation_calls;
  g_failed_allocation_caps = caps;
  return nullptr;
}

bool recovery_budget_available(uint32_t candidates_tested) {
  return candidates_tested < kMaxWeakRecoveryCandidates;
}

void free_fixed_scratch(Scratch* scratch) {
  if (scratch == nullptr) return;
  heap_caps_free(scratch->task);
  heap_caps_free(scratch->fft);
  heap_caps_free(scratch->downchirp);
  heap_caps_free(scratch->twiddle);
  heap_caps_free(scratch->twiddle_coarse);
  heap_caps_free(scratch->symbols);
  heap_caps_free(scratch->gray);
  heap_caps_free(scratch->recovery_alternates);
  heap_caps_free(scratch->trace_alternate_metrics);
  scratch->task = nullptr;
  scratch->fft = nullptr;
  scratch->downchirp = nullptr;
  scratch->twiddle = nullptr;
  scratch->twiddle_coarse = nullptr;
  scratch->symbols = nullptr;
  scratch->gray = nullptr;
  scratch->recovery_alternates = nullptr;
  scratch->trace_alternate_metrics = nullptr;
}

bool allocate_fixed_scratch(Scratch* scratch, ScratchAllocator allocator) {
  if (scratch == nullptr || allocator == nullptr) return false;
  free_fixed_scratch(scratch);
  constexpr uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  scratch->task = static_cast<TaskWorkspace*>(allocator(sizeof(TaskWorkspace), caps));
  if (scratch->task == nullptr) return false;
  scratch->fft = static_cast<float*>(allocator(sizeof(float) * kMaxFft * 2, caps));
  if (scratch->fft == nullptr) {
    free_fixed_scratch(scratch);
    return false;
  }
  scratch->downchirp = static_cast<float*>(allocator(sizeof(float) * kMaxFft * 2, caps));
  if (scratch->downchirp == nullptr) {
    free_fixed_scratch(scratch);
    return false;
  }
  scratch->twiddle = static_cast<float*>(allocator(sizeof(float) * kMaxFft, caps));
  if (scratch->twiddle == nullptr) {
    free_fixed_scratch(scratch);
    return false;
  }
  scratch->twiddle_coarse = static_cast<float*>(
      allocator(sizeof(float) * (kMaxFft / kFftPadding) * kSearchPadding, caps));
  if (scratch->twiddle_coarse == nullptr) {
    free_fixed_scratch(scratch);
    return false;
  }
  scratch->symbols = static_cast<uint16_t*>(allocator(sizeof(uint16_t) * kMaxSymbols, caps));
  scratch->gray = static_cast<uint16_t*>(allocator(sizeof(uint16_t) * kMaxSymbols, caps));
  scratch->recovery_alternates = static_cast<SymbolAlternateMetric*>(allocator(
      sizeof(SymbolAlternateMetric) * kRecoveryAlternateCapacity, caps));
  scratch->trace_alternate_metrics = static_cast<SymbolAlternateMetric*>(allocator(
      sizeof(SymbolAlternateMetric) * 128, caps));
  if (scratch->symbols == nullptr || scratch->gray == nullptr ||
      scratch->recovery_alternates == nullptr || scratch->trace_alternate_metrics == nullptr ||
      !esp_ptr_external_ram(scratch->task) ||
      !esp_ptr_external_ram(scratch->fft) ||
      !esp_ptr_external_ram(scratch->downchirp) || !esp_ptr_external_ram(scratch->twiddle) ||
      !esp_ptr_external_ram(scratch->symbols) || !esp_ptr_external_ram(scratch->gray) ||
      !esp_ptr_external_ram(scratch->recovery_alternates) ||
      !esp_ptr_external_ram(scratch->trace_alternate_metrics)) {
    free_fixed_scratch(scratch);
    return false;
  }
  return true;
}

size_t allocated_bytes(const void* allocation) {
  return allocation == nullptr ? 0 : heap_caps_get_allocated_size(const_cast<void*>(allocation));
}

uint32_t now_millis() {
  return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

void copy_literal(char* output, size_t output_size, const char* text) {
  if (output == nullptr || output_size == 0) return;
  std::strncpy(output, text, output_size - 1);
  output[output_size - 1] = '\0';
}

uint32_t read_le32(const uint8_t* value) {
  return static_cast<uint32_t>(value[0]) |
         (static_cast<uint32_t>(value[1]) << 8) |
         (static_cast<uint32_t>(value[2]) << 16) |
         (static_cast<uint32_t>(value[3]) << 24);
}

void write_le32(uint8_t* value, uint32_t input) {
  value[0] = static_cast<uint8_t>(input);
  value[1] = static_cast<uint8_t>(input >> 8);
  value[2] = static_cast<uint8_t>(input >> 16);
  value[3] = static_cast<uint8_t>(input >> 24);
}

uint8_t parity(uint16_t value) {
  value ^= value >> 8;
  value ^= value >> 4;
  value ^= value >> 2;
  value ^= value >> 1;
  return static_cast<uint8_t>(value & 1u);
}

bool read_varint(const uint8_t* data, size_t size, size_t* offset, uint64_t* value) {
  if (data == nullptr || offset == nullptr || value == nullptr) return false;
  uint64_t result = 0;
  for (uint8_t shift = 0; shift < 64 && *offset < size; shift += 7) {
    const uint8_t byte = data[(*offset)++];
    result |= static_cast<uint64_t>(byte & 0x7fu) << shift;
    if ((byte & 0x80u) == 0) {
      *value = result;
      return true;
    }
  }
  return false;
}

bool skip_field(const uint8_t* data, size_t size, size_t* offset, uint8_t wire) {
  uint64_t length = 0;
  switch (wire) {
    case 0: return read_varint(data, size, offset, &length);
    case 1:
      if (*offset + 8 > size) return false;
      *offset += 8;
      return true;
    case 2:
      if (!read_varint(data, size, offset, &length) || length > size - *offset) return false;
      *offset += static_cast<size_t>(length);
      return true;
    case 5:
      if (*offset + 4 > size) return false;
      *offset += 4;
      return true;
    default: return false;
  }
}

void copy_text(char* output, size_t output_size, const uint8_t* input, size_t input_size) {
  if (output == nullptr || output_size == 0) return;
  size_t count = std::min(input_size, output_size - 1);
  for (size_t i = 0; i < count; ++i) {
    const uint8_t value = input[i];
    output[i] = value >= 0x20 && value != 0x7f ? static_cast<char>(value) : ' ';
  }
  // Avoid splitting a multibyte UTF-8 sequence when truncated at output_size - 1.
  if (input_size > count && count > 0) {
    while (count > 0 && (static_cast<uint8_t>(output[count - 1]) & 0xC0u) == 0x80u) {
      size_t start = count - 1;
      while (start > 0 && (static_cast<uint8_t>(output[start]) & 0xC0u) == 0x80u) --start;
      const uint8_t lead = static_cast<uint8_t>(output[start]);
      size_t expected = 1;
      if ((lead & 0xE0u) == 0xC0u) expected = 2;
      else if ((lead & 0xF0u) == 0xE0u) expected = 3;
      else if ((lead & 0xF8u) == 0xF0u) expected = 4;
      if (count - start < expected) count = start;
      else break;
    }
    if (count > 0 && static_cast<uint8_t>(output[count - 1]) >= 0xC0u) --count;
  }
  output[count] = '\0';
}

bool parse_data(const uint8_t* data, size_t size, uint16_t* port, const uint8_t** payload,
                size_t* payload_size) {
  if (port == nullptr || payload == nullptr || payload_size == nullptr) return false;
  bool have_port = false;
  bool have_payload = false;
  size_t offset = 0;
  while (offset < size) {
    uint64_t tag = 0;
    if (!read_varint(data, size, &offset, &tag)) return false;
    const uint32_t field = static_cast<uint32_t>(tag >> 3);
    const uint8_t wire = static_cast<uint8_t>(tag & 7u);
    if (field == 1 && wire == 0) {
      uint64_t value = 0;
      if (!read_varint(data, size, &offset, &value) || value > 511) return false;
      *port = static_cast<uint16_t>(value);
      have_port = true;
    } else if (field == 2 && wire == 2) {
      uint64_t length = 0;
      if (!read_varint(data, size, &offset, &length) || length > size - offset) return false;
      *payload = data + offset;
      *payload_size = static_cast<size_t>(length);
      offset += *payload_size;
      have_payload = true;
    } else if (!skip_field(data, size, &offset, wire)) {
      return false;
    }
  }
  return have_port && have_payload;
}

bool decrypt_ctr(const uint8_t* encrypted, size_t encrypted_size, const uint8_t* key,
                 size_t key_size, uint32_t sender, uint32_t packet_id, uint8_t* output) {
  if (encrypted == nullptr || output == nullptr || key == nullptr ||
      (key_size != 16 && key_size != 32)) return false;
  uint8_t nonce[16]{};
  write_le32(nonce, packet_id);
  write_le32(nonce + 8, sender);
  uint8_t stream_block[16]{};
  size_t nonce_offset = 0;
  mbedtls_aes_context aes;
  mbedtls_aes_init(&aes);
  const int result = mbedtls_aes_setkey_enc(&aes, key, static_cast<unsigned>(key_size * 8)) == 0
                         ? mbedtls_aes_crypt_ctr(&aes, encrypted_size, &nonce_offset, nonce,
                                                 stream_block, encrypted, output)
                         : -1;
  mbedtls_aes_free(&aes);
  return result == 0;
}

bool parse_position(const uint8_t* data, size_t size, int32_t* latitude, int32_t* longitude) {
  if (latitude == nullptr || longitude == nullptr) return false;
  int32_t lat = 0;
  int32_t lon = 0;
  bool have_lat = false;
  bool have_lon = false;
  size_t offset = 0;
  while (offset < size) {
    uint64_t tag = 0;
    if (!read_varint(data, size, &offset, &tag)) return false;
    const uint32_t field = static_cast<uint32_t>(tag >> 3);
    const uint8_t wire = static_cast<uint8_t>(tag & 7u);
    if ((field == 1 || field == 2) && wire == 5) {
      if (offset + 4 > size) return false;
      const int32_t value = static_cast<int32_t>(read_le32(data + offset));
      offset += 4;
      if (field == 1) {
        lat = value;
        have_lat = true;
      } else {
        lon = value;
        have_lon = true;
      }
    } else if (!skip_field(data, size, &offset, wire)) {
      return false;
    }
  }
  if (!have_lat || !have_lon || (lat == 0 && lon == 0)) return false;
  *latitude = lat;
  *longitude = lon;
  return true;
}

void summarize_telemetry(const uint8_t* data, size_t size, char* output, size_t output_size,
                         uint8_t* battery_out = nullptr) {
  int battery = -1;
  float voltage = -1.0f;
  size_t offset = 0;
  while (offset < size) {
    uint64_t tag = 0;
    if (!read_varint(data, size, &offset, &tag)) break;
    const uint8_t wire = static_cast<uint8_t>(tag & 7u);
    if (wire != 2) {
      if (!skip_field(data, size, &offset, wire)) break;
      continue;
    }
    uint64_t length = 0;
    if (!read_varint(data, size, &offset, &length) || length > size - offset) break;
    const uint8_t* nested = data + offset;
    const size_t nested_size = static_cast<size_t>(length);
    offset += nested_size;
    size_t nested_offset = 0;
    while (nested_offset < nested_size) {
      uint64_t nested_tag = 0;
      if (!read_varint(nested, nested_size, &nested_offset, &nested_tag)) break;
      const uint32_t field = static_cast<uint32_t>(nested_tag >> 3);
      const uint8_t nested_wire = static_cast<uint8_t>(nested_tag & 7u);
      if (field == 1 && nested_wire == 0) {
        uint64_t value = 0;
        if (!read_varint(nested, nested_size, &nested_offset, &value)) break;
        battery = value <= 100 ? static_cast<int>(value) : -1;
      } else if (field == 2 && nested_wire == 5 && nested_offset + 4 <= nested_size) {
        const uint32_t bits = read_le32(nested + nested_offset);
        std::memcpy(&voltage, &bits, sizeof(voltage));
        nested_offset += 4;
      } else if (!skip_field(nested, nested_size, &nested_offset, nested_wire)) {
        break;
      }
    }
  }
  if (battery_out != nullptr && battery >= 0 && battery <= 100)
    *battery_out = static_cast<uint8_t>(battery);
  if (battery >= 0 && voltage > 0.0f) {
    snprintf(output, output_size, "Battery %d%%  %.2fV", battery, static_cast<double>(voltage));
  } else if (battery >= 0) {
    snprintf(output, output_size, "Battery %d%%", battery);
  } else if (voltage > 0.0f) {
    snprintf(output, output_size, "Voltage %.2fV", static_cast<double>(voltage));
  } else {
    copy_literal(output, output_size, "TELEMETRY");
  }
}

void parse_node_info(const uint8_t* data, size_t size, Packet* packet) {
  size_t offset = 0;
  while (offset < size) {
    uint64_t tag = 0;
    if (!read_varint(data, size, &offset, &tag)) return;
    const uint32_t field = static_cast<uint32_t>(tag >> 3);
    const uint8_t wire = static_cast<uint8_t>(tag & 7u);
    if ((field == 2 || field == 3) && wire == 2) {
      uint64_t length = 0;
      if (!read_varint(data, size, &offset, &length) || length > size - offset) return;
      char* output = field == 2 ? packet->long_name : packet->short_name;
      const size_t output_size = field == 2 ? sizeof(packet->long_name)
                                             : sizeof(packet->short_name);
      copy_text(output, output_size, data + offset, static_cast<size_t>(length));
      offset += static_cast<size_t>(length);
    } else if (!skip_field(data, size, &offset, wire)) {
      return;
    }
  }
}

void summarize_packet(uint16_t port, const uint8_t* payload, size_t payload_size,
                      Packet* packet) {
  if (packet == nullptr) return;
  if (port == 1 || port == 7) {
    copy_text(packet->text, sizeof(packet->text), payload, payload_size);
  } else if (port == 3) {
    if (parse_position(payload, payload_size, &packet->latitude_e7, &packet->longitude_e7)) {
      snprintf(packet->text, sizeof(packet->text), "GPS %.5f, %.5f",
               packet->latitude_e7 / 10000000.0, packet->longitude_e7 / 10000000.0);
    } else {
      copy_literal(packet->text, sizeof(packet->text), "POSITION");
    }
  } else if (port == 67) {
    summarize_telemetry(payload, payload_size, packet->text, sizeof(packet->text),
                        &packet->battery_percent);
  } else if (port == 4) {
    parse_node_info(payload, payload_size, packet);
    copy_literal(packet->text, sizeof(packet->text), "NODEINFO");
  } else if (port == 5) {
    copy_literal(packet->text, sizeof(packet->text), "ROUTING");
  } else {
    snprintf(packet->text, sizeof(packet->text), "PORT %u", static_cast<unsigned>(port));
  }
}

uint16_t rotate_left(uint16_t value, uint8_t amount, uint8_t width) {
  if (amount == 0) return value;
  const uint16_t mask = static_cast<uint16_t>((1u << width) - 1u);
  return static_cast<uint16_t>(((value << amount) & mask) | (value >> (width - amount)));
}

size_t deinterleave(const uint16_t* symbols, size_t symbol_count, uint8_t ppm,
                    uint16_t* codewords, size_t capacity) {
  if (symbols == nullptr || codewords == nullptr || ppm > capacity || ppm == 0) return 0;
  for (uint8_t column = 0; column < ppm; ++column) {
    uint16_t value = 0;
    for (size_t row = 0; row < symbol_count; ++row) {
      if (rotate_left(symbols[row], static_cast<uint8_t>(row % ppm), ppm) & (1u << column))
        value |= static_cast<uint16_t>(1u << row);
    }
    codewords[column] = value;
  }
  return ppm;
}

uint8_t hamming_decode(uint16_t codeword, uint8_t redundant_bits) {
  if (redundant_bits == 7 || redundant_bits == 8) {
    const uint8_t p2 = parity(codeword & 0b01001011);
    const uint8_t p3 = parity(codeword & 0b00010111);
    const uint8_t p5 = parity(codeword & 0b00101110);
    switch (static_cast<uint8_t>((p2 << 2) | (p3 << 1) | p5)) {
      case 3: codeword ^= 4; break;
      case 5: codeword ^= 8; break;
      case 6: codeword ^= 1; break;
      case 7: codeword ^= 2; break;
      default: break;
    }
  }
  return static_cast<uint8_t>(codeword & 0x0fu);
}

uint16_t gray_code(uint16_t symbol, size_t index, uint8_t sf, bool ldro) {
  const uint16_t mask = static_cast<uint16_t>((1u << sf) - 1u);
  const bool reduced = index < 8 || ldro;
  // Reduced-rate symbols (explicit header and LDRO payload) sit at (4*v + 1) mod 2^SF,
  // so rounding (symbol - 1) / 4 maps symmetrically via ((symbol + 1) & mask) >> 2.
  uint16_t value = reduced ? static_cast<uint16_t>(((symbol + 1u) & mask) >> 2u)
                           : static_cast<uint16_t>((symbol + mask) & mask);
  return static_cast<uint16_t>((value >> 1) ^ value);
}

bool parse_header(const uint16_t* symbols, uint8_t sf, uint8_t* payload_len, uint8_t* coding_rate,
                  bool* has_crc, uint8_t* initial_nibbles, size_t* initial_count) {
  uint16_t codewords[16]{};
  const size_t codeword_count = deinterleave(symbols, 8, static_cast<uint8_t>(sf - 2),
                                             codewords, std::size(codewords));
  if (codeword_count < 5) return false;
  uint8_t nibbles[16]{};
  for (size_t i = 0; i < codeword_count; ++i) nibbles[i] = hamming_decode(codewords[i], 8);
  *payload_len = static_cast<uint8_t>((nibbles[0] << 4) | nibbles[1]);
  *coding_rate = static_cast<uint8_t>(nibbles[2] >> 1);
  *has_crc = (nibbles[2] & 1u) != 0;
  if (*payload_len == 0 || *coding_rate < 1 || *coding_rate > 4) return false;
  static constexpr uint8_t kChecksum[5][12] = {
      {1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0},
      {1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1},
      {0, 1, 0, 0, 1, 0, 0, 1, 1, 0, 1, 0},
      {0, 0, 1, 0, 0, 1, 0, 1, 0, 1, 1, 1},
      {0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1},
  };
  uint8_t bits[12]{};
  for (size_t nibble = 0; nibble < 3; ++nibble)
    for (size_t bit = 0; bit < 4; ++bit)
      bits[nibble * 4 + bit] = static_cast<uint8_t>((nibbles[nibble] >> (3 - bit)) & 1u);
  const uint8_t received[5] = {
      static_cast<uint8_t>(nibbles[3] & 1u),
      static_cast<uint8_t>((nibbles[4] >> 3) & 1u),
      static_cast<uint8_t>((nibbles[4] >> 2) & 1u),
      static_cast<uint8_t>((nibbles[4] >> 1) & 1u),
      static_cast<uint8_t>(nibbles[4] & 1u),
  };
  for (size_t row = 0; row < 5; ++row) {
    uint8_t value = 0;
    for (size_t bit = 0; bit < 12; ++bit) value ^= static_cast<uint8_t>(kChecksum[row][bit] & bits[bit]);
    if (value != received[row]) return false;
  }
  *initial_count = codeword_count - 5;
  for (size_t i = 0; i < *initial_count; ++i) initial_nibbles[i] = nibbles[i + 5];
  return true;
}

bool parse_raw_header(const uint16_t* raw_symbols, uint8_t sf, uint8_t* payload_len,
                      uint8_t* coding_rate, bool* has_crc) {
  uint16_t gray[8]{};
  uint8_t initial[16]{};
  size_t initial_count = 0;
  for (size_t i = 0; i < std::size(gray); ++i) gray[i] = gray_code(raw_symbols[i], i, sf, false);
  return parse_header(gray, sf, payload_len, coding_rate, has_crc, initial, &initial_count);
}

void dewhiten(uint8_t* data, size_t size) {
  uint8_t reg = 0xff;
  for (size_t i = 0; i < size; ++i) {
    data[i] ^= reg;
    reg = static_cast<uint8_t>((reg << 1) ^ ((reg >> 7) & 1u) ^ ((reg >> 5) & 1u) ^
                               ((reg >> 4) & 1u) ^ ((reg >> 3) & 1u));
  }
}

uint16_t crc_xmodem(const uint8_t* data, size_t size) {
  uint16_t crc = 0;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = static_cast<uint16_t>((crc & 0x8000u) ? (crc << 1) ^ 0x1021u : crc << 1);
  }
  return crc;
}

bool phy_crc_matches(const uint8_t* data, size_t payload_len, const uint8_t* physical_crc) {
  if (payload_len < 2 || physical_crc == nullptr) return false;
  const uint16_t crc = crc_xmodem(data, payload_len - 2);
  const uint8_t low = static_cast<uint8_t>(crc) ^ data[payload_len - 1];
  const uint8_t high = static_cast<uint8_t>(crc >> 8) ^ data[payload_len - 2];
  return physical_crc[0] == low && physical_crc[1] == high;
}

bool configure_chirp(uint8_t sf, uint32_t bandwidth_hz) {
  if (sf < kMinSf || sf > kMaxSf || bandwidth_hz < kMinBandwidthHz ||
      bandwidth_hz > kMaxBandwidthHz || g_scratch.downchirp == nullptr ||
      g_scratch.twiddle == nullptr || g_scratch.twiddle_coarse == nullptr)
    return false;
  const size_t symbol_samples = 1u << (sf + 1u);
  const size_t fft_size = symbol_samples * kFftPadding;
  if (g_scratch.sf == sf && g_scratch.fft_size == fft_size) return true;
  // At decode_rate = 2 * BW (2 samples/chip), the reference down-chirp phase
  // depends only on SF: phase(i) = pi * (0.5 * i - 0.25 * i^2 / 2^SF).
  constexpr double kPi = 3.14159265358979323846;
  const double symbols = static_cast<double>(1u << sf);
  for (size_t i = 0; i < symbol_samples; ++i) {
    const double idx = static_cast<double>(i);
    const double phase = kPi * (0.5 * idx - 0.25 * idx * idx / symbols);
    g_scratch.downchirp[i * 2] = static_cast<float>(std::cos(phase));
    g_scratch.downchirp[i * 2 + 1] = static_cast<float>(std::sin(phase));
  }
  if (dsps_gen_w_r2_fc32(g_scratch.twiddle, static_cast<int>(fft_size)) != ESP_OK ||
      dsps_bit_rev_fc32_ansi(g_scratch.twiddle, static_cast<int>(fft_size / 2)) != ESP_OK)
    return false;
  const size_t coarse_size = symbol_samples * kSearchPadding;
  if (dsps_gen_w_r2_fc32(g_scratch.twiddle_coarse, static_cast<int>(coarse_size)) != ESP_OK ||
      dsps_bit_rev_fc32_ansi(g_scratch.twiddle_coarse, static_cast<int>(coarse_size / 2)) != ESP_OK)
    return false;
  g_scratch.coarse_fft_size = coarse_size;
  g_scratch.sf = sf;
  g_scratch.symbol_samples = symbol_samples;
  g_scratch.fft_size = fft_size;
  return true;
}

void interpolated_iq(const uint8_t* cu8, size_t samples, uint32_t sample_rate,
                     uint32_t decode_rate, size_t output_index, float* real, float* imaginary) {
  if (sample_rate == decode_rate) {
    *real = (static_cast<int>(cu8[output_index * 2]) - 127.5f) / 127.5f;
    *imaginary = (static_cast<int>(cu8[output_index * 2 + 1]) - 127.5f) / 127.5f;
    return;
  }
  const uint64_t scaled = static_cast<uint64_t>(output_index) * sample_rate;
  const size_t first = static_cast<size_t>(scaled / decode_rate);
  const uint32_t remainder = static_cast<uint32_t>(scaled % decode_rate);
  const size_t second = std::min(first + 1, samples - 1);
  const float ratio = static_cast<float>(remainder) / static_cast<float>(decode_rate);
  const float a_real = (static_cast<int>(cu8[first * 2]) - 127.5f) / 127.5f;
  const float a_imag = (static_cast<int>(cu8[first * 2 + 1]) - 127.5f) / 127.5f;
  const float b_real = (static_cast<int>(cu8[second * 2]) - 127.5f) / 127.5f;
  const float b_imag = (static_cast<int>(cu8[second * 2 + 1]) - 127.5f) / 127.5f;
  *real = a_real + (b_real - a_real) * ratio;
  *imaginary = a_imag + (b_imag - a_imag) * ratio;
}

bool filter_capture(const uint8_t* cu8, size_t samples, uint32_t sample_rate,
                    uint32_t bandwidth_hz, const uint8_t** output, size_t* output_samples) {
  if (cu8 == nullptr || output == nullptr || output_samples == nullptr || sample_rate == 0 ||
      samples == 0)
    return false;
  BiquadSection sections[2]{};
  const float cutoff_hz = 0.75f * static_cast<float>(bandwidth_hz);
  const bool apply_filter = design_butterworth_4th(sample_rate, cutoff_hz, sections);
  if (!apply_filter) {
    *output = cu8;
    *output_samples = samples;
    return true;
  }
  if (g_scratch.resampled_capacity < samples) {
    if (g_scratch.resampled != nullptr) heap_caps_free(g_scratch.resampled);
    g_scratch.resampled = static_cast<uint8_t*>(
        heap_caps_malloc(samples * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    g_scratch.resampled_capacity = g_scratch.resampled == nullptr ? 0 : samples;
  }
  if (g_scratch.resampled == nullptr) return false;
  float i_state[2][2]{};
  float q_state[2][2]{};
  constexpr float kInvHalfScale = 1.0f / 127.5f;
  for (size_t index = 0; index < samples; ++index) {
    float real = (static_cast<int>(cu8[index * 2]) - 127.5f) * kInvHalfScale;
    float imaginary = (static_cast<int>(cu8[index * 2 + 1]) - 127.5f) * kInvHalfScale;
    for (size_t s = 0; s < 2; ++s) {
      const auto& c = sections[s];
      const float fr = c.b0 * real + i_state[s][0];
      i_state[s][0] = c.b1 * real - c.a1 * fr + i_state[s][1];
      i_state[s][1] = c.b2 * real - c.a2 * fr;
      const float fi = c.b0 * imaginary + q_state[s][0];
      q_state[s][0] = c.b1 * imaginary - c.a1 * fi + q_state[s][1];
      q_state[s][1] = c.b2 * imaginary - c.a2 * fi;
      real = fr;
      imaginary = fi;
    }
    const float scaled_real = real * 127.5f + 127.5f;
    const float scaled_imaginary = imaginary * 127.5f + 127.5f;
    g_scratch.resampled[index * 2] = scaled_real <= 0.0f ? 0 : scaled_real >= 255.0f ? 255
                                         : static_cast<uint8_t>(scaled_real + 0.5f);
    g_scratch.resampled[index * 2 + 1] = scaled_imaginary <= 0.0f ? 0 : scaled_imaginary >= 255.0f ? 255
                                         : static_cast<uint8_t>(scaled_imaginary + 0.5f);
    if ((index & 0x3ffffu) == 0) vTaskDelay(1);
  }
  *output = g_scratch.resampled;
  *output_samples = samples;
  return true;
}

// Lowpass filter (dynamic 4th-order Butterworth with CFO headroom) + rational
// linear resample from sample_rate to target_rate (= 2 * bandwidth_hz).
// Supports both downsampling (in-place safe when owned_capture != nullptr)
// and upsampling (e.g. BW=500 kHz from 960 kS/s -> 1000 kS/s via g_scratch.resampled).
bool compact_preprocess_capture(const uint8_t* cu8, size_t samples, uint32_t sample_rate,
                                uint32_t target_rate, uint32_t bandwidth_hz,
                                const uint8_t** output, size_t* output_samples,
                                uint8_t* owned_capture = nullptr) {
  if (cu8 == nullptr || output == nullptr || output_samples == nullptr ||
      samples == 0 || sample_rate == 0 || target_rate == 0) return false;
  if (sample_rate == target_rate) {
    *output = cu8;
    *output_samples = samples;
    return true;
  }
  const size_t needed = static_cast<size_t>(
      static_cast<uint64_t>(samples) * target_rate / sample_rate);
  if (needed == 0) return false;
  // In-place overwrite is only valid when downsampling (written <= index).
  uint8_t* dest = (owned_capture != nullptr && target_rate <= sample_rate) ? owned_capture : nullptr;
  if (dest == nullptr) {
    if (g_scratch.resampled_capacity < needed) {
      heap_caps_free(g_scratch.resampled);
      g_scratch.resampled = static_cast<uint8_t*>(
          heap_caps_malloc(needed * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      g_scratch.resampled_capacity = g_scratch.resampled == nullptr ? 0 : needed;
    }
    dest = g_scratch.resampled;
  }
  if (dest == nullptr) return false;
  BiquadSection sections[2]{};
  const float cutoff_hz = 0.75f * static_cast<float>(bandwidth_hz);
  const bool apply_filter = target_rate < sample_rate &&
                            design_butterworth_4th(sample_rate, cutoff_hz, sections);
  float i_state[2][2]{};
  float q_state[2][2]{};
  constexpr float kInvHalfScale = 1.0f / 127.5f;
  const uint32_t gcd = std::gcd(sample_rate, target_rate);
  const uint32_t step_num = sample_rate / gcd;
  const uint32_t step_den = target_rate / gcd;
  size_t first = 0, written = 0;
  uint32_t reduced_remainder = 0;
  uint8_t previous[2]{};
  for (size_t index = 0; index < samples; ++index) {
    uint8_t current[2]{cu8[index * 2], cu8[index * 2 + 1]};
    if (apply_filter) {
      float real = (static_cast<int>(current[0]) - 127.5f) * kInvHalfScale;
      float imaginary = (static_cast<int>(current[1]) - 127.5f) * kInvHalfScale;
      for (size_t s = 0; s < 2; ++s) {
        const auto& c = sections[s];
        const float fr = c.b0 * real + i_state[s][0];
        i_state[s][0] = c.b1 * real - c.a1 * fr + i_state[s][1];
        i_state[s][1] = c.b2 * real - c.a2 * fr;
        const float fi = c.b0 * imaginary + q_state[s][0];
        q_state[s][0] = c.b1 * imaginary - c.a1 * fi + q_state[s][1];
        q_state[s][1] = c.b2 * imaginary - c.a2 * fi;
        real = fr;
        imaginary = fi;
      }
      const float scaled_real = real * 127.5f + 127.5f;
      const float scaled_imaginary = imaginary * 127.5f + 127.5f;
      current[0] = scaled_real <= 0.0f ? uint8_t(0) : scaled_real >= 255.0f ? uint8_t(255)
                                       : static_cast<uint8_t>(scaled_real + 0.5f);
      current[1] = scaled_imaginary <= 0.0f ? uint8_t(0) : scaled_imaginary >= 255.0f ? uint8_t(255)
                                       : static_cast<uint8_t>(scaled_imaginary + 0.5f);
    }
    while (written < needed && std::min(first + 1, samples - 1) == index) {
      const uint32_t remainder = reduced_remainder * gcd;
      for (size_t component = 0; component < 2; ++component) {
        const int64_t a = first == index ? current[component] : previous[component];
        const int64_t b = current[component];
        dest[written * 2 + component] = static_cast<uint8_t>(
            (a * static_cast<int64_t>(target_rate - remainder) +
             b * static_cast<int64_t>(remainder) + static_cast<int64_t>(target_rate / 2)) /
            static_cast<int64_t>(target_rate));
      }
      ++written;
      reduced_remainder += step_num;
      first += reduced_remainder / step_den;
      reduced_remainder %= step_den;
    }
    std::memcpy(previous, current, sizeof(previous));
    if ((index & 0x3ffffu) == 0) vTaskDelay(1);
  }
  *output = dest;
  *output_samples = written;
  return written == needed;
}

bool linear_resample_capture(const uint8_t* cu8, size_t samples, uint32_t sample_rate,
                             uint32_t target_rate, const uint8_t** output, size_t* output_samples) {
  if (cu8 == nullptr || output == nullptr || output_samples == nullptr || sample_rate == 0 ||
      target_rate == 0 || samples == 0)
    return false;
  if (sample_rate == target_rate) {
    *output = cu8;
    *output_samples = samples;
    return true;
  }
  const size_t needed = static_cast<size_t>(
      static_cast<uint64_t>(samples) * target_rate / sample_rate);
  if (needed == 0) return false;
  const bool aliasing_resampled = (cu8 == g_scratch.resampled);
  if (aliasing_resampled && target_rate > sample_rate) {
    // Cannot upsample in place inside g_scratch.resampled.
    uint8_t* fresh = static_cast<uint8_t*>(
        heap_caps_malloc(needed * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (fresh == nullptr) return false;
    const uint32_t gcd = std::gcd(sample_rate, target_rate);
    const uint32_t step_num = sample_rate / gcd;
    const uint32_t step_den = target_rate / gcd;
    size_t first = 0;
    uint32_t reduced_remainder = 0;
    for (size_t index = 0; index < needed; ++index) {
      const size_t second = std::min(first + 1, samples - 1);
      const uint32_t remainder = reduced_remainder * gcd;
      for (size_t component = 0; component < 2; ++component) {
        const int64_t a = cu8[first * 2 + component];
        const int64_t b = cu8[second * 2 + component];
        fresh[index * 2 + component] = static_cast<uint8_t>(
            (a * static_cast<int64_t>(target_rate - remainder) +
             b * static_cast<int64_t>(remainder) + static_cast<int64_t>(target_rate / 2)) /
            static_cast<int64_t>(target_rate));
      }
      reduced_remainder += step_num;
      if (reduced_remainder >= step_den) {
        first += reduced_remainder / step_den;
        reduced_remainder %= step_den;
      }
      if ((index & 0x3ffffu) == 0) vTaskDelay(1);
    }
    heap_caps_free(g_scratch.resampled);
    g_scratch.resampled = fresh;
    g_scratch.resampled_capacity = needed;
    *output = g_scratch.resampled;
    *output_samples = needed;
    return true;
  }
  if (g_scratch.resampled_capacity < needed) {
    if (g_scratch.resampled != nullptr) heap_caps_free(g_scratch.resampled);
    g_scratch.resampled = static_cast<uint8_t*>(
        heap_caps_malloc(needed * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    g_scratch.resampled_capacity = g_scratch.resampled == nullptr ? 0 : needed;
  }
  if (g_scratch.resampled == nullptr) return false;
  const uint32_t gcd = std::gcd(sample_rate, target_rate);
  const uint32_t step_num = sample_rate / gcd;
  const uint32_t step_den = target_rate / gcd;
  size_t first = 0;
  uint32_t reduced_remainder = 0;
  for (size_t index = 0; index < needed; ++index) {
    const size_t second = std::min(first + 1, samples - 1);
    const uint32_t remainder = reduced_remainder * gcd;
    for (size_t component = 0; component < 2; ++component) {
      const int64_t a = cu8[first * 2 + component];
      const int64_t b = cu8[second * 2 + component];
      g_scratch.resampled[index * 2 + component] = static_cast<uint8_t>(
          (a * static_cast<int64_t>(target_rate - remainder) +
           b * static_cast<int64_t>(remainder) + static_cast<int64_t>(target_rate / 2)) /
          static_cast<int64_t>(target_rate));
    }
    reduced_remainder += step_num;
    if (reduced_remainder >= step_den) {
      first += reduced_remainder / step_den;
      reduced_remainder %= step_den;
    }
    if ((index & 0x3ffffu) == 0) vTaskDelay(1);
  }
  *output = g_scratch.resampled;
  *output_samples = needed;
  return true;
}

// Yield to lower-priority tasks (idle watchdog) on a time basis instead of every
// 1024 samples, which cost about 3 ms per window in scheduler round trips.
void yield_if_due() {
  static int64_t last_us = 0;
  const int64_t now = esp_timer_get_time();
  if (now - last_us < 30000) return;
  last_us = now;
  vTaskDelay(1);
}

// 1 = fast 1x preamble search (default), 4 = legacy 4x-padded search. A runtime
// switch so sensitivity can be compared on the same firmware (serial command).
std::atomic<size_t> g_search_padding{kSearchPadding};
// Diagnostic: shifts the centre of the header timing search by this many samples.
std::atomic<int> g_timing_bias{0};

struct DechirpResult {
  uint16_t peak = 0;
  float peak_f = 0.0f;
  float height = 0.0f;
  float peak_ratio = 0.0f;
  float snr_linear = 0.0f;
};

float folded_fft_magnitude(size_t bin, size_t fft_bins) {
  const float a_real = g_scratch.fft[bin * 2];
  const float a_imaginary = g_scratch.fft[bin * 2 + 1];
  const float b_real = g_scratch.fft[(bin + fft_bins) * 2];
  const float b_imaginary = g_scratch.fft[(bin + fft_bins) * 2 + 1];
  return sqrtf(a_real * a_real + a_imaginary * a_imaginary) +
         sqrtf(b_real * b_real + b_imaginary * b_imaginary);
}

bool dechirp_peak(const uint8_t* cu8, size_t samples, uint32_t sample_rate, uint32_t decode_rate,
                  size_t start, bool input_is_up, DechirpResult* out, float cfo_hz = 0.0f,
                  bool coarse = false, bool compute_snr = false) {
  if (out == nullptr || g_scratch.fft == nullptr || g_scratch.fft_size == 0 || sample_rate == 0 ||
      decode_rate == 0)
    return false;
  const size_t n = coarse ? g_scratch.coarse_fft_size : g_scratch.fft_size;
  float* const twiddle = coarse ? g_scratch.twiddle_coarse : g_scratch.twiddle;
  const size_t symbol_samples = g_scratch.symbol_samples;
  const uint64_t output_samples = static_cast<uint64_t>(samples) * decode_rate / sample_rate;
  if (start + symbol_samples > output_samples) return false;
  float phase_real = 1.0f;
  float phase_imaginary = 0.0f;
  float step_real = 1.0f;
  float step_imaginary = 0.0f;
  if (cfo_hz != 0.0f) {
    constexpr double kTwoPi = 6.28318530717958647692;
    // Non-coherent FFT magnitude is invariant to constant per-symbol initial phase;
    // starting at 0 avoids precision loss at large sample indices.
    const double step = -kTwoPi * static_cast<double>(cfo_hz) / static_cast<double>(decode_rate);
    step_real = static_cast<float>(std::cos(step));
    step_imaginary = static_cast<float>(std::sin(step));
  }
  std::memset(g_scratch.fft, 0, sizeof(float) * n * 2);
  for (size_t i = 0; i < symbol_samples; ++i) {
    if ((i & 0x3ffu) == 0) yield_if_due();
    float real = 0;
    float imaginary = 0;
    interpolated_iq(cu8, samples, sample_rate, decode_rate, start + i, &real, &imaginary);
    if (cfo_hz != 0.0f) {
      const float corrected_real = real * phase_real - imaginary * phase_imaginary;
      imaginary = real * phase_imaginary + imaginary * phase_real;
      real = corrected_real;
      const float next_real = phase_real * step_real - phase_imaginary * step_imaginary;
      phase_imaginary = phase_real * step_imaginary + phase_imaginary * step_real;
      phase_real = next_real;
      if ((i & 0x1ffu) == 0x1ffu) {
        const float inv = 1.0f / sqrtf(phase_real * phase_real + phase_imaginary * phase_imaginary);
        phase_real *= inv;
        phase_imaginary *= inv;
      }
    }
    const float chirp_real = g_scratch.downchirp[i * 2];
    const float chirp_imag = input_is_up ? g_scratch.downchirp[i * 2 + 1]
                                         : -g_scratch.downchirp[i * 2 + 1];
    g_scratch.fft[i * 2] = real * chirp_real - imaginary * chirp_imag;
    g_scratch.fft[i * 2 + 1] = real * chirp_imag + imaginary * chirp_real;
  }
  // arp4 is the ESP32-P4 build of the same radix-2 transform (same twiddle table
  // and data layout) with hardware loops and fused multiply-add.
  if (dsps_fft2r_fc32_arp4_(g_scratch.fft, static_cast<int>(n), twiddle) != ESP_OK ||
      dsps_bit_rev_fc32(g_scratch.fft, static_cast<int>(n)) != ESP_OK) return false;
  const size_t bin_count = n / 2;
  float best = -1.0f;
  float sum_mag = 0.0f;
  size_t best_bin = 0;
  for (size_t bin = 0; bin < bin_count; ++bin) {
    const float a_real = g_scratch.fft[bin * 2];
    const float a_imag = g_scratch.fft[bin * 2 + 1];
    const float b_real = g_scratch.fft[(bin + bin_count) * 2];
    const float b_imag = g_scratch.fft[(bin + bin_count) * 2 + 1];
    const float magnitude = sqrtf(a_real * a_real + a_imag * a_imag) +
                            sqrtf(b_real * b_real + b_imag * b_imag);
    sum_mag += magnitude;
    if (magnitude > best) {
      best = magnitude;
      best_bin = bin;
    }
  }
  const float mean_other = bin_count > 1 ? (sum_mag - best) / static_cast<float>(bin_count - 1) : 0.0f;
  out->peak = static_cast<uint16_t>(best_bin);
  out->height = best;
  out->peak_ratio = mean_other > 1.0e-9f ? best / mean_other : 0.0f;
  // Parabolic fractional bin interpolation.
  const float left = folded_fft_magnitude((best_bin + bin_count - 1) % bin_count, bin_count);
  const float right = folded_fft_magnitude((best_bin + 1) % bin_count, bin_count);
  const float denom = left - 2.0f * best + right;
  const float frac = fabsf(denom) < 1.0e-6f ? 0.0f
                                            : std::clamp(0.5f * (left - right) / denom, -0.5f, 0.5f);
  float peak_f = static_cast<float>(best_bin) + frac;
  if (peak_f < 0.0f) peak_f += static_cast<float>(bin_count);
  if (peak_f >= static_cast<float>(bin_count)) peak_f -= static_cast<float>(bin_count);
  out->peak_f = peak_f;
  out->snr_linear = 0.0f;
  if (compute_snr && !coarse) {
    // Measure noise strictly inside the flat [-BW/2, +BW/2] passband on orthogonal 1x bins.
    // For folded index b_a in [0, bin_count), b_a < bin_count/2 is [0, +BW/2) and
    // b_a >= bin_count/2 has its partner b_a + bin_count in [-BW/2, 0).
    const size_t M = bin_count / kFftPadding;
    const size_t half_bins = bin_count / 2;
    double noise_sum = 0.0;
    size_t noise_count = 0;
    for (size_t j = 3; j + 3 <= M; ++j) {
      const size_t b_a = (best_bin + j * kFftPadding) % bin_count;
      const size_t inband = b_a < half_bins ? b_a : (b_a + bin_count);
      const float re = g_scratch.fft[inband * 2];
      const float im = g_scratch.fft[inband * 2 + 1];
      noise_sum += static_cast<double>(re * re + im * im);
      ++noise_count;
    }
    if (noise_count > 0 && noise_sum > 1.0e-9) {
      const double p_noise_bin = noise_sum / static_cast<double>(noise_count);
      // Folded peak height = |A| + |B| = N * A_sig; noise bias E[(|A|+|B|)^2] ~ (2 + pi/2) * p_noise_bin.
      const double p_sig = std::max(0.0, static_cast<double>(best) * best - 3.5708 * p_noise_bin);
      out->snr_linear = static_cast<float>(p_sig / (static_cast<double>(M) * p_noise_bin));
    }
  }
  return true;
}

float wrap_half(float v, float m) {
  v = fmodf(v, m);
  if (v >= 0.5f * m) v -= m;
  if (v < -0.5f * m) v += m;
  return v;
}

float peak_to_symbol_float(float peak_f, float ref_peak_f, size_t fft_bins, size_t bins) {
  float delta = fmodf(peak_f - ref_peak_f, static_cast<float>(fft_bins));
  if (delta < 0.0f) delta += static_cast<float>(fft_bins);
  float sym = delta / static_cast<float>(kFftPadding);
  if (sym >= static_cast<float>(bins)) sym -= static_cast<float>(bins);
  return sym;
}

uint16_t wrap_symbol(float sym_f, size_t bins) {
  int32_t rounded = static_cast<int32_t>(lroundf(sym_f));
  const int32_t m = static_cast<int32_t>(bins);
  rounded %= m;
  if (rounded < 0) rounded += m;
  return static_cast<uint16_t>(rounded);
}

int16_t compute_signal_dbfs_tenths(const uint8_t* cu8, size_t samples, size_t start, size_t count) {
  if (cu8 == nullptr || start >= samples || count == 0) return INT16_MAX;
  const size_t end = std::min(samples, start + count);
  const size_t n = end - start;
  if (n == 0) return INT16_MAX;
  constexpr double kInvHalf = 1.0 / 127.5;
  double power_sum = 0.0;
  // Subsample long spans by up to 8x to keep RSSI estimation negligible in CPU time.
  const size_t stride = n > 16384 ? 8 : 1;
  size_t used = 0;
  for (size_t i = start; i < end; i += stride) {
    const double re = (static_cast<int>(cu8[i * 2]) - 127.5) * kInvHalf;
    const double im = (static_cast<int>(cu8[i * 2 + 1]) - 127.5) * kInvHalf;
    power_sum += re * re + im * im;
    ++used;
  }
  if (used == 0) return INT16_MAX;
  const double mean_power = std::max(power_sum / static_cast<double>(used), 1.0e-12);
  const float dbfs = std::clamp(static_cast<float>(10.0 * std::log10(mean_power)), -120.0f, 0.0f);
  return static_cast<int16_t>(lroundf(dbfs * 10.0f));
}

size_t symbol_count(uint8_t payload_len, uint8_t coding_rate, bool has_crc, uint8_t sf, bool ldro) {
  const int ppm = ldro ? static_cast<int>(sf - 2) : static_cast<int>(sf);
  const int total = 2 * payload_len - static_cast<int>(sf) + 7 + (has_crc ? 4 : 0);
  const int groups = total <= 0 ? 0 : (total + ppm - 1) / ppm;
  return 8u + static_cast<size_t>(groups) * (coding_rate + 4u);
}

bool decode_symbols(const uint16_t* raw_symbols, size_t raw_count, uint8_t sf, bool ldro,
                    uint8_t* data, size_t* data_size, bool* crc_ok, Stats* stats) {
  if (raw_symbols == nullptr || data == nullptr || data_size == nullptr || crc_ok == nullptr ||
      raw_count < 8 || raw_count > kMaxSymbols || g_scratch.gray == nullptr) return false;
  uint16_t* const gray = g_scratch.gray;
  for (size_t i = 0; i < raw_count; ++i) gray[i] = gray_code(raw_symbols[i], i, sf, ldro);
  uint8_t nibbles[kMaxNibbles]{};
  uint16_t codewords[16]{};
  uint8_t payload_len = 0;
  uint8_t coding_rate = 0;
  bool has_crc = false;
  size_t nibble_count = 0;
  if (!parse_header(gray, sf, &payload_len, &coding_rate, &has_crc, nibbles, &nibble_count))
    return false;
  const uint32_t fec_started = now_millis();
  const uint8_t redundant_bits = static_cast<uint8_t>(coding_rate + 4);
  const uint8_t payload_ppm = ldro ? static_cast<uint8_t>(sf - 2) : sf;
  for (size_t start = 8; start + redundant_bits <= raw_count; start += redundant_bits) {
    const size_t count = deinterleave(gray + start, redundant_bits, payload_ppm, codewords,
                                      std::size(codewords));
    if (count == 0 || nibble_count + count > std::size(nibbles)) return false;
    for (size_t i = 0; i < count; ++i) nibbles[nibble_count++] = hamming_decode(codewords[i], redundant_bits);
  }
  if (stats != nullptr) stats->payload_fec_millis += now_millis() - fec_started;
  if ((nibble_count & 1u) != 0) ++nibble_count;
  const size_t byte_count = nibble_count / 2;
  if (byte_count < static_cast<size_t>(payload_len) + (has_crc ? 2u : 0u) || byte_count > kMaxBytes)
    return false;
  for (size_t i = 0; i < byte_count; ++i)
    data[i] = static_cast<uint8_t>(nibbles[i * 2] | (nibbles[i * 2 + 1] << 4));
  dewhiten(data, has_crc ? payload_len : byte_count);
  *data_size = payload_len;
  const uint32_t crc_started = now_millis();
  *crc_ok = !has_crc || phy_crc_matches(data, payload_len, data + payload_len);
  if (stats != nullptr) stats->crc_millis += now_millis() - crc_started;
  return true;
}

void record_fft_trace(Stats* stats, uint16_t symbol_index, uint16_t best_bin,
                      size_t fft_bins) {
  if (stats == nullptr || stats->trace_fft_count >= std::size(stats->trace_fft)) return;
  auto& trace = stats->trace_fft[stats->trace_fft_count++];
  trace.symbol_index = symbol_index;
  trace.best_bin = best_bin;
  trace.best_magnitude = folded_fft_magnitude(best_bin, fft_bins);
  for (size_t bin = 0; bin < fft_bins; ++bin) {
    if (bin == best_bin) continue;
    const float magnitude = folded_fft_magnitude(bin, fft_bins);
    if (magnitude > trace.second_magnitude) {
      trace.second_magnitude = magnitude;
      trace.second_bin = static_cast<uint16_t>(bin);
    }
  }
  for (int offset = -2; offset <= 2; ++offset)
    trace.neighbors[offset + 2] = folded_fft_magnitude(
        (best_bin + fft_bins + offset) % fft_bins, fft_bins);
}

SymbolAlternateMetric find_symbol_alternate(uint16_t symbol_index, uint16_t best_bin,
                                            uint16_t primary, float ref_peak_f, float frac_chips,
                                            size_t fft_bins, size_t bins) {
  float alternate_magnitude = -1.0f;
  uint16_t alternate_symbol = 0;
  for (size_t bin = 0; bin < fft_bins; ++bin) {
    const uint16_t symbol = wrap_symbol(
        peak_to_symbol_float(static_cast<float>(bin), ref_peak_f, fft_bins, bins) - frac_chips,
        bins);
    if (symbol == primary) continue;
    const float magnitude = folded_fft_magnitude(bin, fft_bins);
    if (magnitude > alternate_magnitude) {
      alternate_magnitude = magnitude;
      alternate_symbol = symbol;
    }
  }
  const float primary_magnitude = folded_fft_magnitude(best_bin, fft_bins);
  SymbolAlternateMetric trace{};
  trace.symbol_index = symbol_index;
  trace.alternate_symbol = alternate_symbol;
  trace.ratio_milli = alternate_magnitude > 0.0f
      ? static_cast<uint16_t>(std::clamp(
            lroundf(primary_magnitude / alternate_magnitude * 1000.0f), 0l, 65535l))
      : 0;
  trace.primary_magnitude = primary_magnitude;
  trace.alternate_magnitude = alternate_magnitude;
  return trace;
}

size_t apply_lower_alternates(uint16_t* symbols, size_t symbol_count_val,
                              const SymbolAlternateMetric* alternates,
                              size_t alternate_count, size_t bins) {
  if (symbols == nullptr || alternates == nullptr || bins == 0) return 0;
  size_t changed = 0;
  for (size_t i = 0; i < alternate_count; ++i) {
    const auto& alternate = alternates[i];
    if (alternate.symbol_index >= symbol_count_val) continue;
    uint16_t& primary = symbols[alternate.symbol_index];
    if ((static_cast<size_t>(alternate.alternate_symbol) + 1u) % bins != primary) continue;
    primary = alternate.alternate_symbol;
    ++changed;
  }
  return changed;
}

bool measured_dechirp_peak(const uint8_t* cu8, size_t samples, uint32_t sample_rate,
                           uint32_t decode_rate, size_t start, bool input_is_up,
                           DechirpResult* out, float cfo_hz, Stats* stats,
                           bool coarse = false, bool compute_snr = false) {
  if (stats != nullptr) ++stats->fft_calls;
  return dechirp_peak(cu8, samples, sample_rate, decode_rate, start, input_is_up, out, cfo_hz,
                      coarse, compute_snr);
}

bool decode_mesh(const uint8_t* data, size_t size, const Config& config, Packet* packet) {
  if (data == nullptr || packet == nullptr || size <= 16) return false;
  packet->destination = read_le32(data);
  packet->sender = read_le32(data + 4);
  packet->packet_id = read_le32(data + 8);
  const uint8_t flags = data[12];
  packet->hop_limit = static_cast<uint8_t>(flags & 0x07u);
  packet->hop_start = static_cast<uint8_t>((flags >> 5) & 0x07u);
  packet->hops = packet->hop_start >= packet->hop_limit
                     ? static_cast<uint8_t>(packet->hop_start - packet->hop_limit)
                     : UINT8_MAX;
  packet->channel_hash = data[13];
  packet->channel_index = UINT8_MAX;
  const uint8_t* encrypted = data + 16;
  const size_t encrypted_size = size - 16;
  uint8_t plain[kMaxBytes]{};
  const uint8_t* payload = nullptr;
  size_t payload_size = 0;
  uint16_t port = 0;

  // Strict Meshtastic multi-channel mode (matches Router::perhapsDecode + Channels::decryptForHash):
  // only attempt channels whose 8-bit hash matches packet->channel_hash, never brute-forcing AQ==.
  if (config.channel_keys != nullptr && config.channel_key_count > 0) {
    bool decoded = false;
    const size_t key_count = std::min<size_t>(config.channel_key_count, kMaxChannelKeys);
    for (size_t i = 0; i < key_count; ++i) {
      const auto& ck = config.channel_keys[i];
      if (ck.hash != packet->channel_hash) continue;
      if (ck.key_len == 0) {
        if (parse_data(encrypted, encrypted_size, &port, &payload, &payload_size) && port != 0) {
          packet->channel_index = ck.index;
          packet->encrypted = false;
          decoded = true;
          break;
        }
      } else if (ck.key_len == 16 || ck.key_len == 32) {
        if (decrypt_ctr(encrypted, encrypted_size, ck.key, ck.key_len, packet->sender,
                        packet->packet_id, plain) &&
            parse_data(plain, encrypted_size, &port, &payload, &payload_size) && port != 0) {
          packet->channel_index = ck.index;
          packet->encrypted = true;
          decoded = true;
          break;
        }
      }
    }
    // Optional explicit legacy /orcsdr/lora.cfg authorized_receive_key (only when user provided one).
    if (!decoded && config.authorized_psk != nullptr &&
        (config.authorized_psk_bytes == 16 || config.authorized_psk_bytes == 32) &&
        decrypt_ctr(encrypted, encrypted_size, config.authorized_psk, config.authorized_psk_bytes,
                    packet->sender, packet->packet_id, plain) &&
        parse_data(plain, encrypted_size, &port, &payload, &payload_size) && port != 0) {
      packet->encrypted = true;
      decoded = true;
    }
    if (!decoded) {
      packet->encrypted = true;
      copy_literal(packet->text, sizeof(packet->text), "ENCRYPTED FRAME");
      return true;
    }
  } else {
    // Legacy single-key / unit-test mode when caller did not provide a channel_keys table.
    if (parse_data(encrypted, encrypted_size, &port, &payload, &payload_size) && port != 0) {
      packet->encrypted = false;
    } else {
      const uint8_t* keys[2] = {config.authorized_psk,
                                config.try_default_psk ? kDefaultPsk : nullptr};
      const size_t key_sizes[2] = {config.authorized_psk_bytes,
                                   config.try_default_psk ? sizeof(kDefaultPsk) : 0};
      bool decoded = false;
      for (size_t key = 0; key < std::size(keys); ++key) {
        if (keys[key] == nullptr || (key_sizes[key] != 16 && key_sizes[key] != 32) ||
            !decrypt_ctr(encrypted, encrypted_size, keys[key], key_sizes[key], packet->sender,
                         packet->packet_id, plain) ||
            !parse_data(plain, encrypted_size, &port, &payload, &payload_size) || port == 0)
          continue;
        decoded = true;
        packet->encrypted = true;
        break;
      }
      if (!decoded) {
        packet->encrypted = true;
        copy_literal(packet->text, sizeof(packet->text), "ENCRYPTED FRAME");
        return true;
      }
    }
  }
  packet->port = port;
  summarize_packet(port, payload, payload_size, packet);
  return true;
}

}  // namespace

bool auto_ldro_for(uint8_t spreading_factor, uint32_t bandwidth_hz) {
  if (spreading_factor < kMinSf || spreading_factor > kMaxSf || bandwidth_hz == 0) return false;
  return (static_cast<uint64_t>(1u) << spreading_factor) * 1000000ULL >=
         static_cast<uint64_t>(bandwidth_hz) * 16000ULL;
}

void release_capture_workspace() {
  heap_caps_free(g_scratch.resampled);
  g_scratch.resampled = nullptr;
  g_scratch.resampled_capacity = 0;
}

size_t capture_workspace_bytes() { return g_scratch.resampled_capacity * 2; }

bool initialize() {
  if (g_scratch.fft != nullptr && g_scratch.downchirp != nullptr && g_scratch.twiddle != nullptr &&
      g_scratch.symbols != nullptr && g_scratch.gray != nullptr &&
      g_scratch.recovery_alternates != nullptr) {
    return esp_ptr_external_ram(g_scratch.fft) && esp_ptr_external_ram(g_scratch.downchirp) &&
           esp_ptr_external_ram(g_scratch.twiddle) && esp_ptr_external_ram(g_scratch.symbols) &&
           esp_ptr_external_ram(g_scratch.gray) &&
           esp_ptr_external_ram(g_scratch.recovery_alternates) && rf_analysis::initialize_fft();
  }
  if (!allocate_fixed_scratch(&g_scratch, heap_caps_malloc) || !rf_analysis::initialize_fft()) {
    free_fixed_scratch(&g_scratch);
    return false;
  }
  return true;
}

void set_search_padding(size_t padding) {
  g_search_padding.store(padding == kFftPadding ? kFftPadding : kSearchPadding,
                         std::memory_order_relaxed);
}

size_t search_padding() { return g_search_padding.load(std::memory_order_relaxed); }

void set_timing_bias(int samples) {
  g_timing_bias.store(std::clamp(samples, -4, 4), std::memory_order_relaxed);
}

int timing_bias() { return g_timing_bias.load(std::memory_order_relaxed); }

size_t psram_bytes() {
  return allocated_bytes(g_scratch.task) + allocated_bytes(g_scratch.fft) +
         allocated_bytes(g_scratch.downchirp) + allocated_bytes(g_scratch.twiddle) +
         allocated_bytes(g_scratch.twiddle_coarse) + allocated_bytes(g_scratch.symbols) +
         allocated_bytes(g_scratch.gray) + allocated_bytes(g_scratch.resampled) +
         allocated_bytes(g_scratch.recovery_alternates) +
         allocated_bytes(g_scratch.trace_alternate_metrics);
}

size_t fft_table_bytes() { return allocated_bytes(g_scratch.twiddle); }

size_t recovery_workspace_bytes() {
  return allocated_bytes(g_scratch.recovery_alternates) +
         allocated_bytes(g_scratch.trace_alternate_metrics);
}

size_t task_workspace_bytes() { return allocated_bytes(g_scratch.task); }

bool fft_table_in_psram() {
  return g_scratch.twiddle != nullptr && esp_ptr_external_ram(g_scratch.twiddle);
}

bool recovery_workspace_in_psram() {
  return g_scratch.recovery_alternates != nullptr &&
         g_scratch.trace_alternate_metrics != nullptr &&
         esp_ptr_external_ram(g_scratch.recovery_alternates) &&
         esp_ptr_external_ram(g_scratch.trace_alternate_metrics);
}

bool task_workspace_in_psram() {
  return g_scratch.task != nullptr && esp_ptr_external_ram(g_scratch.task);
}

Packet* task_packets() {
  return g_scratch.task == nullptr ? nullptr : g_scratch.task->packets;
}

Stats* task_stats() { return g_scratch.task == nullptr ? nullptr : &g_scratch.task->stats; }

static size_t decode_capture_pass(const uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                                  uint8_t spreading_factor, uint32_t bandwidth_hz,
                                  uint32_t frequency_hz, const Config& config, Packet* packets,
                                  size_t packet_capacity, Stats* stats, float phase_cfo_hz,
                                  bool preprocessed = false) {
  if (stats != nullptr) {
    ++stats->captures;
    stats->decode_millis = 0;
  }
  if (cu8 == nullptr || packets == nullptr || packet_capacity == 0 || (bytes & 1u) != 0 ||
      sample_rate_sps == 0 || bandwidth_hz < kMinBandwidthHz || bandwidth_hz > kMaxBandwidthHz)
    return 0;
  const uint32_t target_rate = bandwidth_hz * 2u;
  const uint32_t started = now_millis();
  const uint32_t preparation_started = now_millis();
  if (!initialize() || !configure_chirp(spreading_factor, bandwidth_hz)) return 0;
  if (stats != nullptr) stats->preparation_millis += now_millis() - preparation_started;
  const uint8_t* decode_cu8 = cu8;
  size_t samples = bytes / 2;
  uint32_t decode_rate = target_rate;
  const uint8_t* filtered_cu8 = nullptr;
  size_t filtered_samples = 0;
  const uint8_t* resampled_cu8 = nullptr;
  size_t resampled_samples = 0;
  const uint32_t filter_started = now_millis();
  if (preprocessed) {
    if (sample_rate_sps != target_rate || config.trace) return 0;
    resampled_cu8 = cu8;
    resampled_samples = samples;
  } else if (config.trace) {
    // Diagnostic replay retains the intermediate samples its trace reports.
    if (!filter_capture(cu8, samples, sample_rate_sps, bandwidth_hz, &filtered_cu8, &filtered_samples)) {
      if (stats != nullptr) stats->workspace_failed = true;
      return 0;
    }
    if (stats != nullptr) stats->filter_millis += now_millis() - filter_started;
    const uint32_t resample_started = now_millis();
    if (!linear_resample_capture(filtered_cu8, filtered_samples, sample_rate_sps, target_rate,
                                 &resampled_cu8, &resampled_samples)) {
      if (stats != nullptr) stats->workspace_failed = true;
      return 0;
    }
    if (stats != nullptr) stats->resample_millis += now_millis() - resample_started;
  } else {
    if (!compact_preprocess_capture(cu8, samples, sample_rate_sps, target_rate, bandwidth_hz,
                                    &resampled_cu8, &resampled_samples)) {
      if (stats != nullptr) stats->workspace_failed = true;
      return 0;
    }
    if (stats != nullptr) stats->filter_millis += now_millis() - filter_started;
  }
  decode_cu8 = resampled_cu8;
  samples = resampled_samples;
  decode_rate = target_rate;
  if (stats != nullptr && config.trace) {
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < samples * 2; ++i) hash = (hash ^ decode_cu8[i]) * 16777619u;
    stats->trace_preprocess_fnv1a = hash;
  }
  const size_t n = g_scratch.symbol_samples;
  const size_t fft_bins = g_scratch.fft_size / 2;
  const bool coarse_search = g_search_padding.load(std::memory_order_relaxed) != kFftPadding;
  const int timing_bias_snapshot = g_timing_bias.load(std::memory_order_relaxed);
  const size_t search_padding = coarse_search ? kSearchPadding : kFftPadding;
  const size_t search_bins = coarse_search ? g_scratch.coarse_fft_size / 2 : fft_bins;
  const size_t bins = 1u << spreading_factor;
  const float bins_f = static_cast<float>(bins);
  const uint64_t virtual_samples = static_cast<uint64_t>(samples);
  const uint8_t min_preamble_run =
      (config.preamble_length >= 4 && config.preamble_length < 6)
          ? static_cast<uint8_t>(config.preamble_length - 1)
          : static_cast<uint8_t>(5);
  const bool use_ldro = config.ldro_mode == LdroMode::on
                            ? true
                            : config.ldro_mode == LdroMode::off
                                  ? false
                                  : auto_ldro_for(spreading_factor, bandwidth_hz);
  uint16_t* const symbols = g_scratch.symbols;
  size_t start = 0;
  size_t found = 0;
  uint32_t work_units = 0;
  while (start + n * (static_cast<size_t>(min_preamble_run) + 12u) < virtual_samples &&
         found < packet_capacity) {
    uint16_t previous_peak = 0;
    uint8_t matching = 0;
    bool preamble_found = false;
    size_t cursor = start;
    const uint64_t search_end = virtual_samples;
    const uint32_t preamble_started = now_millis();
    while (cursor + n * (static_cast<size_t>(min_preamble_run) + 4u) < search_end) {
      DechirpResult res{};
      if (stats != nullptr) ++stats->preamble_windows;
      if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, cursor, true,
                                 &res, phase_cfo_hz, stats, coarse_search)) break;
      const bool strong = res.peak_ratio >= kPreamblePeakRatio;
      const uint16_t delta =
          res.peak > previous_peak ? res.peak - previous_peak : previous_peak - res.peak;
      if (strong && matching > 0 &&
          std::min<size_t>(delta, search_bins - delta) <= search_padding) {
        ++matching;
      } else {
        matching = strong ? 1 : 0;
      }
      previous_peak = res.peak;
      if (matching >= min_preamble_run) {
        preamble_found = true;
        break;
      }
      cursor += n;
      if ((++work_units & 0x0fu) == 0) vTaskDelay(1);
    }
    if (stats != nullptr) stats->preamble_search_millis += now_millis() - preamble_started;
    if (!preamble_found) break;
    if (stats != nullptr) ++stats->preambles;

    // 1. Scan forward up to kMaxSfdSearchSymbols for the 2.25-symbol down-chirp SFD.
    const uint32_t sync_started = now_millis();
    size_t sync = cursor + n;
    bool sfd_found = false;
    DechirpResult sfd_dn{};
    for (size_t step = 0; step < kMaxSfdSearchSymbols && sync + n <= virtual_samples; ++step) {
      DechirpResult up_r{};
      DechirpResult dn_r{};
      if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, sync, true,
                                 &up_r, phase_cfo_hz, stats, true) ||
          !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, sync, false,
                                 &dn_r, phase_cfo_hz, stats, true)) break;
      if (dn_r.height > up_r.height && dn_r.peak_ratio >= kSfdPeakRatio) {
        sfd_dn = dn_r;
        sfd_found = true;
        // Peek one symbol ahead: if our window straddled sync-word/downchirp-1,
        // stepping onto the full downchirp maximizes alignment SNR.
        if (sync + 2 * n <= virtual_samples) {
          DechirpResult next_dn{};
          if (measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, sync + n,
                                    false, &next_dn, phase_cfo_hz, stats, true) &&
              next_dn.height > dn_r.height) {
            sync += n;
            sfd_dn = next_dn;
          }
        }
        break;
      }
      sync += n;
    }
    if (!sfd_found) {
      if (sync + n > virtual_samples && stats != nullptr) stats->truncated = true;
      start = cursor + n;
      continue;
    }

    // 2. Joint STO + CFO estimation from a pure preamble up-chirp and the SFD down-chirp.
    //    Resolve the +/- BW/2 (half-symbol) modulo-2 branch ambiguity via 4-symbol boundary score.
    const size_t up_lookback = sync >= 5 * n ? 5 * n : sync >= 4 * n ? 4 * n : sync >= 3 * n ? 3 * n : 0;
    if (up_lookback == 0 || sync + n > virtual_samples) {
      start = cursor + n;
      continue;
    }
    DechirpResult up_meas{};
    DechirpResult dn_meas{};
    if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, sync - up_lookback,
                               true, &up_meas, phase_cfo_hz, stats, false) ||
        !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, sync,
                               false, &dn_meas, phase_cfo_hz, stats, false)) {
      start = cursor + n;
      continue;
    }
    const float up_f = up_meas.peak_f / static_cast<float>(kFftPadding);
    const float dn_f = dn_meas.peak_f / static_cast<float>(kFftPadding);
    const float cfo_cand[2] = {
        0.5f * wrap_half(up_f + dn_f, bins_f),
        (0.5f * wrap_half(up_f + dn_f, bins_f) >= 0.0f)
            ? (0.5f * wrap_half(up_f + dn_f, bins_f) - 0.5f * bins_f)
            : (0.5f * wrap_half(up_f + dn_f, bins_f) + 0.5f * bins_f),
    };
    const float sto_cand[2] = {
        wrap_half(up_f - cfo_cand[0], bins_f),
        wrap_half(up_f - cfo_cand[1], bins_f),
    };
    size_t best_s0 = 0;
    float best_cfo_chips = 0.0f;
    float best_score = -1.0f;
    for (int k = 0; k < 2; ++k) {
      const int64_t dn_aligned = static_cast<int64_t>(sync) - llroundf(2.0f * sto_cand[k]);
      if (dn_aligned < static_cast<int64_t>(3 * n) ||
          dn_aligned + static_cast<int64_t>(2 * n) > static_cast<int64_t>(virtual_samples))
        continue;
      size_t s0_k = static_cast<size_t>(dn_aligned);
      // Normalize s0_k to Downchirp #1 (preceded by sync-word up-chirp, followed by Downchirp #2).
      DechirpResult prev_u{}, prev_d{};
      if (measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k - n, true,
                                &prev_u, phase_cfo_hz, stats, true) &&
          measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k - n, false,
                                &prev_d, phase_cfo_hz, stats, true) &&
          prev_d.height > prev_u.height && s0_k >= 4 * n) {
        s0_k -= n;
      }
      if (s0_k < 3 * n || s0_k + 2 * n > virtual_samples) continue;
      DechirpResult d0{}, d1{}, sw1{}, sw2{};
      if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k, false,
                                 &d0, phase_cfo_hz, stats, true) ||
          !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k + n, false,
                                 &d1, phase_cfo_hz, stats, true) ||
          !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k - n, true,
                                 &sw2, phase_cfo_hz, stats, true) ||
          !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0_k - 2 * n, true,
                                 &sw1, phase_cfo_hz, stats, true))
        continue;
      const float score = d0.height + d1.height + sw1.height + sw2.height;
      if (score > best_score) {
        best_score = score;
        best_s0 = s0_k;
        best_cfo_chips = cfo_cand[k];
      }
    }
    if (best_score <= 0.0f || best_s0 < 3 * n) {
      start = cursor + n;
      continue;
    }

    // 3. Fine STO + CFO refinement right on the aligned (s0 - 3*n, s0) pair.
    size_t s0 = best_s0;
    DechirpResult up_ref{}, dn_ref{};
    if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0 - 3 * n, true,
                               &up_ref, phase_cfo_hz, stats, false) ||
        !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0, false,
                               &dn_ref, phase_cfo_hz, stats, false)) {
      start = cursor + n;
      continue;
    }
    const float u_ref = up_ref.peak_f / static_cast<float>(kFftPadding);
    const float d_ref = dn_ref.peak_f / static_cast<float>(kFftPadding);
    float cfo_chips = 0.5f * wrap_half(u_ref + d_ref, bins_f);
    if (fabsf(wrap_half(cfo_chips - best_cfo_chips, bins_f)) > 0.25f * bins_f) {
      cfo_chips = cfo_chips >= 0.0f ? (cfo_chips - 0.5f * bins_f) : (cfo_chips + 0.5f * bins_f);
    }
    const float sto_chips = wrap_half(u_ref - cfo_chips, bins_f);
    const int64_t refined_s0 = static_cast<int64_t>(s0) - llroundf(2.0f * sto_chips);
    if (refined_s0 < static_cast<int64_t>(3 * n) ||
        refined_s0 + static_cast<int64_t>(3 * n) >= static_cast<int64_t>(virtual_samples)) {
      if (stats != nullptr) stats->truncated = true;
      start = cursor + n;
      continue;
    }
    s0 = static_cast<size_t>(refined_s0);
    const float correction_cfo_hz = cfo_chips * static_cast<float>(bandwidth_hz) / bins_f;
    const float total_cfo_hz = phase_cfo_hz + correction_cfo_hz;

    // 4. Measure CFO-compensated preamble reference & decode sync word.
    DechirpResult ref_meas{};
    if (!measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0 - 3 * n, true,
                               &ref_meas, total_cfo_hz, stats, false, true)) {
      start = cursor + n;
      continue;
    }
    const float ref_peak_f = ref_meas.peak_f;
    uint8_t detected_sw = 0;
    {
      DechirpResult sw1_r{}, sw2_r{};
      if (measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0 - 2 * n, true,
                                &sw1_r, total_cfo_hz, stats, false) &&
          measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate, s0 - n, true,
                                &sw2_r, total_cfo_hz, stats, false)) {
        const uint16_t sw1 = wrap_symbol(
            peak_to_symbol_float(sw1_r.peak_f, ref_peak_f, fft_bins, bins), bins);
        const uint16_t sw2 = wrap_symbol(
            peak_to_symbol_float(sw2_r.peak_f, ref_peak_f, fft_bins, bins), bins);
        const uint8_t n1 = static_cast<uint8_t>(((sw1 + 4u) / 8u) & 0x0Fu);
        const uint8_t n2 = static_cast<uint8_t>(((sw2 + 4u) / 8u) & 0x0Fu);
        detected_sw = static_cast<uint8_t>((n1 << 4) | n2);
      }
    }
    if (config.sync_word != 0 && detected_sw != config.sync_word) {
      start = s0 + 2 * n;
      continue;
    }

    const size_t nominal_data_start =
        s0 + static_cast<size_t>(lroundf(2.25f * static_cast<float>(n)));
    if (stats != nullptr) stats->sync_cfo_millis += now_millis() - sync_started;

    // Base SFO in ppm: crystal RF CFO/freq plus any software LO ppm already applied to the tuner.
    const float base_sfo_ppm =
        (frequency_hz != 0 ? (total_cfo_hz * 1.0e6f / static_cast<float>(frequency_hz)) : 0.0f) +
        static_cast<float>(config.dongle_ppm);

    uint8_t payload_len = 0;
    uint8_t coding_rate = 0;
    bool has_crc = false;
    size_t data_start = 0;
    bool header_found = false;
    bool header_hit_eof = false;
    const uint32_t timing_started = now_millis();
    for (int radius = 0; radius <= kTimingSearchSamples && !header_found; ++radius) {
      const int directions = radius == 0 ? 1 : 2;
      for (int direction = 0; direction < directions && !header_found; ++direction) {
        const int adjustment = (direction == 0 ? radius : -radius) + timing_bias_snapshot;
        if ((adjustment < 0 && nominal_data_start < static_cast<size_t>(-adjustment)) ||
            (adjustment > 0 && nominal_data_start + static_cast<size_t>(adjustment) >= virtual_samples))
          continue;
        const size_t candidate = static_cast<size_t>(static_cast<int64_t>(nominal_data_start) + adjustment);
        if (candidate + 8 * n >= virtual_samples) {
          header_hit_eof = true;
          continue;
        }
        if (stats != nullptr) {
          ++stats->timing_offsets;
          ++stats->header_candidates;
        }
        bool candidate_ok = true;
        for (size_t i = 0; i < 8; ++i) {
          const float sfo_samples =
              -(static_cast<float>(i) + 5.25f) * static_cast<float>(n) * (base_sfo_ppm * 1.0e-6f);
          const int64_t sfo_i = llroundf(sfo_samples);
          const float frac_chips = 0.5f * (static_cast<float>(sfo_i) - sfo_samples);
          const int64_t sym_pos = static_cast<int64_t>(candidate) + static_cast<int64_t>(i * n) + sfo_i;
          DechirpResult hdr_r{};
          if (sym_pos < 0 ||
              !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate,
                                     static_cast<size_t>(sym_pos), true, &hdr_r,
                                     total_cfo_hz, stats, false)) {
            candidate_ok = false;
            break;
          }
          const float sym_f =
              peak_to_symbol_float(hdr_r.peak_f, ref_peak_f, fft_bins, bins) - frac_chips;
          symbols[i] = wrap_symbol(sym_f, bins);
        }
        if (candidate_ok && stats != nullptr) stats->symbols_processed += 8;
        if (candidate_ok && parse_raw_header(symbols, spreading_factor, &payload_len, &coding_rate,
                                             &has_crc)) {
          data_start = candidate;
          header_found = true;
          if (stats != nullptr && stats->trace_data_start == 0) {
            stats->trace_data_start = static_cast<uint32_t>(data_start);
            stats->trace_timing_adjustment = static_cast<int8_t>(adjustment);
            stats->trace_preamble_peak = ref_meas.peak;
          }
        }
        vTaskDelay(1);
      }
    }
    if (stats != nullptr) stats->timing_header_millis += now_millis() - timing_started;
    if (!header_found) {
      if (header_hit_eof && stats != nullptr) stats->truncated = true;
      if (stats != nullptr) ++stats->header_failures;
      start = cursor + n;
      continue;
    }
    const size_t count = symbol_count(payload_len, coding_rate, has_crc, spreading_factor, use_ldro);
    if (stats != nullptr) {
      stats->raw_cfo_tenths_hz = static_cast<int32_t>(lroundf(total_cfo_hz * 10.0f));
      stats->cfo_tenths_hz = static_cast<int32_t>(lroundf(correction_cfo_hz * 10.0f));
      if (config.trace && stats->trace_preprocess_count == 0) {
        const size_t trace_indices[] = {
            s0 - 3 * n, s0, data_start, data_start + 13 * n,
            data_start + 14 * n, data_start + 15 * n, data_start + 50 * n,
            data_start + (count - 1) * n,
        };
        for (size_t output_index : trace_indices) {
          if (output_index >= samples || stats->trace_preprocess_count >=
                                              std::size(stats->trace_preprocess)) continue;
          const uint64_t scaled = static_cast<uint64_t>(output_index) * sample_rate_sps;
          const size_t source_index = static_cast<size_t>(scaled / target_rate);
          if (source_index + 1 >= bytes / 2) continue;
          auto& point = stats->trace_preprocess[stats->trace_preprocess_count++];
          point.output_index = static_cast<uint32_t>(output_index);
          point.source_index = static_cast<uint32_t>(source_index);
          point.source_remainder = static_cast<uint32_t>(scaled % target_rate);
          std::memcpy(point.raw, cu8 + source_index * 2, sizeof(point.raw));
          point.filtered_valid = filtered_cu8 != nullptr && source_index >= resampled_samples &&
                                 source_index + 1 < filtered_samples;
          if (point.filtered_valid)
            std::memcpy(point.filtered, filtered_cu8 + source_index * 2,
                        sizeof(point.filtered));
          std::memcpy(point.resampled, decode_cu8 + output_index * 2,
                      sizeof(point.resampled));
        }
      }
    }
    if (count > kMaxSymbols || data_start + count * n > virtual_samples) {
      if (stats != nullptr) stats->truncated = true;
      start = cursor + n;
      continue;
    }
    uint16_t header_symbols[8]{};
    std::memcpy(header_symbols, symbols, sizeof(header_symbols));
    auto* recovery_alternates = g_scratch.recovery_alternates;
    size_t recovery_alternate_count = 0;
    bool crc_ok = false;
    bool recovery_exhausted = false;
    uint32_t recovery_candidates_tested = 0;
    constexpr int kAlignShifts[5] = {0, 1, -1, 2, -2};
    for (int align = 0; align < 5 && !crc_ok; ++align) {
      const int64_t align_start = static_cast<int64_t>(data_start) + kAlignShifts[align];
      if (align_start < 0) continue;
      if (align != 0) recovery_exhausted = false;
      for (int16_t payload_clock_ppm : kPayloadClockPpm) {
        if (crc_ok || recovery_exhausted) break;
        if (align != 0 && payload_clock_ppm != 0) break;
        if (stats != nullptr) {
          ++stats->clock_hypotheses;
          ++stats->payload_candidates;
          if (payload_clock_ppm == 0) ++stats->cfo_hypotheses;
        }
        const float eff_sfo_ppm = base_sfo_ppm + static_cast<float>(payload_clock_ppm);
        std::memcpy(symbols, header_symbols, sizeof(header_symbols));
        bool symbols_ok = true;
        double snr_linear_sum = ref_meas.snr_linear > 0.0f ? static_cast<double>(ref_meas.snr_linear) : 0.0;
        size_t snr_samples = ref_meas.snr_linear > 0.0f ? 1u : 0u;
        const bool collect_snr = (align == 0 && payload_clock_ppm == 0);
        const uint32_t symbols_started = now_millis();
        for (size_t i = 8; i < count; ++i) {
          const float sfo_samples =
              -(static_cast<float>(i) + 5.25f) * static_cast<float>(n) * (eff_sfo_ppm * 1.0e-6f);
          const int64_t sfo_i = llroundf(sfo_samples);
          const float frac_chips = 0.5f * (static_cast<float>(sfo_i) - sfo_samples);
          const int64_t symbol_start = align_start + static_cast<int64_t>(i * n) + sfo_i;
          DechirpResult sym_r{};
          if (symbol_start < 0 ||
              !measured_dechirp_peak(decode_cu8, samples, decode_rate, decode_rate,
                                     static_cast<size_t>(symbol_start), true, &sym_r,
                                     total_cfo_hz, stats, false, collect_snr)) {
            symbols_ok = false;
            break;
          }
          const float sym_f =
              peak_to_symbol_float(sym_r.peak_f, ref_peak_f, fft_bins, bins) - frac_chips;
          symbols[i] = wrap_symbol(sym_f, bins);
          if (collect_snr && sym_r.snr_linear > 0.0f) {
            snr_linear_sum += static_cast<double>(sym_r.snr_linear);
            ++snr_samples;
          }
          if (align == 0 && payload_clock_ppm == 0 &&
              recovery_alternate_count < kRecoveryAlternateCapacity) {
            recovery_alternates[recovery_alternate_count++] = find_symbol_alternate(
                static_cast<uint16_t>(i), sym_r.peak, symbols[i], ref_peak_f, frac_chips,
                fft_bins, bins);
          }
          if (config.trace && align == 0 && payload_clock_ppm == 0 &&
              (i == 13 || i == 14 || i == 15 || i == 50 || i + 1 == count))
            record_fft_trace(stats, static_cast<uint16_t>(i), sym_r.peak, fft_bins);
        }
        if (stats != nullptr) {
          stats->payload_symbols_millis += now_millis() - symbols_started;
          if (symbols_ok) stats->symbols_processed += static_cast<uint32_t>(count - 8);
        }
        if (stats != nullptr && config.trace && stats->trace_alternate_count == 0 && symbols_ok) {
          stats->trace_alternate_count = static_cast<uint8_t>(
              std::min(recovery_alternate_count, std::size(stats->trace_alternates)));
          for (size_t i = 0; i < stats->trace_alternate_count; ++i) {
            const auto& source = recovery_alternates[i];
            stats->trace_alternates[i] = {
                source.symbol_index, source.alternate_symbol, source.ratio_milli};
            g_scratch.trace_alternate_metrics[i] = source;
          }
          stats->trace_alternate_metrics = g_scratch.trace_alternate_metrics;
        }
        if (stats != nullptr && config.trace && stats->trace_symbol_count == 0 && symbols_ok) {
          stats->trace_symbol_count =
              static_cast<uint16_t>(std::min(count, std::size(stats->trace_symbols)));
          std::memcpy(stats->trace_symbols, symbols,
                      stats->trace_symbol_count * sizeof(stats->trace_symbols[0]));
        }
        uint8_t decoded[kMaxBytes]{};
        size_t decoded_size = 0;
        const uint32_t payload_decode_started = now_millis();
        const bool payload_decoded = symbols_ok &&
            decode_symbols(symbols, count, spreading_factor, use_ldro, decoded, &decoded_size,
                           &crc_ok, stats);
        if (payload_decoded && !crc_ok && align == 0 && payload_clock_ppm == 0) {
          if (stats != nullptr) {
            ++stats->recovery_attempted;
            stats->recovery_symbols_considered +=
                static_cast<uint32_t>(recovery_alternate_count);
          }
          const size_t changed = apply_lower_alternates(
              symbols, count, recovery_alternates, recovery_alternate_count, bins);
          if (changed != 0 && recovery_budget_available(recovery_candidates_tested)) {
            ++recovery_candidates_tested;
            if (stats != nullptr) ++stats->recovery_candidates_tested;
            decode_symbols(symbols, count, spreading_factor, use_ldro, decoded, &decoded_size,
                           &crc_ok, stats);
            if (crc_ok && stats != nullptr) ++stats->recovery_success;
          }
          if (!crc_ok) {
            recovery_exhausted = true;
            if (stats != nullptr) stats->recovery_exhausted = true;
          }
        }
        if (stats != nullptr)
          stats->payload_decode_millis += now_millis() - payload_decode_started;
        if (payload_decoded && crc_ok) {
          if (stats != nullptr) {
            ++stats->crc_ok;
            stats->clock_skew_ppm = payload_clock_ppm;
            stats->align_shift = static_cast<int8_t>(kAlignShifts[align]);
          }
          Packet packet{};
          packet.cfo_tenths_hz = static_cast<int32_t>(lroundf(total_cfo_hz * 10.0f));
          packet.coding_rate = coding_rate;
          packet.sync_word = detected_sw;
          packet.ldro = use_ldro;
          if (snr_samples > 0) {
            const double mean_snr = std::max(snr_linear_sum / static_cast<double>(snr_samples), 1.0e-4);
            const float snr_db = std::clamp(static_cast<float>(10.0 * std::log10(mean_snr)), -25.0f, 40.0f);
            packet.snr_tenths = static_cast<int16_t>(lroundf(snr_db * 10.0f));
          }
          packet.signal_tenths = compute_signal_dbfs_tenths(
              decode_cu8, samples, static_cast<size_t>(align_start), count * n);
          const uint32_t mesh_started = now_millis();
          const bool mesh_decoded = decode_mesh(decoded, decoded_size, config, &packet);
          if (stats != nullptr) stats->mesh_millis += now_millis() - mesh_started;
          if (mesh_decoded) {
            packets[found++] = packet;
            if (stats != nullptr && packet.encrypted) ++stats->encrypted;
          }
        }
      }
    }  // align
    if (!crc_ok && stats != nullptr) ++stats->crc_failures;
    start = data_start + count * n;
  }
  if (stats != nullptr) {
    stats->ready = true;
    stats->decode_millis = now_millis() - started;
  }
  return found;
}

static size_t decode_capture_impl(const uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                      uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t frequency_hz,
                      const Config& config, Packet* packets, size_t packet_capacity, Stats* stats,
                      bool preprocessed) {
  const uint32_t started = now_millis();
  uint32_t candidate_millis = 0;
  Stats prior_profile{};
  if (config.candidate_samples != 0 && config.candidate_samples < bytes / 2) {
    Stats candidate{};
    const size_t candidate_bytes = config.candidate_samples * 2;
    const size_t found = decode_capture_pass(cu8, candidate_bytes, sample_rate_sps,
                                             spreading_factor, bandwidth_hz, frequency_hz,
                                             config, packets, packet_capacity, &candidate, 0.0f, preprocessed);
    candidate.candidate_passes = 1;
    candidate.candidate_truncated = candidate.truncated;
    candidate_millis = now_millis() - started;
    if (candidate_is_conclusive(found, candidate)) {
      candidate.candidate_accepted = true;
      if (stats != nullptr) {
        *stats = candidate;
        stats->candidate_millis = candidate_millis;
        stats->decode_millis = now_millis() - started;
      }
      return found;
    }
    candidate.candidate_rejected = true;
    candidate.full_fallbacks = 1;
    merge_profile(&prior_profile, candidate);
  }
  Stats raw{};
  Stats* first = stats != nullptr ? stats : &raw;
  const size_t found = decode_capture_pass(cu8, bytes, sample_rate_sps, spreading_factor,
                                           bandwidth_hz, frequency_hz, config, packets,
                                           packet_capacity, first, 0.0f, preprocessed);
  ++first->full_capture_passes;
  merge_profile(first, prior_profile);
  first->candidate_millis = candidate_millis;
  if (found != 0 || first->crc_ok != 0 || first->recovery_exhausted ||
      std::abs(first->raw_cfo_tenths_hz) <= 5) {
    first->decode_millis = now_millis() - started;
    return found;
  }
  Stats corrected{};
  const size_t retried = decode_capture_pass(cu8, bytes, sample_rate_sps, spreading_factor,
                                             bandwidth_hz, frequency_hz, config, packets,
                                             packet_capacity, &corrected,
                                             static_cast<float>(first->raw_cfo_tenths_hz) / 10.0f,
                                             preprocessed);
  corrected.full_capture_passes = 1;
  corrected.cfo_retry_passes = 1;
  merge_profile(&corrected, *first);
  corrected.decode_millis = now_millis() - started;
  corrected.candidate_millis = candidate_millis;
  if (stats != nullptr) *stats = corrected;
  return retried;
}

size_t decode_capture(const uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                      uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t frequency_hz,
                      const Config& config, Packet* packets, size_t packet_capacity, Stats* stats) {
  return decode_capture_impl(cu8, bytes, sample_rate_sps, spreading_factor, bandwidth_hz,
                             frequency_hz, config, packets, packet_capacity, stats, false);
}

size_t decode_capture_in_place(uint8_t* cu8, size_t bytes, uint32_t sample_rate_sps,
                               uint8_t spreading_factor, uint32_t bandwidth_hz, uint32_t frequency_hz,
                               const Config& config, Packet* packets, size_t packet_capacity, Stats* stats) {
  const uint32_t started = now_millis();
  if (cu8 == nullptr || (bytes & 1u) != 0 || packets == nullptr || packet_capacity == 0 ||
      config.trace || sample_rate_sps == 0 || spreading_factor < kMinSf ||
      spreading_factor > kMaxSf || bandwidth_hz < kMinBandwidthHz ||
      bandwidth_hz > kMaxBandwidthHz) return 0;
  const uint32_t target_rate = bandwidth_hz * 2u;
  const uint8_t* processed = nullptr;
  size_t samples = 0;
  const bool upsampling = target_rate > sample_rate_sps;
  if (!compact_preprocess_capture(cu8, bytes / 2, sample_rate_sps, target_rate, bandwidth_hz,
                                  &processed, &samples, upsampling ? nullptr : cu8)) {
    if (stats != nullptr) stats->workspace_failed = true;
    return 0;
  }
  const uint32_t preprocess_millis = now_millis() - started;
  Config converted = config;
  converted.candidate_samples = static_cast<size_t>(
      static_cast<uint64_t>(config.candidate_samples) * target_rate / sample_rate_sps);
  const size_t found = decode_capture_impl(processed, samples * 2, target_rate,
      spreading_factor, bandwidth_hz, frequency_hz, converted, packets, packet_capacity, stats, true);
  if (upsampling) release_capture_workspace();
  if (stats != nullptr) {
    stats->filter_millis += preprocess_millis;
    stats->decode_millis = now_millis() - started;
  }
  return found;
}

bool self_check() {
  if (!recovery_budget_available(0) || recovery_budget_available(1)) return false;
  if (!auto_ldro_for(12, 125000) || !auto_ldro_for(11, 125000) || !auto_ldro_for(12, 250000) ||
      !auto_ldro_for(8, 15625) || auto_ldro_for(11, 250000) || auto_ldro_for(7, 15625))
    return false;
  if (symbol_count(30, 1, true, 11, false) != 38 || symbol_count(30, 4, true, 11, true) != 64 ||
      symbol_count(255, 4, true, 7, true) != 832)
    return false;
  if (gray_code(1, 0, 11, false) != 0 || gray_code(5, 0, 11, false) != 1 ||
      gray_code(1, 10, 11, true) != 0 || gray_code(5, 10, 11, true) != 1)
    return false;
  BiquadSection filter_check[2]{};
  if (!design_butterworth_4th(960000, 187500.0f, filter_check) ||
      design_butterworth_4th(500000, 250000.0f, filter_check))
    return false;
  Scratch failed_scratch{};
  g_failed_allocation_calls = 0;
  g_failed_allocation_caps = 0;
  if (allocate_fixed_scratch(&failed_scratch, fail_scratch_allocation) ||
      g_failed_allocation_calls != 1 ||
      g_failed_allocation_caps != (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) ||
      failed_scratch.task != nullptr || failed_scratch.fft != nullptr ||
      failed_scratch.downchirp != nullptr || failed_scratch.symbols != nullptr ||
      failed_scratch.gray != nullptr ||
      failed_scratch.twiddle != nullptr || failed_scratch.recovery_alternates != nullptr ||
      failed_scratch.trace_alternate_metrics != nullptr)
    return false;
  Stats first_profile{};
  first_profile.fft_calls = 2;
  first_profile.full_capture_passes = 1;
  Stats second_profile{};
  second_profile.fft_calls = 3;
  second_profile.full_capture_passes = 1;
  second_profile.cfo_retry_passes = 1;
  merge_profile(&second_profile, first_profile);
  if (second_profile.fft_calls != 5 || second_profile.full_capture_passes != 2 ||
      second_profile.cfo_retry_passes != 1) return false;
  const uint8_t encrypted[] = {
      0x6a, 0x92, 0x18, 0x55, 0xb8, 0x20, 0x6a, 0x22, 0xd1, 0x09, 0x1b, 0xd4,
      0x70, 0x27, 0xbb, 0xef, 0xdd, 0x21, 0x0f, 0x46, 0x25, 0x82, 0xf3, 0x51,
      0xbd, 0xf0, 0xcc, 0x66, 0x48, 0x6d, 0x8c,
  };
  uint8_t plain[sizeof(encrypted)]{};
  if (!decrypt_ctr(encrypted, sizeof(encrypted), kDefaultPsk, sizeof(kDefaultPsk),
                   0xA1B2C3D4, 0x10203040, plain) ||
      std::memcmp(plain, "\x08\x01\x12\x1bOrcSDR Meshtastic self-test", sizeof(plain)) != 0)
    return false;
  const uint8_t telemetry[] = {0x12, 0x07, 0x08, 0x51, 0x15, 0x0a, 0xd7, 0x83, 0x40};
  char summary[48]{};
  uint8_t battery_pct = UINT8_MAX;
  summarize_telemetry(telemetry, sizeof(telemetry), summary, sizeof(summary), &battery_pct);
  Packet node{};
  const uint8_t node_info[] = {0x12, 0x0e, 'h', 'a', 'r', 'd', 'c', 'o', 'r', 'e', '_',
                               'T', 'b', 'e', 'a', 'm', 0x1a, 0x04, 'H', 'c', 'M', 'e'};
  parse_node_info(node_info, sizeof(node_info), &node);
  const float sf11_skew_100ppm = static_cast<float>(1u << 12) * 100.0f / 1000000.0f;
  Stats truncated_candidate{};
  truncated_candidate.preambles = 1;
  truncated_candidate.truncated = true;
  Stats complete_candidate{};
  complete_candidate.preambles = 1;
  uint16_t alternate_symbols[] = {5, 7, 0};
  const SymbolAlternateMetric alternates[] = {
      {0, 4, 1005}, {1, 8, 1005}, {2, 2047, 1005},
  };
  if (apply_lower_alternates(alternate_symbols, std::size(alternate_symbols), alternates,
                             std::size(alternates), 2048) != 2 ||
      alternate_symbols[0] != 4 || alternate_symbols[1] != 7 ||
      alternate_symbols[2] != 2047) return false;
  return battery_pct == 81 && std::strstr(summary, "81%") != nullptr &&
         std::strstr(summary, "4.12V") != nullptr &&
         std::strcmp(node.long_name, "hardcore_Tbeam") == 0 &&
         std::strcmp(node.short_name, "HcMe") == 0 &&
         std::fabs(sf11_skew_100ppm - 0.4096f) < 0.0001f &&
         !candidate_is_conclusive(0, truncated_candidate) &&
         candidate_is_conclusive(0, complete_candidate);
}

}  // namespace orcsdr::lora_native
