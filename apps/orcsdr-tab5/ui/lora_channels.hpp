#pragma once

#include <cstddef>
#include <cstdint>

namespace orcsdr {
class NvsStore;
}
namespace orcsdr::storage {
class FileSystem;
}

namespace orcsdr::lora_channels {

constexpr size_t kMaxChannels = 8;
constexpr uint32_t kSchemaVersion = 1;
constexpr char kConfigPath[] = "/orcsdr/lora_channels.cfg";

enum class Role : uint8_t {
  disabled = 0,
  primary = 1,
  secondary = 2,
};

enum class PskKind : uint8_t {
  none = 0,        // Unencrypted (AA== / NONE)
  short_byte = 1,  // 1-byte Meshtastic PSK alias 0x01..0xFF (AQ==, EQ==, ...)
  inherit = 2,     // Secondary borrows Primary channel #0 key (Channels.cpp empty PSK)
  custom = 3,      // 16-byte AES-128 or 32-byte AES-256 key
};

struct ChannelEntry {
  Role role = Role::disabled;
  char name[16]{};  // Empty on primary => active preset display name (e.g. "LiteFast", "LongFast")
  PskKind psk_kind = PskKind::short_byte;
  uint8_t short_byte = 1;  // 1 = AQ== (defaultpsk), 2..255 = defaultpsk with last byte bumped
  uint8_t custom_key[32]{};
  uint8_t custom_len = 0;  // 16 or 32 when psk_kind == custom
};

struct Table {
  ChannelEntry channels[kMaxChannels]{};
};

struct ResolvedChannel {
  uint8_t index = 0;
  Role role = Role::disabled;
  uint8_t hash = 0;
  uint8_t key[32]{};
  uint8_t key_len = 0;  // 0 (plaintext), 16 (AES-128), or 32 (AES-256)
  char effective_name[24]{};
};

enum class LoadResult : uint8_t { ok, missing, io_error, invalid };

// Pure Meshtastic wire-protocol primitives (matching meshtastic/firmware src/mesh/Channels.cpp).
uint8_t xor_hash(const uint8_t* data, size_t len);
size_t encode_base64(const uint8_t* input, size_t input_len, char* out, size_t out_size);
bool decode_base64(const char* input, uint8_t* out, size_t out_cap, size_t* out_len);

bool parse_psk(const char* text, bool allow_inherit, PskKind* out_kind, uint8_t* out_short_byte,
               uint8_t out_custom[32], uint8_t* out_custom_len);
void format_psk_config(const ChannelEntry& entry, char* out, size_t out_size);
void format_psk_summary(const ChannelEntry& entry, char* out, size_t out_size);

const char* effective_name(const ChannelEntry& entry, const char* primary_fallback_name);
bool resolve_channel(const Table& table, size_t index, const char* primary_fallback_name,
                     ResolvedChannel* out);
size_t resolve_all(const Table& table, const char* primary_fallback_name,
                   ResolvedChannel out[kMaxChannels]);

// Pure config file parser/formatter (for /orcsdr/lora_channels.cfg and host unit tests).
Table make_default_table();
bool parse_config_text(const char* text, const ChannelEntry& fallback_primary, Table* out,
                       char* error = nullptr, size_t error_size = 0);
size_t format_config_text(const Table& table, char* out, size_t out_size);

// SD card load/save using atomic .part -> verify -> .bak -> rename (mirrors fm_config).
LoadResult load_file(storage::FileSystem& fs, const char* path,
                     const ChannelEntry& fallback_primary, Table* out, char* error = nullptr,
                     size_t error_size = 0);
bool save_file(storage::FileSystem& fs, const Table& table, char* error = nullptr,
               size_t error_size = 0);

// Thread-safe runtime store + NVS persistence (ch0 mirrors lora_channel_control; ch1..7 in NVS).
Table snapshot();
ChannelEntry channel_at(size_t index);
size_t enabled_count();
bool sd_synced();
void set_sd_synced(bool synced);

void sync_primary_from_parts(const char* name, PskKind kind, uint8_t short_byte,
                             const uint8_t custom_key[32], uint8_t custom_len);
bool set_table(const Table& table, NvsStore* store = nullptr);
bool set_channel(size_t index, const char* name, const char* psk_text, NvsStore* store = nullptr);
bool set_channel_name(size_t index, const char* name, NvsStore* store = nullptr);
bool set_channel_psk(size_t index, const char* psk_text, NvsStore* store = nullptr);
bool cycle_channel_psk_quick(size_t index, NvsStore* store = nullptr);
bool add_secondary(size_t index, const char* name, const char* psk_text, NvsStore* store = nullptr);
bool delete_secondary(size_t index, NvsStore* store = nullptr);

void load_nvs(NvsStore& store);
bool save_nvs(NvsStore& store);

bool self_check();

}  // namespace orcsdr::lora_channels
