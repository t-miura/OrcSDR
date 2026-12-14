#include "lora_channels.hpp"

#include "nvs_store.hpp"
#include "orcsdr_storage.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace orcsdr::lora_channels {
namespace {

// Canonical Meshtastic defaultpsk from meshtastic/firmware src/mesh/Channels.h:170.
constexpr uint8_t kDefaultPsk[16] = {
    0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59,
    0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01,
};

constexpr char kBase64Alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::mutex g_mutex;
Table g_table = make_default_table();
bool g_sd_synced = false;

void set_error(char* error, size_t size, const char* message) {
  if (error != nullptr && size > 0) std::snprintf(error, size, "%s", message);
}

char* trim_inplace(char* s) {
  while (*s && std::isspace(static_cast<unsigned char>(*s))) ++s;
  char* end = s + std::strlen(s);
  while (end > s && std::isspace(static_cast<unsigned char>(end[-1]))) --end;
  *end = '\0';
  return s;
}

bool iequals(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) return false;
  while (*a && *b) {
    if (std::tolower(static_cast<unsigned char>(*a)) !=
        std::tolower(static_cast<unsigned char>(*b)))
      return false;
    ++a;
    ++b;
  }
  return *a == '\0' && *b == '\0';
}

int hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}

int base64_val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return 26 + (c - 'a');
  if (c >= '0' && c <= '9') return 52 + (c - '0');
  if (c == '+' || c == '-') return 62;
  if (c == '/' || c == '_') return 63;
  return -1;
}

void copy_name(char (&dst)[16], const char* src) {
  if (src == nullptr) {
    dst[0] = '\0';
    return;
  }
  // Preserve valid UTF-8 sequences while stripping control characters and newlines.
  size_t out = 0;
  for (size_t i = 0; src[i] != '\0' && out + 1 < sizeof(dst); ++i) {
    const unsigned char ch = static_cast<unsigned char>(src[i]);
    if (ch < 0x20u || ch == 0x7fu) continue;
    dst[out++] = static_cast<char>(ch);
  }
  // Avoid leaving an incomplete trailing UTF-8 multibyte sequence at the truncation boundary.
  while (out > 0 && (static_cast<unsigned char>(dst[out - 1]) & 0xC0u) == 0x80u) {
    size_t start = out - 1;
    while (start > 0 && (static_cast<unsigned char>(dst[start]) & 0xC0u) == 0x80u) --start;
    const unsigned char lead = static_cast<unsigned char>(dst[start]);
    size_t expected = 1;
    if ((lead & 0xE0u) == 0xC0u) expected = 2;
    else if ((lead & 0xF0u) == 0xE0u) expected = 3;
    else if ((lead & 0xF8u) == 0xF0u) expected = 4;
    if (out - start < expected) out = start;
    else break;
  }
  if (out > 0) {
    const unsigned char lead = static_cast<unsigned char>(dst[out - 1]);
    if (lead >= 0xC0u) --out;  // Lone multibyte lead byte at the very end.
  }
  dst[out] = '\0';
}

void sanitize_entry(size_t index, ChannelEntry* entry) {
  if (entry == nullptr) return;
  if (index == 0) {
    entry->role = Role::primary;
    if (entry->psk_kind == PskKind::inherit) {
      entry->psk_kind = PskKind::none;
      entry->short_byte = 0;
    }
  } else {
    if (entry->role == Role::primary) entry->role = Role::secondary;
  }
  if (entry->psk_kind == PskKind::short_byte && entry->short_byte == 0) {
    entry->psk_kind = PskKind::none;
  }
  if (entry->psk_kind == PskKind::custom && entry->custom_len != 16 && entry->custom_len != 32) {
    entry->psk_kind = PskKind::none;
    entry->custom_len = 0;
  }
}

void expand_raw_key(const ChannelEntry& entry, uint8_t out_key[32], uint8_t* out_len) {
  std::memset(out_key, 0, 32);
  *out_len = 0;
  switch (entry.psk_kind) {
    case PskKind::none:
      return;
    case PskKind::short_byte:
      if (entry.short_byte == 0) return;
      std::memcpy(out_key, kDefaultPsk, sizeof(kDefaultPsk));
      // Channels.cpp:286: *last = *last + pskIndex - 1 (defaultpsk[15] == 0x01)
      out_key[15] = static_cast<uint8_t>(kDefaultPsk[15] + entry.short_byte - 1u);
      *out_len = sizeof(kDefaultPsk);
      return;
    case PskKind::custom:
      if (entry.custom_len == 16 || entry.custom_len == 32) {
        std::memcpy(out_key, entry.custom_key, entry.custom_len);
        *out_len = entry.custom_len;
      }
      return;
    case PskKind::inherit:
      return;
  }
}

bool save_nvs_locked(const Table& table, NvsStore& store) {
  bool ok = true;
  uint8_t mask = 0;
  for (size_t i = 1; i < kMaxChannels; ++i) {
    const auto& ch = table.channels[i];
    char key_n[12], key_m[12], key_s[12], key_k[12];
    std::snprintf(key_n, sizeof(key_n), "lch%u_n", static_cast<unsigned>(i));
    std::snprintf(key_m, sizeof(key_m), "lch%u_m", static_cast<unsigned>(i));
    std::snprintf(key_s, sizeof(key_s), "lch%u_s", static_cast<unsigned>(i));
    std::snprintf(key_k, sizeof(key_k), "lch%u_k", static_cast<unsigned>(i));
    if (ch.role == Role::secondary) {
      mask |= static_cast<uint8_t>(1u << i);
      ok &= store.put_string(key_n, ch.name);
      ok &= store.put_u8(key_m, static_cast<uint8_t>(ch.psk_kind));
      ok &= store.put_u8(key_s, ch.short_byte);
      if (ch.psk_kind == PskKind::custom && (ch.custom_len == 16 || ch.custom_len == 32)) {
        ok &= store.put_bytes(key_k, ch.custom_key, ch.custom_len);
      } else {
        store.remove(key_k);
      }
    } else {
      store.remove(key_n);
      store.remove(key_m);
      store.remove(key_s);
      store.remove(key_k);
    }
  }
  ok &= store.put_u8("lch_mask", mask);
  return ok;
}

}  // namespace

uint8_t xor_hash(const uint8_t* data, size_t len) {
  uint8_t code = 0;
  if (data == nullptr) return 0;
  for (size_t i = 0; i < len; ++i) code ^= data[i];
  return code;
}

size_t encode_base64(const uint8_t* input, size_t input_len, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return 0;
  const size_t needed = ((input_len + 2u) / 3u) * 4u;
  if (needed + 1u > out_size) {
    out[0] = '\0';
    return 0;
  }
  size_t pos = 0;
  for (size_t i = 0; i < input_len; i += 3) {
    const uint32_t b0 = input[i];
    const bool has1 = (i + 1) < input_len;
    const bool has2 = (i + 2) < input_len;
    const uint32_t b1 = has1 ? input[i + 1] : 0u;
    const uint32_t b2 = has2 ? input[i + 2] : 0u;
    const uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
    out[pos++] = kBase64Alphabet[(triple >> 18) & 0x3Fu];
    out[pos++] = kBase64Alphabet[(triple >> 12) & 0x3Fu];
    out[pos++] = has1 ? kBase64Alphabet[(triple >> 6) & 0x3Fu] : '=';
    out[pos++] = has2 ? kBase64Alphabet[triple & 0x3Fu] : '=';
  }
  out[pos] = '\0';
  return pos;
}

bool decode_base64(const char* input, uint8_t* out, size_t out_cap, size_t* out_len) {
  if (input == nullptr || out == nullptr || out_len == nullptr) return false;
  uint32_t accum = 0;
  int bits = 0;
  size_t written = 0;
  bool saw_pad = false;
  for (const char* p = input; *p != '\0'; ++p) {
    if (std::isspace(static_cast<unsigned char>(*p))) continue;
    if (*p == '=') {
      saw_pad = true;
      continue;
    }
    if (saw_pad) return false;
    const int val = base64_val(*p);
    if (val < 0) return false;
    accum = (accum << 6) | static_cast<uint32_t>(val);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (written >= out_cap) return false;
      out[written++] = static_cast<uint8_t>((accum >> bits) & 0xFFu);
    }
  }
  *out_len = written;
  return true;
}

bool parse_psk(const char* text, bool allow_inherit, PskKind* out_kind, uint8_t* out_short_byte,
               uint8_t out_custom[32], uint8_t* out_custom_len) {
  if (text == nullptr || out_kind == nullptr || out_short_byte == nullptr ||
      out_custom == nullptr || out_custom_len == nullptr)
    return false;
  char buf[96]{};
  std::snprintf(buf, sizeof(buf), "%s", text);
  char* s = trim_inplace(buf);

  std::memset(out_custom, 0, 32);
  *out_custom_len = 0;
  *out_short_byte = 0;

  if (*s == '\0') {
    *out_kind = allow_inherit ? PskKind::inherit : PskKind::none;
    return true;
  }
  if (iequals(s, "inherit") || iequals(s, "primary")) {
    if (!allow_inherit) return false;
    *out_kind = PskKind::inherit;
    return true;
  }
  if (iequals(s, "none") || iequals(s, "plain") || iequals(s, "off") ||
      std::strcmp(s, "AA==") == 0 || std::strcmp(s, "0") == 0) {
    *out_kind = PskKind::none;
    return true;
  }
  if (iequals(s, "default") || std::strcmp(s, "AQ==") == 0 || std::strcmp(s, "1") == 0) {
    *out_kind = PskKind::short_byte;
    *out_short_byte = 1;
    return true;
  }
  if ((std::strncmp(s, "simple:", 7) == 0 || std::strncmp(s, "SIMPLE:", 7) == 0 ||
       std::strncmp(s, "simple", 6) == 0 || std::strncmp(s, "SIMPLE", 6) == 0) &&
      (s[6] == ':' || std::isdigit(static_cast<unsigned char>(s[6])))) {
    const char* num = s[6] == ':' ? s + 7 : s + 6;
    char* end = nullptr;
    const unsigned long id = std::strtoul(num, &end, 10);
    if (end == num || *end != '\0' || id > 255ul) return false;
    if (id == 0) {
      *out_kind = PskKind::none;
    } else {
      *out_kind = PskKind::short_byte;
      *out_short_byte = static_cast<uint8_t>(id);
    }
    return true;
  }

  // Raw hex: optional 0x prefix; 2 chars = 1-byte short key, 4..64 even chars = custom key.
  const bool explicit_hex = (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'));
  const char* hex = explicit_hex ? s + 2 : s;
  const size_t hex_len = std::strlen(hex);
  if ((explicit_hex && hex_len >= 2 && (hex_len & 1u) == 0 && hex_len <= 64) ||
      hex_len == 32 || hex_len == 64) {
    uint8_t decoded[32]{};
    bool all_hex = true;
    for (size_t i = 0; i < hex_len / 2; ++i) {
      const int hi = hex_nibble(hex[i * 2]);
      const int lo = hex_nibble(hex[i * 2 + 1]);
      if (hi < 0 || lo < 0) {
        all_hex = false;
        break;
      }
      decoded[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    if (all_hex) {
      const size_t bytes = hex_len / 2;
      if (bytes == 1) {
        if (decoded[0] == 0) {
          *out_kind = PskKind::none;
        } else {
          *out_kind = PskKind::short_byte;
          *out_short_byte = decoded[0];
        }
        return true;
      }
      *out_kind = PskKind::custom;
      std::memcpy(out_custom, decoded, bytes);
      // Match Meshtastic Channels.cpp:288-298 zero-padding rules for short keys.
      *out_custom_len = bytes <= 16 ? 16 : 32;
      return true;
    }
  }

  // Base64 (1-byte shorthand like "AQ==", "EQ==", or 2..32 byte custom key).
  uint8_t decoded[32]{};
  size_t dlen = 0;
  if (!decode_base64(s, decoded, sizeof(decoded), &dlen) || dlen == 0) return false;
  if (dlen == 1) {
    if (decoded[0] == 0) {
      *out_kind = PskKind::none;
    } else {
      *out_kind = PskKind::short_byte;
      *out_short_byte = decoded[0];
    }
    return true;
  }
  *out_kind = PskKind::custom;
  std::memcpy(out_custom, decoded, dlen);
  *out_custom_len = dlen <= 16 ? 16 : 32;
  return true;
}

void format_psk_config(const ChannelEntry& entry, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return;
  switch (entry.psk_kind) {
    case PskKind::none:
      std::snprintf(out, out_size, "NONE");
      return;
    case PskKind::inherit:
      std::snprintf(out, out_size, "INHERIT");
      return;
    case PskKind::short_byte: {
      const uint8_t b = entry.short_byte;
      encode_base64(&b, 1, out, out_size);
      return;
    }
    case PskKind::custom:
      if (entry.custom_len == 16 || entry.custom_len == 32) {
        encode_base64(entry.custom_key, entry.custom_len, out, out_size);
      } else {
        std::snprintf(out, out_size, "NONE");
      }
      return;
  }
}

void format_psk_summary(const ChannelEntry& entry, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return;
  switch (entry.psk_kind) {
    case PskKind::none:
      std::snprintf(out, out_size, "NONE");
      return;
    case PskKind::inherit:
      std::snprintf(out, out_size, "INHERIT (CH0)");
      return;
    case PskKind::short_byte: {
      char b64[8]{};
      const uint8_t b = entry.short_byte;
      encode_base64(&b, 1, b64, sizeof(b64));
      if (b == 1) {
        std::snprintf(out, out_size, "DEFAULT (AQ==)");
      } else {
        std::snprintf(out, out_size, "%s (#%u)", b64, static_cast<unsigned>(b));
      }
      return;
    }
    case PskKind::custom:
      if (entry.custom_len == 16 || entry.custom_len == 32) {
        std::snprintf(out, out_size, "AES-%u %02X%02X..%02X",
                      static_cast<unsigned>(entry.custom_len * 8u),
                      static_cast<unsigned>(entry.custom_key[0]),
                      static_cast<unsigned>(entry.custom_key[1]),
                      static_cast<unsigned>(entry.custom_key[entry.custom_len - 1]));
      } else {
        std::snprintf(out, out_size, "NONE");
      }
      return;
  }
}

const char* effective_name(const ChannelEntry& entry, const char* primary_fallback_name) {
  if (entry.name[0] != '\0') return entry.name;
  if (primary_fallback_name != nullptr && primary_fallback_name[0] != '\0')
    return primary_fallback_name;
  return "LongFast";
}

bool resolve_channel(const Table& table, size_t index, const char* primary_fallback_name,
                     ResolvedChannel* out) {
  if (index >= kMaxChannels || out == nullptr) return false;
  const auto& entry = table.channels[index];
  if (entry.role == Role::disabled) return false;

  *out = ResolvedChannel{};
  out->index = static_cast<uint8_t>(index);
  out->role = entry.role;
  const char* name = effective_name(entry, primary_fallback_name);
  std::snprintf(out->effective_name, sizeof(out->effective_name), "%s", name);

  if (entry.psk_kind == PskKind::inherit && index != 0 &&
      table.channels[0].role != Role::disabled) {
    expand_raw_key(table.channels[0], out->key, &out->key_len);
  } else {
    expand_raw_key(entry, out->key, &out->key_len);
  }

  // Matches Channels::hashFor(): xorHash(name) ^ xorHash(expandedKey)
  uint8_t h = xor_hash(reinterpret_cast<const uint8_t*>(out->effective_name),
                       std::strlen(out->effective_name));
  h ^= xor_hash(out->key, out->key_len);
  out->hash = h;
  return true;
}

size_t resolve_all(const Table& table, const char* primary_fallback_name,
                   ResolvedChannel out[kMaxChannels]) {
  size_t count = 0;
  for (size_t i = 0; i < kMaxChannels; ++i) {
    if (resolve_channel(table, i, primary_fallback_name, &out[count])) ++count;
  }
  return count;
}

Table make_default_table() {
  Table table{};
  table.channels[0].role = Role::primary;
  table.channels[0].name[0] = '\0';
  table.channels[0].psk_kind = PskKind::short_byte;
  table.channels[0].short_byte = 1;
  return table;
}

bool parse_config_text(const char* text, const ChannelEntry& fallback_primary, Table* out,
                       char* error, size_t error_size) {
  if (text == nullptr || out == nullptr) {
    set_error(error, error_size, "null argument");
    return false;
  }
  Table parsed{};
  parsed.channels[0] = fallback_primary;
  sanitize_entry(0, &parsed.channels[0]);
  bool seen_version = false;
  bool explicit_disabled[kMaxChannels]{};
  bool touched[kMaxChannels]{};
  uint32_t line_number = 0;

  const char* cursor = text;
  while (*cursor != '\0') {
    ++line_number;
    char line[160]{};
    size_t len = 0;
    while (*cursor != '\0' && *cursor != '\n' && len + 1 < sizeof(line)) line[len++] = *cursor++;
    if (*cursor == '\n') ++cursor;
    if (*cursor != '\0' && *cursor != '\n' && len + 1 == sizeof(line)) {
      if (error && error_size)
        std::snprintf(error, error_size, "line %lu too long", static_cast<unsigned long>(line_number));
      return false;
    }
    char* trimmed = trim_inplace(line);
    if (*trimmed == '\0' || *trimmed == '#' || *trimmed == ';') continue;
    char* eq = std::strchr(trimmed, '=');
    if (eq == nullptr) {
      if (error && error_size)
        std::snprintf(error, error_size, "line %lu missing =", static_cast<unsigned long>(line_number));
      return false;
    }
    *eq = '\0';
    char* key = trim_inplace(trimmed);
    char* val = trim_inplace(eq + 1);

    if (std::strcmp(key, "version") == 0) {
      char* end = nullptr;
      const unsigned long v = std::strtoul(val, &end, 10);
      if (end == val || *end != '\0' || v != kSchemaVersion) {
        if (error && error_size)
          std::snprintf(error, error_size, "line %lu bad version", static_cast<unsigned long>(line_number));
        return false;
      }
      seen_version = true;
      continue;
    }

    if (key[0] == 'c' && key[1] == 'h' && key[2] >= '0' && key[2] <= '7' && key[3] == '.') {
      const size_t idx = static_cast<size_t>(key[2] - '0');
      const char* field = key + 4;
      if (idx > 0 && !touched[idx]) {
        parsed.channels[idx] = ChannelEntry{};
        parsed.channels[idx].role = Role::secondary;
        parsed.channels[idx].psk_kind = PskKind::short_byte;
        parsed.channels[idx].short_byte = 1;
      }
      touched[idx] = true;
      if (std::strcmp(field, "name") == 0) {
        copy_name(parsed.channels[idx].name, val);
      } else if (std::strcmp(field, "psk") == 0) {
        PskKind kind = PskKind::none;
        uint8_t short_b = 0;
        uint8_t custom[32]{};
        uint8_t custom_len = 0;
        if (!parse_psk(val, idx > 0, &kind, &short_b, custom, &custom_len)) {
          if (error && error_size)
            std::snprintf(error, error_size, "line %lu invalid psk", static_cast<unsigned long>(line_number));
          return false;
        }
        parsed.channels[idx].psk_kind = kind;
        parsed.channels[idx].short_byte = short_b;
        std::memcpy(parsed.channels[idx].custom_key, custom, sizeof(custom));
        parsed.channels[idx].custom_len = custom_len;
      } else if (std::strcmp(field, "enabled") == 0) {
        if (idx > 0 && (std::strcmp(val, "0") == 0 || iequals(val, "false") || iequals(val, "off"))) {
          explicit_disabled[idx] = true;
        }
      } else {
        if (error && error_size)
          std::snprintf(error, error_size, "line %lu unknown field", static_cast<unsigned long>(line_number));
        return false;
      }
      continue;
    }

    if (error && error_size)
      std::snprintf(error, error_size, "line %lu unknown key", static_cast<unsigned long>(line_number));
    return false;
  }

  if (!seen_version) {
    set_error(error, error_size, "missing version=1");
    return false;
  }

  sanitize_entry(0, &parsed.channels[0]);
  for (size_t i = 1; i < kMaxChannels; ++i) {
    if (!touched[i] || explicit_disabled[i]) {
      parsed.channels[i] = ChannelEntry{};
      parsed.channels[i].role = Role::disabled;
    } else {
      parsed.channels[i].role = Role::secondary;
      sanitize_entry(i, &parsed.channels[i]);
    }
  }
  *out = parsed;
  return true;
}

size_t format_config_text(const Table& table, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return 0;
  int pos = std::snprintf(
      out, out_size,
      "# OrcSDR Meshtastic Channels (0=Primary, 1..7=Secondary)\n"
      "# Edit on a computer or from the Tab5 CHANNELS screen.\n"
      "# Empty ch0.name uses the active modem preset name (e.g. LiteFast, LongFast).\n"
      "# PSK: AQ== (default), EQ== / any 1-byte Base64, NONE, INHERIT, 16/32B Base64, or hex.\n"
      "version=%lu\n",
      static_cast<unsigned long>(kSchemaVersion));
  if (pos < 0 || static_cast<size_t>(pos) >= out_size) return 0;
  for (size_t i = 0; i < kMaxChannels; ++i) {
    const auto& ch = table.channels[i];
    if (i > 0 && ch.role != Role::secondary) continue;
    char psk_buf[64]{};
    format_psk_config(ch, psk_buf, sizeof(psk_buf));
    const int written = std::snprintf(
        out + pos, out_size - static_cast<size_t>(pos), "ch%u.name=%s\nch%u.psk=%s\n",
        static_cast<unsigned>(i), ch.name, static_cast<unsigned>(i), psk_buf);
    if (written < 0 || static_cast<size_t>(pos + written) >= out_size) return 0;
    pos += written;
  }
  return static_cast<size_t>(pos);
}

LoadResult load_file(storage::FileSystem& fs, const char* path,
                     const ChannelEntry& fallback_primary, Table* out, char* error,
                     size_t error_size) {
  if (path == nullptr || out == nullptr) return LoadResult::invalid;
  if (!fs.exists(path)) return LoadResult::missing;
  File file = fs.open(path, FILE_READ);
  if (!file) {
    set_error(error, error_size, "cannot open lora_channels.cfg");
    return LoadResult::io_error;
  }
  char text[2048]{};
  const size_t bytes = file.readBytes(text, sizeof(text) - 1);
  text[bytes] = '\0';
  const bool truncated = file.available();
  file.close();
  if (truncated) {
    set_error(error, error_size, "config too large");
    return LoadResult::invalid;
  }
  return parse_config_text(text, fallback_primary, out, error, error_size) ? LoadResult::ok
                                                                            : LoadResult::invalid;
}

bool save_file(storage::FileSystem& fs, const Table& table, char* error, size_t error_size) {
  constexpr char kTemp[] = "/orcsdr/lora_channels.cfg.part";
  constexpr char kBackup[] = "/orcsdr/lora_channels.cfg.bak";
  char text[2048]{};
  const size_t len = format_config_text(table, text, sizeof(text));
  if (len == 0) {
    set_error(error, error_size, "format failed");
    return false;
  }
  fs.mkdir("/orcsdr");
  fs.remove(kTemp);
  File file = fs.open(kTemp, FILE_WRITE, true);
  if (!file) {
    set_error(error, error_size, "cannot create temp file");
    return false;
  }
  const size_t written = file.write(reinterpret_cast<const uint8_t*>(text), len);
  const bool synced = written == len && file.sync();
  file.close();
  if (!synced) {
    fs.remove(kTemp);
    set_error(error, error_size, "write/sync failed");
    return false;
  }
  Table verified{};
  if (load_file(fs, kTemp, table.channels[0], &verified, error, error_size) != LoadResult::ok) {
    fs.remove(kTemp);
    return false;
  }
  fs.remove(kBackup);
  const bool had_target = fs.exists(kConfigPath);
  if (had_target && !fs.rename(kConfigPath, kBackup)) {
    fs.remove(kTemp);
    set_error(error, error_size, "cannot back up config");
    return false;
  }
  if (!fs.rename(kTemp, kConfigPath)) {
    if (had_target) fs.rename(kBackup, kConfigPath);
    fs.remove(kTemp);
    set_error(error, error_size, "cannot replace config");
    return false;
  }
  return true;
}

Table snapshot() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_table;
}

ChannelEntry channel_at(size_t index) {
  std::lock_guard<std::mutex> lock(g_mutex);
  if (index >= kMaxChannels) return ChannelEntry{};
  return g_table.channels[index];
}

size_t enabled_count() {
  std::lock_guard<std::mutex> lock(g_mutex);
  size_t count = 0;
  for (size_t i = 0; i < kMaxChannels; ++i)
    if (g_table.channels[i].role != Role::disabled) ++count;
  return count;
}

bool sd_synced() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_sd_synced;
}

void set_sd_synced(bool synced) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_sd_synced = synced;
}

void sync_primary_from_parts(const char* name, PskKind kind, uint8_t short_byte,
                             const uint8_t custom_key[32], uint8_t custom_len) {
  std::lock_guard<std::mutex> lock(g_mutex);
  auto& ch = g_table.channels[0];
  ch.role = Role::primary;
  copy_name(ch.name, name);
  ch.psk_kind = kind;
  ch.short_byte = short_byte;
  std::memset(ch.custom_key, 0, sizeof(ch.custom_key));
  if (kind == PskKind::custom && custom_key != nullptr && (custom_len == 16 || custom_len == 32)) {
    std::memcpy(ch.custom_key, custom_key, custom_len);
    ch.custom_len = custom_len;
  } else {
    ch.custom_len = 0;
  }
  sanitize_entry(0, &ch);
}

bool set_table(const Table& table, NvsStore* store) {
  Table clean = table;
  for (size_t i = 0; i < kMaxChannels; ++i) sanitize_entry(i, &clean.channels[i]);
  std::lock_guard<std::mutex> lock(g_mutex);
  g_table = clean;
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

bool set_channel(size_t index, const char* name, const char* psk_text, NvsStore* store) {
  if (index >= kMaxChannels) return false;
  PskKind kind = PskKind::none;
  uint8_t short_b = 0;
  uint8_t custom[32]{};
  uint8_t custom_len = 0;
  if (psk_text != nullptr &&
      !parse_psk(psk_text, index > 0, &kind, &short_b, custom, &custom_len))
    return false;

  std::lock_guard<std::mutex> lock(g_mutex);
  auto& ch = g_table.channels[index];
  ch.role = index == 0 ? Role::primary : Role::secondary;
  if (name != nullptr) copy_name(ch.name, name);
  if (psk_text != nullptr) {
    ch.psk_kind = kind;
    ch.short_byte = short_b;
    std::memcpy(ch.custom_key, custom, sizeof(custom));
    ch.custom_len = custom_len;
  }
  sanitize_entry(index, &ch);
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

bool set_channel_name(size_t index, const char* name, NvsStore* store) {
  if (index >= kMaxChannels) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  auto& ch = g_table.channels[index];
  if (index > 0 && ch.role == Role::disabled) return false;
  copy_name(ch.name, name);
  sanitize_entry(index, &ch);
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

bool set_channel_psk(size_t index, const char* psk_text, NvsStore* store) {
  if (index >= kMaxChannels || psk_text == nullptr) return false;
  PskKind kind = PskKind::none;
  uint8_t short_b = 0;
  uint8_t custom[32]{};
  uint8_t custom_len = 0;
  if (!parse_psk(psk_text, index > 0, &kind, &short_b, custom, &custom_len)) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  auto& ch = g_table.channels[index];
  if (index > 0 && ch.role == Role::disabled) return false;
  ch.psk_kind = kind;
  ch.short_byte = short_b;
  std::memcpy(ch.custom_key, custom, sizeof(custom));
  ch.custom_len = custom_len;
  sanitize_entry(index, &ch);
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

bool cycle_channel_psk_quick(size_t index, NvsStore* store) {
  if (index >= kMaxChannels) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  auto& ch = g_table.channels[index];
  if (index > 0 && ch.role == Role::disabled) return false;
  // Handy cycle: AQ== (0x01) -> EQ== (0x11) -> NONE -> (INHERIT on secondary) -> AQ==
  if (ch.psk_kind == PskKind::short_byte && ch.short_byte == 1) {
    ch.psk_kind = PskKind::short_byte;
    ch.short_byte = 0x11;  // EQ==
  } else if (ch.psk_kind == PskKind::short_byte && ch.short_byte == 0x11) {
    ch.psk_kind = PskKind::none;
    ch.short_byte = 0;
  } else if (ch.psk_kind == PskKind::none && index > 0) {
    ch.psk_kind = PskKind::inherit;
    ch.short_byte = 0;
  } else {
    ch.psk_kind = PskKind::short_byte;
    ch.short_byte = 1;  // AQ==
  }
  ch.custom_len = 0;
  std::memset(ch.custom_key, 0, sizeof(ch.custom_key));
  sanitize_entry(index, &ch);
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

bool add_secondary(size_t index, const char* name, const char* psk_text, NvsStore* store) {
  if (index == 0 || index >= kMaxChannels) return false;
  const char* effective_psk = (psk_text != nullptr && psk_text[0] != '\0') ? psk_text : "AQ==";
  return set_channel(index, name != nullptr ? name : "", effective_psk, store);
}

bool delete_secondary(size_t index, NvsStore* store) {
  if (index == 0 || index >= kMaxChannels) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  g_table.channels[index] = ChannelEntry{};
  g_table.channels[index].role = Role::disabled;
  if (store != nullptr) (void)save_nvs_locked(g_table, *store);
  return true;
}

void load_nvs(NvsStore& store) {
  std::lock_guard<std::mutex> lock(g_mutex);
  const uint8_t mask = store.get_u8("lch_mask", 0);
  for (size_t i = 1; i < kMaxChannels; ++i) {
    auto& ch = g_table.channels[i];
    ch = ChannelEntry{};
    if ((mask & (1u << i)) == 0) {
      ch.role = Role::disabled;
      continue;
    }
    char key_n[12], key_m[12], key_s[12], key_k[12];
    std::snprintf(key_n, sizeof(key_n), "lch%u_n", static_cast<unsigned>(i));
    std::snprintf(key_m, sizeof(key_m), "lch%u_m", static_cast<unsigned>(i));
    std::snprintf(key_s, sizeof(key_s), "lch%u_s", static_cast<unsigned>(i));
    std::snprintf(key_k, sizeof(key_k), "lch%u_k", static_cast<unsigned>(i));
    ch.role = Role::secondary;
    const std::string name = store.get_string(key_n, "");
    copy_name(ch.name, name.c_str());
    const uint8_t raw_m = store.get_u8(key_m, static_cast<uint8_t>(PskKind::short_byte));
    ch.psk_kind = raw_m <= static_cast<uint8_t>(PskKind::custom)
                      ? static_cast<PskKind>(raw_m)
                      : PskKind::short_byte;
    ch.short_byte = store.get_u8(key_s, 1);
    if (ch.psk_kind == PskKind::custom) {
      const size_t klen = store.bytes_length(key_k);
      if (klen == 16 || klen == 32) {
        if (store.get_bytes(key_k, ch.custom_key, klen) == klen) {
          ch.custom_len = static_cast<uint8_t>(klen);
        }
      }
    }
    sanitize_entry(i, &ch);
  }
}

bool save_nvs(NvsStore& store) {
  std::lock_guard<std::mutex> lock(g_mutex);
  return save_nvs_locked(g_table, store);
}

bool self_check() {
  // 1. Verify Meshtastic default LongFast hash: xorHash("LongFast") ^ xorHash(defaultpsk) == 0x08.
  Table t = make_default_table();
  ResolvedChannel r{};
  if (!resolve_channel(t, 0, "LongFast", &r)) return false;
  if (r.key_len != 16 || r.key[15] != 0x01 || r.hash != 0x08) return false;

  // 2. Verify 1-byte PSK EQ== (0x11 = 17) expansion & roundtrip formatting.
  PskKind kind = PskKind::none;
  uint8_t sb = 0, clen = 0, custom[32]{};
  if (!parse_psk("EQ==", true, &kind, &sb, custom, &clen) ||
      kind != PskKind::short_byte || sb != 0x11)
    return false;
  t.channels[1].role = Role::secondary;
  copy_name(t.channels[1].name, "Disaster");
  t.channels[1].psk_kind = kind;
  t.channels[1].short_byte = sb;
  if (!resolve_channel(t, 1, "LongFast", &r) || r.key_len != 16 || r.key[15] != 0x11) return false;
  char cfg[64]{};
  format_psk_config(t.channels[1], cfg, sizeof(cfg));
  if (std::strcmp(cfg, "EQ==") != 0) return false;

  // 3. Verify secondary INHERIT borrows Primary's expanded key.
  t.channels[2].role = Role::secondary;
  copy_name(t.channels[2].name, "Shared");
  t.channels[2].psk_kind = PskKind::inherit;
  if (!resolve_channel(t, 2, "LongFast", &r) || r.key_len != 16 ||
      std::memcmp(r.key, kDefaultPsk, 16) != 0)
    return false;

  // 4. Verify config file format -> parse roundtrip.
  char text[1024]{};
  if (format_config_text(t, text, sizeof(text)) == 0) return false;
  Table parsed{};
  char err[64]{};
  if (!parse_config_text(text, t.channels[0], &parsed, err, sizeof(err))) return false;
  if (parsed.channels[1].role != Role::secondary ||
      std::strcmp(parsed.channels[1].name, "Disaster") != 0 ||
      parsed.channels[1].psk_kind != PskKind::short_byte ||
      parsed.channels[1].short_byte != 0x11 ||
      parsed.channels[2].role != Role::secondary ||
      parsed.channels[2].psk_kind != PskKind::inherit ||
      parsed.channels[3].role != Role::disabled)
    return false;
  return true;
}

}  // namespace orcsdr::lora_channels
