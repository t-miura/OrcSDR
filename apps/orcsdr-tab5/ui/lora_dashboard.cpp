#include "focus_nav.hpp"
#include "lora_dashboard.hpp"

#include "dashboard_audio_control.hpp"
#include "freq_keypad.hpp"
#include "map_view.hpp"
#include "map_preferences.hpp"
#include "receiver_location.hpp"
#include "screen_controller.hpp"
#include "setup_flow.hpp"
#include "orc_badge.hpp"
#include "lora_channel_control.hpp"
#include "lora_channels.hpp"
#include "lora_message_store.hpp"
#include "scope_canvas.hpp"
#include "text_editor.hpp"
#include "waterfall_style.hpp"

#include <M5Unified.h>
#include <esp_attr.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace orcsdr::lora {
namespace {

constexpr uint16_t kBg = TFT_BLACK;
constexpr uint16_t kPanel = 0x0841;
constexpr uint16_t kCyan = 0x2e7f;
constexpr uint16_t kGreen = 0x6fe8;
constexpr uint16_t kYellow = 0xff24;
constexpr uint16_t kMuted = 0x8c71;
constexpr uint16_t kGrid = 0x2945;
constexpr int kHeaderH = 120;
constexpr int kTabsY = 640;
constexpr int kTabCount = static_cast<int>(View::count);
constexpr int kTabW = 213;  // 5 * 213 + 215 = 1280
constexpr int kPlotX = 44;
constexpr int kPlotY = 270;
constexpr int kPlotW = 780;
constexpr int kPlotH = 124;
constexpr int kWaterfallY = 402;
constexpr int kWaterfallH = 126;
constexpr uint32_t kDynamicRefreshIntervalMs = 1000;
constexpr uint32_t kSpectrumRefreshIntervalMs = 33;
constexpr float kSpectrumRangeDb = 42.0f;
constexpr size_t kSpectrumTraceCapacity = 256;
constexpr size_t kTrafficRows = 5;
constexpr size_t kMessageRows = 4;

int tab_x(uint8_t index) { return static_cast<int>(index) * kTabW; }
int tab_w(uint8_t index) { return index + 1u == static_cast<uint8_t>(View::count) ? 1280 - kTabW * (kTabCount - 1) : kTabW; }

Snapshot g_snapshot{};
View g_view = View::overview;
bool g_active = false;
bool g_channels_open = false;       // LoRa Setup modal (PRESET / MANUAL)
bool g_mesh_channels_open = false;  // Meshtastic Channels modal (0..7)
uint8_t g_mesh_channel_selected = 0;
uint8_t g_picker_tab = 0;  // 0 = PRESET, 1 = MANUAL
bool g_freq_keypad_open = false;
char g_freq_entry[24]{};
enum class TextEditKind : uint8_t {
  none,
  channel_name,
  psk,
  mesh_ch_add,
  mesh_ch_name,
  mesh_ch_psk
};
TextEditKind g_text_edit = TextEditKind::none;
uint8_t g_text_edit_slot = 0;
char g_pending_text[72]{};

uint8_t g_msg_channel = 0;
size_t g_msg_offset = 0;
bool g_local_dirty = false;
uint32_t g_last_unread_seen = 0;

struct Rect { int x, y, w, h; };
bool hit(int32_t x, int32_t y, const Rect& r) {
  return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
}

// Overview bottom 5-button bar (x=24..1248, aligned with main card)
constexpr Rect kOvScanBtn{24, 578, 234, 48};
constexpr Rect kOvRecBtn{271, 578, 234, 48};
constexpr Rect kOvSetupBtn{518, 578, 234, 48};
constexpr Rect kOvChanBtn{765, 578, 234, 48};
constexpr Rect kOvLogBtn{1012, 578, 236, 48};

// RF Health bottom 5-button bar (x=24..1248, aligned with Overview bar)
constexpr Rect kHealthScanBtn{24, 578, 234, 48};
constexpr Rect kHealthRecBtn{271, 578, 234, 48};
constexpr Rect kHealthExportBtn{518, 578, 234, 48};
constexpr Rect kHealthClearBtn{765, 578, 234, 48};
constexpr Rect kHealthResetUsbBtn{1012, 578, 236, 48};

// Traffic scroll buttons (enlarged for reliable touch)
constexpr Rect kTrafUpBtn{1182, 248, 52, 64};
constexpr Rect kTrafDnBtn{1182, 534, 52, 64};

// Messages screen controls
constexpr Rect kMsgEditChBtn{216, 144, 118, 34};
constexpr Rect kMsgLatestBtn{946, 144, 134, 38};
constexpr Rect kMsgClearBtn{1090, 144, 146, 38};
constexpr Rect kMsgUpBtn{1184, 198, 56, 64};
constexpr Rect kMsgDnBtn{1184, 548, 56, 64};

// Meshtastic Channels modal controls (shares kOverlay & kCloseBtn)
constexpr Rect kMcReloadBtn{844, 136, 162, 40};
constexpr Rect kMcAddBtn{142, 516, 360, 52};
constexpr Rect kMcEditNameBtn{142, 516, 236, 52};
constexpr Rect kMcEditPskBtn{392, 516, 236, 52};
constexpr Rect kMcCyclePskBtn{642, 516, 236, 52};
constexpr Rect kMcDeleteBtn{892, 516, 246, 52};

Rect mc_slot_rect(size_t index) {
  const int col = static_cast<int>(index / 4u);
  const int row = static_cast<int>(index % 4u);
  return {col == 0 ? 142 : 646, 194 + row * 78, 492, 70};
}

constexpr Rect kOverlay{120, 126, 1040, 502};
constexpr Rect kTabPresetBtn{470, 136, 170, 40};
constexpr Rect kTabManualBtn{656, 136, 170, 40};
constexpr Rect kCloseBtn{1020, 136, 120, 40};

// Preset tab controls
constexpr Rect kRegPrevBtn{292, 200, 76, 56};
constexpr Rect kRegNextBtn{772, 200, 76, 56};
constexpr Rect kRegDefBtn{864, 200, 276, 56};
constexpr Rect kPrePrevBtn{292, 274, 76, 56};
constexpr Rect kPreNextBtn{772, 274, 76, 56};
constexpr Rect kPreLongFastBtn{864, 274, 276, 56};
constexpr Rect kSlotPrevBtn{292, 348, 76, 56};
constexpr Rect kSlotNextBtn{772, 348, 76, 56};
constexpr Rect kSlotDefBtn{864, 348, 276, 56};
constexpr Rect kPpmM5Btn{292, 430, 66, 56};
constexpr Rect kPpmM1Btn{366, 430, 66, 56};
constexpr Rect kPpmP1Btn{634, 430, 66, 56};
constexpr Rect kPpmP5Btn{708, 430, 66, 56};
constexpr Rect kPpmAutoBtn{790, 430, 224, 56};
constexpr Rect kPpmZeroBtn{1024, 430, 116, 56};

// Manual tab controls (2-column x 5-row grid)
constexpr Rect kManModePresetBtn{300, 198, 156, 54};
constexpr Rect kManModeManualBtn{468, 198, 158, 54};
constexpr Rect kManBwPrev{300, 266, 62, 54};
constexpr Rect kManBwNext{564, 266, 62, 54};
constexpr Rect kManSfPrev{300, 334, 62, 54};
constexpr Rect kManSfNext{564, 334, 62, 54};
constexpr Rect kManCrPrev{300, 402, 62, 54};
constexpr Rect kManCrNext{564, 402, 62, 54};
constexpr Rect kManLdroPrev{300, 470, 62, 54};
constexpr Rect kManLdroNext{564, 470, 62, 54};

constexpr Rect kManFreqEnter{806, 198, 212, 54};
constexpr Rect kManFreqClear{1028, 198, 112, 54};
constexpr Rect kManOffMinus{806, 266, 64, 54};
constexpr Rect kManOffPlus{1004, 266, 64, 54};
constexpr Rect kManOffZero{1076, 266, 64, 54};
constexpr Rect kManPrePrev{806, 334, 62, 54};
constexpr Rect kManPreNext{1078, 334, 62, 54};
constexpr Rect kManSwPrev{806, 402, 62, 54};
constexpr Rect kManSwNext{1078, 402, 62, 54};
constexpr Rect kManChEdit{654, 470, 212, 54};
constexpr Rect kManPskEdit{876, 470, 166, 54};
constexpr Rect kManPskCycle{1050, 470, 90, 54};
bool g_follow_node = false;
uint32_t g_follow_node_id = 0;
bool g_node_details = false;
bool g_traffic_details = false;
bool g_map_center_set = false;
bool g_map_label_error = false;
orcmap::Viewport g_map_camera;
uint32_t g_map_revision_seen=0;
bool g_map_drag=false,g_map_moved=false;
int32_t g_map_start_x=0,g_map_start_y=0,g_map_last_x=0,g_map_last_y=0;
constexpr int kMapX=50,kMapY=182,kMapW=842,kMapH=330;
constexpr int kMapZoomX=828,kMapZoomY=194,kMapZoomSize=52,kMapZoomStep=60;
uint8_t g_node_filter = 0;
uint8_t g_traffic_filter = 0;
size_t g_traffic_offset = 0;
// State the header showed when it was last painted. The header is part of the
// static draw, so without this it kept "RX STOPPED" (the capture starts just
// after the screen opens) until the screen was re-entered.
bool g_header_running = false;
bool g_header_wifi = false;
bool g_header_decoder = false;
bool g_header_key = false;
uint8_t g_header_channels = 0;
uint32_t g_last_dynamic_ms = 0;
uint32_t g_last_spectrum_ms = 0;
EXT_RAM_BSS_ATTR uint16_t g_waterfall_row[kPlotW]{};  // PSRAM, as in the AM dashboard
scope::Trace g_scope_trace;
float g_waterfall_floor = -120.0f;
bool g_waterfall_floor_valid = false;

bool hit(int32_t x, int32_t y, int bx, int by, int bw, int bh) {
  return x >= bx && x < bx + bw && y >= by && y < by + bh;
}

bool has_position(const Node& node) {
  return node.latitude_e7>=-900000000&&node.latitude_e7<=900000000&&
         node.longitude_e7>=-1800000000&&node.longitude_e7<=1800000000;
}
bool has_map_position(const Node& node) {
  return has_position(node)&&node.latitude_e7>=-850511287&&node.latitude_e7<=850511287;
}

bool supported_event(const Event& event) {
  return event.port == 1 || event.port == 3 || event.port == 4 || event.port == 5 ||
         event.port == 7 || event.port == 67;
}

float estimate_noise_floor(const float* levels, size_t first_bin, size_t visible_bins) {
  float minimum = levels[first_bin];
  for (size_t i = 1; i < visible_bins; ++i)
    minimum = std::min(minimum, levels[first_bin + i]);
  float sum = 0.0f;
  size_t count = 0;
  for (size_t i = 0; i < visible_bins; ++i) {
    const float level = levels[first_bin + i];
    if (level <= minimum + 12.0f) {
      sum += level;
      ++count;
    }
  }
  return (count ? sum / static_cast<float>(count) : minimum) - 3.0f;
}

uint16_t waterfall_color(float level) {
  return waterfall_style::color565(waterfall_style::Screen::lora, level);
}

void draw_lora_channel_markers() {
  if (g_snapshot.span_hz == 0 || g_snapshot.bandwidth_hz >= g_snapshot.span_hz) return;
  const int half_width = static_cast<int>(
      static_cast<uint64_t>(kPlotW) * g_snapshot.bandwidth_hz / g_snapshot.span_hz / 2u);
  const int center = kPlotX + kPlotW / 2;
  for (const int edge : {center - half_width, center + half_width}) {
    M5.Display.drawFastVLine(edge, kPlotY + 1, kPlotH - 2, kYellow);
    M5.Display.drawFastVLine(edge, kWaterfallY + 1, kWaterfallH - 2, kGrid);
  }
  M5.Display.drawFastVLine(center, kPlotY + 1, kPlotH - 2, kGreen);
}

Event event_from_record(const lora_log::Record& r) {
  Event e{};
  e.sender = r.sender;
  e.destination = r.destination;
  e.packet_id = r.packet_id;
  e.received_ms = r.received_ms;
  e.received_utc = r.received_utc;
  e.latitude_e7 = r.latitude_e7;
  e.longitude_e7 = r.longitude_e7;
  e.signal_tenths = r.signal_tenths;
  e.snr_tenths = r.snr_tenths;
  e.port = r.port;
  e.hops = r.hops;
  e.channel_index = r.channel_index;
  e.channel_hash = r.channel_hash;
  e.encrypted = r.encrypted;
  e.verified = r.port != 0;
  strlcpy(e.text, r.text, sizeof(e.text));
  return e;
}

size_t visible_event_count() {
  const size_t ring_n = lora_messages::traffic_count();
  if (ring_n > 0) {
    size_t count = 0;
    lora_log::Record r{};
    for (size_t i = 0; i < ring_n; ++i) {
      if (!lora_messages::traffic_get_newest(i, &r)) break;
      const Event e = event_from_record(r);
      if (g_traffic_filter == 0 || supported_event(e)) ++count;
    }
    return count;
  }
  size_t count = 0;
  for (size_t i = 0; i < g_snapshot.event_count; ++i)
    if (g_traffic_filter == 0 || supported_event(g_snapshot.events[i])) ++count;
  return count;
}

bool visible_event_at(size_t row, Event* out) {
  if (out == nullptr) return false;
  const size_t ring_n = lora_messages::traffic_count();
  if (ring_n > 0) {
    lora_log::Record r{};
    for (size_t i = 0, visible = 0; i < ring_n; ++i) {
      if (!lora_messages::traffic_get_newest(i, &r)) break;
      const Event e = event_from_record(r);
      if (g_traffic_filter != 0 && !supported_event(e)) continue;
      if (visible++ == row) {
        *out = e;
        return true;
      }
    }
    return false;
  }
  for (size_t i = 0, visible = 0; i < g_snapshot.event_count; ++i) {
    if (g_traffic_filter != 0 && !supported_event(g_snapshot.events[i])) continue;
    if (visible++ == row) {
      *out = g_snapshot.events[i];
      return true;
    }
  }
  return false;
}

size_t traffic_max_offset() {
  const size_t count = visible_event_count();
  return count > kTrafficRows ? count - kTrafficRows : 0;
}

size_t message_max_offset(uint8_t channel_index) {
  const size_t count = lora_messages::count(channel_index);
  return count > kMessageRows ? count - kMessageRows : 0;
}

const char* primary_fallback_channel_name() {
  if (g_snapshot.use_preset) {
    return lora_channel::preset_info(g_snapshot.preset_index).display_name;
  }
  return "Custom";
}

size_t collect_enabled_channels(uint8_t out_indices[lora_channels::kMaxChannels]) {
  const auto tbl = lora_channels::snapshot();
  size_t n = 0;
  for (size_t i = 0; i < lora_channels::kMaxChannels; ++i) {
    if (tbl.channels[i].role != lora_channels::Role::disabled) {
      out_indices[n++] = static_cast<uint8_t>(i);
    }
  }
  if (n == 0) out_indices[n++] = 0;
  return n;
}

const Node* visible_node_at(size_t row, size_t* snapshot_index = nullptr) {
  size_t visible = 0;
  for (size_t i = 0; i < g_snapshot.node_count; ++i) {
    if (g_node_filter != 0 && !g_snapshot.nodes[i].favorite) continue;
    if (visible++ != row) continue;
    if (snapshot_index) *snapshot_index = i;
    return &g_snapshot.nodes[i];
  }
  return nullptr;
}

const Node* selected_positioned_node() {
  if (g_snapshot.node_count<=kNodeCapacity&&g_snapshot.selected_node<g_snapshot.node_count) {
    const Node& selected = g_snapshot.nodes[g_snapshot.selected_node];
    if (has_map_position(selected)) return &selected;
  }
  return nullptr;
}

const Node* followed_node() {
  if (g_snapshot.node_count > kNodeCapacity) return nullptr;
  for (size_t i=0;i<g_snapshot.node_count;++i)
    if (g_snapshot.nodes[i].id==g_follow_node_id) return &g_snapshot.nodes[i];
  return nullptr;
}

bool center_map(int32_t latitude,int32_t longitude) {
  if(latitude<-850511287||latitude>850511287||longitude<-1800000000||longitude>1800000000)return false;
  if(!g_map_center_set)
    g_map_center_set=maps::regional_view(latitude,longitude,15.0,kMapW,kMapH,&g_map_camera);
  else return orcmap::SetCenter(&g_map_camera,latitude/1e7,longitude/1e7);
  return g_map_center_set;
}

void follow_selected_position() {
  const Node* node = g_follow_node ? followed_node() : selected_positioned_node();
  if (!node || !has_map_position(*node)) return;
  center_map(node->latitude_e7,node->longitude_e7);
}

void text(const char* value, int x, int y, uint16_t color = TFT_WHITE, int size = 2,
          textdatum_t datum = middle_center) {
  M5.Display.setTextDatum(datum);
  M5.Display.setTextSize(size);
  M5.Display.setTextColor(color);
  M5.Display.drawString(value, x, y);
}

// Single-pass opaque text overwrite using setTextPadding: updates live counters/ages
// without a separate fillRect() clear pass, preventing blank-frame flicker.
void text_opaque(const char* value, int x, int y, uint16_t fg, uint16_t bg, int size,
                 int pad_px, textdatum_t datum = middle_left) {
  M5.Display.setTextDatum(datum);
  M5.Display.setTextSize(size);
  M5.Display.setTextColor(fg, bg);
  M5.Display.setTextPadding(pad_px);
  M5.Display.drawString(value, x, y);
  M5.Display.setTextPadding(0);
}

bool has_non_ascii(const char* s) {
  if (s == nullptr) return false;
  for (; *s != '\0'; ++s) {
    if (static_cast<unsigned char>(*s) >= 0x80u) return true;
  }
  return false;
}

size_t utf8_char_bytes(const char* s) {
  const unsigned char c = static_cast<unsigned char>(*s);
  if (c == 0) return 0;
  if (c < 0x80u) return 1;
  if ((c & 0xE0u) == 0xC0u) return (s[1] != '\0') ? 2 : 1;
  if ((c & 0xF0u) == 0xE0u) return (s[1] != '\0' && s[2] != '\0') ? 3 : 1;
  if ((c & 0xF8u) == 0xF0u) return (s[1] != '\0' && s[2] != '\0' && s[3] != '\0') ? 4 : 1;
  return 1;
}

void text_utf8(const char* value, int x, int y, uint16_t color = TFT_WHITE, float scale = 1.0f,
               textdatum_t datum = middle_left) {
  if (value == nullptr || value[0] == '\0') return;
  M5.Display.setFont(&fonts::efontJA_16);
  M5.Display.setTextDatum(datum);
  M5.Display.setTextSize(scale, scale);
  M5.Display.setTextColor(color);
  M5.Display.drawString(value, x, y);
  M5.Display.setFont(nullptr);
}

// Wraps UTF-8 text cleanly on codepoint boundaries using actual efontJA_16 pixel width.
size_t wrap_utf8_lines(const char* input, int max_px, float scale, char out_lines[][116],
                       size_t max_lines) {
  if (input == nullptr || input[0] == '\0' || max_lines == 0) return 0;
  M5.Display.setFont(&fonts::efontJA_16);
  M5.Display.setTextSize(scale, scale);
  size_t line_count = 0;
  const char* p = input;
  while (*p != '\0' && line_count < max_lines) {
    while (*p == ' ') ++p;
    if (*p == '\0') break;
    char candidate[116]{};
    size_t len = 0;
    size_t last_space_len = 0;
    const char* cur = p;
    bool overflow = false;
    while (*cur != '\0') {
      const size_t step = utf8_char_bytes(cur);
      if (len + step >= sizeof(candidate) - 4) {
        overflow = true;
        break;
      }
      std::memcpy(candidate + len, cur, step);
      candidate[len + step] = '\0';
      if (M5.Display.textWidth(candidate) > max_px) {
        candidate[len] = '\0';
        overflow = true;
        break;
      }
      if (step == 1 && *cur == ' ') last_space_len = len;
      len += step;
      cur += step;
    }
    if (len == 0) {
      // Single glyph wider than max_px: force progress by 1 UTF-8 codepoint.
      const size_t step = utf8_char_bytes(cur);
      std::memcpy(candidate, cur, std::min<size_t>(step, sizeof(candidate) - 1));
      len = std::min<size_t>(step, sizeof(candidate) - 1);
      candidate[len] = '\0';
      cur += step;
    } else if (overflow && line_count + 1 < max_lines && last_space_len > len / 2) {
      len = last_space_len;
      candidate[len] = '\0';
      cur = p + len;
    } else if (overflow && line_count + 1 == max_lines) {
      // Ellipsize final overflowing line safely on UTF-8 codepoint boundary.
      while (len > 0) {
        char with_dots[116]{};
        std::memcpy(with_dots, candidate, len);
        std::memcpy(with_dots + len, "...", 4);
        if (M5.Display.textWidth(with_dots) <= max_px) {
          std::memcpy(candidate, with_dots, len + 4);
          break;
        }
        // Step back one UTF-8 character.
        --len;
        while (len > 0 && (static_cast<unsigned char>(candidate[len]) & 0xC0u) == 0x80u) --len;
      }
    }
    std::snprintf(out_lines[line_count], 116, "%s", candidate);
    ++line_count;
    p = cur;
  }
  M5.Display.setFont(nullptr);
  return line_count;
}

void truncate_utf8_px(const char* input, int max_px, float scale, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) return;
  out[0] = '\0';
  if (input == nullptr || input[0] == '\0') return;
  M5.Display.setFont(&fonts::efontJA_16);
  M5.Display.setTextSize(scale, scale);
  if (M5.Display.textWidth(input) <= max_px) {
    strlcpy(out, input, out_size);
    M5.Display.setFont(nullptr);
    return;
  }
  size_t len = 0;
  const char* p = input;
  while (*p != '\0') {
    const size_t step = utf8_char_bytes(p);
    if (len + step + 4 >= out_size) break;
    std::memcpy(out + len, p, step);
    std::memcpy(out + len + step, "...", 4);
    if (M5.Display.textWidth(out) > max_px) break;
    len += step;
    p += step;
  }
  if (len + 4 <= out_size) std::memcpy(out + len, "...", 4);
  else out[len] = '\0';
  M5.Display.setFont(nullptr);
}

void card(int x, int y, int w, int h, uint16_t border = kCyan) {
  M5.Display.fillRoundRect(x, y, w, h, 10, kPanel);
  M5.Display.drawRoundRect(x, y, w, h, 10, border);
}

void button(int x, int y, int w, int h, const char* title, uint16_t color = kCyan,
            bool selected = false) {
  orcsdr::focus_nav::note(x, y, w, h);
  M5.Display.fillRoundRect(x, y, w, h, 9, selected ? 0x1264 : kPanel);
  M5.Display.drawRoundRect(x, y, w, h, 9, color);
  text(title, x + w / 2, y + h / 2, selected ? color : TFT_WHITE, 2);
}

void button(const Rect& r, const char* title, uint16_t color = kCyan, bool selected = false) {
  button(r.x, r.y, r.w, r.h, title, color, selected);
}

void format_bw_short(uint32_t bw_hz, char* out, size_t size) {
  const int idx = lora_channel::find_bandwidth_option_hz(bw_hz);
  if (idx >= 0) {
    const auto& opt = lora_channel::bandwidth_option(static_cast<size_t>(idx));
    const uint32_t diff = opt.bandwidth_hz > bw_hz ? opt.bandwidth_hz - bw_hz : bw_hz - opt.bandwidth_hz;
    if (diff <= 500u) {
      if (opt.bw_khz >= 100.0f) snprintf(out, size, "%.0fk", static_cast<double>(opt.bw_khz));
      else if (fabsf(opt.bw_khz - 31.25f) < 0.05f) strlcpy(out, "31.25k", size);
      else snprintf(out, size, "%.1fk", static_cast<double>(opt.bw_khz));
      return;
    }
  }
  snprintf(out, size, "%.1fk", bw_hz / 1000.0);
}

void draw_radio_icon(int cx, int cy, uint16_t color) {
  M5.Display.drawCircle(cx, cy - 8, 6, color);
  M5.Display.drawCircle(cx, cy - 8, 16, color);
  M5.Display.drawCircle(cx, cy - 8, 26, color);
  M5.Display.drawLine(cx, cy, cx - 14, cy + 35, color);
  M5.Display.drawLine(cx, cy, cx + 14, cy + 35, color);
  M5.Display.drawFastHLine(cx - 19, cy + 35, 38, color);
}

void draw_star(int cx, int cy, uint16_t color) {
  const int8_t x[] = {0, 7, -11, 11, -7, 0};
  const int8_t y[] = {-11, 9, -3, -3, 9, -11};
  for (size_t i = 1; i < std::size(x); ++i)
    M5.Display.drawLine(cx + x[i - 1], cy + y[i - 1], cx + x[i], cy + y[i], color);
}

void draw_header() {
  g_header_running = g_snapshot.running;
  g_header_wifi = g_snapshot.wifi_connected;
  g_header_decoder = g_snapshot.native_decoder_ready;
  g_header_key = g_snapshot.key_loaded;
  g_header_channels = g_snapshot.active_channel_count;
  M5.Display.fillRect(0, 0, 1280, kHeaderH, kBg);
  M5.Display.drawFastHLine(8, kHeaderH - 1, 1264, kCyan);
  audio_header::draw_brand("M5STACK TAB5");
  M5.Display.drawFastVLine(audio_header::kTitleDividerX, 20, 80, kCyan);
  draw_radio_icon(458, 64, kGreen);
  text("LORA MESH", 520, 47, TFT_WHITE, 4, middle_left);
  text("Meshtastic RX Monitor", 520, 83, kCyan, 2, middle_left);
  M5.Display.drawFastVLine(852, 20, 80, kCyan);
  text(g_snapshot.wifi_connected ? "WI-FI ONLINE" : "WI-FI OFFLINE", 885, 44,
       g_snapshot.wifi_connected ? kGreen : kMuted, 1, middle_left);
  text(g_snapshot.running ? "RX ACTIVE" : "RX STOPPED", 885, 73,
       g_snapshot.running ? kGreen : kMuted, 2, middle_left);
  text(g_snapshot.native_decoder_ready ? "DECODE" : "PHY PENDING", 1050, 44,
       g_snapshot.native_decoder_ready ? kGreen : kYellow, 1, middle_left);
  char ch_badge[20];
  snprintf(ch_badge, sizeof(ch_badge), "%u CH ACTIVE",
           static_cast<unsigned>(std::max<uint8_t>(1, g_snapshot.active_channel_count)));
  text(ch_badge, 1050, 73, g_snapshot.active_channel_count > 1 ? kGreen : kCyan, 1, middle_left);
  audio_header::draw_home_button();
  audio_header::draw_battery(M5.Power.getBatteryLevel());
  audio_header::draw_mute_button(g_snapshot.sound_enabled);
  audio_header::draw_visualizer_button(g_snapshot.running);
  audio_header::draw_settings_button();
}

void draw_tab_icon(View view, int cx, int cy, uint16_t color) {
  if (view == View::overview) {
    M5.Display.drawFastHLine(cx - 16, cy + 5, 32, color);
    M5.Display.drawLine(cx - 16, cy + 5, cx, cy - 13, color);
    M5.Display.drawLine(cx, cy - 13, cx + 16, cy + 5, color);
    M5.Display.drawFastVLine(cx - 5, cy + 5, 12, color);
  } else if (view == View::messages) {
    // Speech bubble icon
    M5.Display.drawRoundRect(cx - 16, cy - 12, 32, 22, 5, color);
    M5.Display.drawLine(cx - 7, cy + 10, cx - 12, cy + 17, color);
    M5.Display.drawLine(cx - 12, cy + 17, cx, cy + 10, color);
    M5.Display.drawFastHLine(cx - 10, cy - 4, 20, color);
    M5.Display.drawFastHLine(cx - 10, cy + 2, 14, color);
  } else if (view == View::nodes) {
    M5.Display.drawCircle(cx, cy - 10, 5, color);
    M5.Display.drawCircle(cx - 13, cy + 11, 5, color);
    M5.Display.drawCircle(cx + 13, cy + 11, 5, color);
    M5.Display.drawLine(cx, cy - 5, cx - 12, cy + 6, color);
    M5.Display.drawLine(cx, cy - 5, cx + 12, cy + 6, color);
  } else if (view == View::traffic) {
    const int16_t xs[] = {-17, -11, -6, -1, 4, 9, 13, 17};
    const int16_t ys[] = {0, 0, -12, 13, -16, 8, 0, 0};
    for (int i = 1; i < 8; ++i)
      M5.Display.drawLine(cx + xs[i - 1], cy + ys[i - 1], cx + xs[i], cy + ys[i], color);
  } else if (view == View::map) {
    M5.Display.drawCircle(cx, cy - 3, 13, color);
    M5.Display.drawCircle(cx, cy - 3, 4, color);
    M5.Display.drawLine(cx, cy + 10, cx - 11, cy + 19, color);
    M5.Display.drawLine(cx, cy + 10, cx + 11, cy + 19, color);
  } else {
    const int16_t xs[] = {-18, -12, -6, -1, 4, 9, 13, 18};
    const int16_t ys[] = {0, 0, -14, 14, -17, 10, 0, 0};
    for (int i = 1; i < 8; ++i)
      M5.Display.drawLine(cx + xs[i - 1], cy + ys[i - 1], cx + xs[i], cy + ys[i], color);
  }
}

void draw_single_tab(uint8_t i, uint32_t unread_total) {
  static constexpr const char* names[] = {"OVERVIEW", "MESSAGES", "NODES", "TRAFFIC", "MAP",
                                          "RF HEALTH"};
  const int x = tab_x(i);
  const int w = tab_w(i);
  const bool selected = i == static_cast<uint8_t>(g_view);
  M5.Display.fillRect(x, kTabsY, w, 80, selected ? 0x0a43 : kPanel);
  M5.Display.drawRect(x, kTabsY, w, 80, selected ? kGreen : kGrid);
  draw_tab_icon(static_cast<View>(i), x + 30, kTabsY + 40,
                selected ? (i == 0 ? kGreen : kCyan) : TFT_WHITE);
  text(names[i], x + 56, kTabsY + 40, selected ? (i == 0 ? kGreen : kCyan) : TFT_WHITE,
       2, middle_left);
  if (i == static_cast<uint8_t>(View::messages) && unread_total > 0) {
    char badge[12];
    if (unread_total > 99) strlcpy(badge, "99+", sizeof(badge));
    else snprintf(badge, sizeof(badge), "%lu", static_cast<unsigned long>(unread_total));
    M5.Display.fillRoundRect(x + w - 44, kTabsY + 10, 36, 22, 8, kGreen);
    text(badge, x + w - 26, kTabsY + 21, TFT_BLACK, 1);
  }
}

void draw_tabs() {
  const uint32_t unread_total = lora_messages::total_unread();
  g_last_unread_seen = unread_total;
  for (uint8_t i = 0; i < static_cast<uint8_t>(View::count); ++i)
    draw_single_tab(i, unread_total);
}

void draw_messages_tab_badge() {
  const uint32_t unread_total = lora_messages::total_unread();
  g_last_unread_seen = unread_total;
  draw_single_tab(static_cast<uint8_t>(View::messages), unread_total);
}

void format_id(char* out, size_t size, uint32_t id) {
  if (id == 0) strlcpy(out, "—", size);
  else snprintf(out, size, "!%08lX", static_cast<unsigned long>(id));
}

void format_coord(char* out, size_t size, int32_t value) {
  if (value == INT32_MAX) strlcpy(out, "—", size);
  else snprintf(out, size, "%.5f", value / 10000000.0);
}

void node_name(const Node& node, char* out, size_t size) {
  if (node.name[0]) strlcpy(out, node.name, size);
  else format_id(out, size, node.id);
}

const Node* find_node(uint32_t id) {
  for (size_t i = 0; i < g_snapshot.node_count; ++i)
    if (g_snapshot.nodes[i].id == id) return &g_snapshot.nodes[i];
  return nullptr;
}

void event_sender(const Event& event, char* out, size_t size, bool include_id) {
  const Node* node = find_node(event.sender);
  if (node != nullptr && node->name[0]) {
    if (include_id)
      snprintf(out, size, "%s  !%08lX", node->name, static_cast<unsigned long>(event.sender));
    else
      strlcpy(out, node->name, size);
  } else {
    format_id(out, size, event.sender);
  }
}

void draw_metric(int x, int y, int w, const char* title, const char* value,
                 uint16_t color = TFT_WHITE) {
  card(x, y, w, 88);
  text(title, x + 16, y + 20, kCyan, 1, middle_left);
  text(value, x + 16, y + 56, color, 3, middle_left);
}

constexpr int kStyleChipY = 146, kStyleChipH = 44, kStyleChipW = 118;
constexpr int kPaletteChipX = 760, kSpeedChipX = 888;

void draw_style_chip(int x, const char* title, const char* value) {
  orcsdr::focus_nav::note(x, kStyleChipY, kStyleChipW, kStyleChipH);
  M5.Display.fillRoundRect(x, kStyleChipY, kStyleChipW, kStyleChipH, 8, kPanel);
  M5.Display.drawRoundRect(x, kStyleChipY, kStyleChipW, kStyleChipH, 8, kCyan);
  text(title, x + kStyleChipW / 2, kStyleChipY + 13, kCyan, 1);
  text(value, x + kStyleChipW / 2, kStyleChipY + 31, kGreen, 2);
}

void draw_style_chips() {
  using waterfall_style::Screen;
  draw_style_chip(kPaletteChipX, "PALETTE",
                  waterfall_style::palette_name(waterfall_style::palette(Screen::lora)));
  draw_style_chip(kSpeedChipX, "SPEED",
                  waterfall_style::speed_name(waterfall_style::speed(Screen::lora)));
}

void draw_plot_static() {
  card(24, 138, 1224, 430);
  text("PASSIVE LORA MONITOR", 60, 164, kGreen, 3, middle_left);
  char value[80];
  char bw_text[16];
  format_bw_short(g_snapshot.bandwidth_hz, bw_text, sizeof(bw_text));
  snprintf(value, sizeof(value), "%.3f MHz", g_snapshot.frequency_hz / 1000000.0);
  text(value, 60, 198, kCyan, 2, middle_left);
  snprintf(value, sizeof(value), "%s %s  SF%u %s 4/%u",
           g_snapshot.region[0] ? g_snapshot.region : "US",
           g_snapshot.profile[0] ? g_snapshot.profile : "LongFast",
           g_snapshot.sf, bw_text, g_snapshot.cr);
  text(value, 240, 198, g_snapshot.use_preset ? kGreen : kYellow, 2, middle_left);
  snprintf(value, sizeof(value), "PPM %+d", static_cast<int>(g_snapshot.dongle_ppm));
  text(value, 1020, 164, g_snapshot.dongle_ppm != 0 ? kYellow : kGreen, 2, middle_left);
  draw_style_chips();
  const uint32_t half_span = g_snapshot.span_hz / 2u;
  const uint32_t left_hz = g_snapshot.frequency_hz > half_span
                               ? g_snapshot.frequency_hz - half_span
                               : 0;
  snprintf(value, sizeof(value), "%.3f", left_hz / 1000000.0);
  text(value, kPlotX, 250, kMuted, 1, middle_left);
  snprintf(value, sizeof(value), "%.3f MHz", g_snapshot.frequency_hz / 1000000.0);
  text(value, kPlotX + kPlotW / 2, 250, kCyan, 1);
  snprintf(value, sizeof(value), "%.3f", (g_snapshot.frequency_hz + half_span) / 1000000.0);
  text(value, kPlotX + kPlotW, 250, kMuted, 1, middle_right);
  M5.Display.fillRect(kPlotX, kPlotY, kPlotW, kPlotH, kBg);
  M5.Display.drawRect(kPlotX, kPlotY, kPlotW, kPlotH, kGrid);
  for (int i = 1; i < 5; ++i) {
    M5.Display.drawFastHLine(kPlotX, kPlotY + i * kPlotH / 5, kPlotW, kGrid);
    M5.Display.drawFastVLine(kPlotX + i * kPlotW / 5, kPlotY, kPlotH, kGrid);
  }
  draw_lora_channel_markers();
  M5.Display.drawRect(kPlotX, kWaterfallY, kPlotW, kWaterfallH, kCyan);
  M5.Display.setScrollRect(kPlotX + 1, kWaterfallY + 1, kPlotW - 2, kWaterfallH - 2,
                           kBg);
  card(846, 270, 382, 258);
  text("RECENT", 868, 294, kCyan, 2, middle_left);
  button(kOvScanBtn, "SCAN BAND", kCyan, g_snapshot.survey_active);
  button(kOvRecBtn, "RECORD IQ", kCyan);
  button(kOvSetupBtn, "LORA SETUP", kCyan);
  button(kOvChanBtn, "CHANNELS", kGreen);
  button(kOvLogBtn, g_snapshot.sd_logging ? "SD LOG ON" : "SD LOG OFF",
         g_snapshot.sd_logging ? kGreen : kCyan, g_snapshot.sd_logging);
}

void draw_overview_static() { draw_plot_static(); }

void draw_messages_static() {
  card(24, 136, 320, 492);
  text("CHANNELS", 40, 161, kCyan, 2, middle_left);
  button(kMsgEditChBtn, "EDIT CH", kGreen);
  M5.Display.drawFastHLine(34, 182, 300, kGrid);

  card(356, 136, 896, 492);
  button(kMsgLatestBtn, "LATEST", kCyan);
  button(kMsgClearBtn, "CLEAR CH", kCyan);
  M5.Display.drawFastHLine(368, 188, 872, kGrid);
}

void draw_nodes_static() {
  text("RECENTLY SEEN NODES", 40, 154, kCyan, 2, middle_left);
  card(32, 175, 770, 414);
  card(822, 175, 426, 414);
  text("SELECTED NODE", 844, 199, kCyan, 2, middle_left);
}

void draw_traffic_static() {
  card(28, 144, 1220, 464);
  text("DECODED TRAFFIC", 52, 170, kGreen, 2, middle_left);
  button(50, 188, 270, 44, g_traffic_details ? "MESSAGES" : "PACKET DETAILS",
         kCyan, g_traffic_details);
  button(334, 188, 270, 44, "SAVE LOG", kCyan);
  button(618, 188, 270, 44, "FILTER TYPE", kCyan);
  button(902, 188, 270, 44, "CLEAR EVENTS", kCyan);
}

void draw_map_label_control() {
  button(430,584,220,48,g_map_label_error?"SAVE FAILED":
      maps::preferences::labels(maps::preferences::Consumer::lora)?"LABELS ON":"LABELS OFF",kCyan);
}
void draw_map_controls() {
  button(26, 584, 190, 48, "NODE CENTER", kCyan);
  button(228, 584, 190, 48, "FOLLOW NODE", kCyan, g_follow_node);
  draw_map_label_control();
  button(664,584,200,48,"RECEIVER",kCyan);
  text("VERIFIED POSITIONS ONLY", 1060, 625, kMuted, 1);
}
void draw_map_static() {
  card(24, 138, 896, 452);
  text("GEOGRAPHIC MAP", 48, 165, kCyan, 2, middle_left);
  card(942, 138, 306, 452);
  text("SELECTED NODE", 966, 165, kCyan, 2, middle_left);
  draw_map_controls();
}

void draw_health_static() {
  // 5 cards aligned across x=24..1248 (256+10+236+10+256+10+236+10+200 = 1224 px).
  const char* titles[] = {"FREQUENCY", "REGION", "MONITOR", "ENCRYPTED", "NODES"};
  const int widths[] = {256, 236, 256, 236, 200};
  int x = 24;
  for (int i = 0; i < 5; ++i) {
    card(x, 138, widths[i], 92);
    text(titles[i], x + widths[i] / 2, 161, kGreen, 1);
    x += widths[i] + 10;
  }
  card(24, 248, 810, 310);
  text("SPECTRUM", 48, 273, kGreen, 2, middle_left);
  M5.Display.fillRect(42, 300, 770, 130, kBg);
  M5.Display.drawRect(42, 300, 770, 130, kGrid);
  card(854, 248, 394, 310);
  text("RECENT EVENTS", 878, 273, kGreen, 2, middle_left);
  button(kHealthScanBtn, "SCAN BAND", kCyan);
  button(kHealthRecBtn, "RECORD IQ", kCyan);
  button(kHealthExportBtn, "EXPORT LOG", kCyan);
  button(kHealthClearBtn, "CLEAR EVENTS", kCyan);
  button(kHealthResetUsbBtn, "RESET USB", kYellow);
}

void split_message(const char* value, size_t line_chars, char* first, char* second) {
  const size_t length = strlen(value);
  size_t split = std::min(length, line_chars);
  if (split < length) {
    for (size_t i = split; i > line_chars / 2; --i) {
      if (value[i - 1] == ' ' || value[i - 1] == ',') {
        split = value[i - 1] == ' ' ? i - 1 : i;
        break;
      }
    }
  }
  memcpy(first, value, split);
  first[split] = '\0';
  const char* remainder = value + split;
  while (*remainder == ' ') ++remainder;
  strlcpy(second, remainder, line_chars + 1);
  if (strlen(remainder) > line_chars) memcpy(second + line_chars - 3, "...", 4);
}

void format_event_time(char* output, size_t output_size, const Event& event,
                       uint32_t now_ms, bool include_age = true) {
  const uint32_t age = event.sender == 0 ? 0 : (now_ms - event.received_ms) / 1000u;
  if (event.received_utc == 0) {
    if (include_age)
      snprintf(output, output_size, "TIME NOT SET | %lus", static_cast<unsigned long>(age));
    else
      strlcpy(output, "TIME NOT SET", output_size);
    return;
  }
  const uint32_t day_seconds = event.received_utc % 86400u;
  if (include_age)
    snprintf(output, output_size, "%02lu:%02lu:%02luZ | %lus",
             static_cast<unsigned long>(day_seconds / 3600u),
             static_cast<unsigned long>((day_seconds / 60u) % 60u),
             static_cast<unsigned long>(day_seconds % 60u),
             static_cast<unsigned long>(age));
  else
    snprintf(output, output_size, "%02lu:%02lu:%02luZ",
             static_cast<unsigned long>(day_seconds / 3600u),
             static_cast<unsigned long>((day_seconds / 60u) % 60u),
             static_cast<unsigned long>(day_seconds % 60u));
}

void format_event_details(char* output, size_t output_size, const Event& event) {
  char destination[12]{};
  char signal[12] = "—";
  char snr[12] = "—";
  format_id(destination, sizeof(destination), event.destination);
  if (event.signal_tenths != INT16_MAX)
    snprintf(signal, sizeof(signal), "%.1f", event.signal_tenths / 10.0);
  if (event.snr_tenths != INT16_MAX)
    snprintf(snr, sizeof(snr), "%.1f", event.snr_tenths / 10.0);
  snprintf(output, output_size, "TO %s  ID %08lX  PORT %u  RSSI %s  SNR %s",
           destination, static_cast<unsigned long>(event.packet_id), event.port,
           signal, snr);
}

void format_channel_tag(uint8_t ch_idx, uint8_t ch_hash, char* out, size_t out_size) {
  if (ch_idx < lora_channels::kMaxChannels) {
    const auto ch = lora_channels::channel_at(ch_idx);
    const char* name = lora_channels::effective_name(ch, primary_fallback_channel_name());
    snprintf(out, out_size, "[#%u %s]", static_cast<unsigned>(ch_idx), name);
  } else if (ch_hash != 0) {
    snprintf(out, out_size, "[#0x%02X]", static_cast<unsigned>(ch_hash));
  } else {
    out[0] = '\0';
  }
}

void draw_event_row(const Event& event, int x, int y, int w) {
  M5.Display.fillRoundRect(x, y, w, 66, 8, kPanel);
  M5.Display.drawRoundRect(x, y, w, 66, 8, event.verified ? kGrid : kYellow);
  char sender[64];
  event_sender(event, sender, w >= 500 ? sizeof(sender) : 18, w >= 500);
  if (w >= 500) {
    char ch_tag[28]{};
    format_channel_tag(event.channel_index, event.channel_hash, ch_tag, sizeof(ch_tag));
    if (ch_tag[0]) {
      char header_line[96]{};
      snprintf(header_line, sizeof(header_line), "%s  %s", ch_tag, sender);
      if (has_non_ascii(header_line))
        text_utf8(header_line, x + 16, y + 19, event.verified ? kGreen : kYellow, 1.0f, middle_left);
      else
        text(header_line, x + 16, y + 19, event.verified ? kGreen : kYellow, 2, middle_left);
    } else if (has_non_ascii(sender)) {
      text_utf8(sender, x + 16, y + 19, event.verified ? kGreen : kYellow, 1.0f, middle_left);
    } else {
      text(sender, x + 16, y + 19, event.verified ? kGreen : kYellow, 2, middle_left);
    }
  } else {
    if (has_non_ascii(sender))
      text_utf8(sender, x + 16, y + 19, event.verified ? kGreen : kYellow, 1.0f, middle_left);
    else
      text(sender, x + 16, y + 19, event.verified ? kGreen : kYellow, 2, middle_left);
  }
  if (g_traffic_details) {
    char details[96]{};
    format_event_details(details, sizeof(details), event);
    text(details, x + 16, y + 46, TFT_WHITE, 2, middle_left);
  } else {
    const char* message = event.text[0] ? event.text
                                        : (event.encrypted ? "ENCRYPTED FRAME" : "WAITING");
    if (has_non_ascii(message)) {
      char clipped[116]{};
      truncate_utf8_px(message, w - 36, 1.5f, clipped, sizeof(clipped));
      text_utf8(clipped, x + 16, y + 46, TFT_WHITE, 1.5f, middle_left);
    } else {
      const size_t line_chars = std::min<size_t>(60, static_cast<size_t>((w - 32) / 18));
      char first[66]{}, second[66]{};
      split_message(message, line_chars, first, second);
      if (second[0] && strlen(first) <= sizeof(first) - 4) strcat(first, "...");
      text(first, x + 16, y + 46, TFT_WHITE, 3, middle_left);
    }
  }
  char received[32];
  format_event_time(received, sizeof(received), event, millis(),
                    g_view != View::traffic || g_traffic_details);
  text(received, x + w - 16, y + 19,
       event.received_utc ? kMuted : kYellow, 2, middle_right);
}

void draw_large_event_row(const Event& event, int x, int y, int w) {
  M5.Display.fillRoundRect(x, y, w, 94, 8, kPanel);
  M5.Display.drawRoundRect(x, y, w, 94, 8, event.verified ? kGrid : kYellow);
  char sender[24];
  event_sender(event, sender, sizeof(sender), false);
  if (has_non_ascii(sender))
    text_utf8(sender, x + 16, y + 18, event.verified ? kGreen : kYellow, 1.0f, middle_left);
  else
    text(sender, x + 16, y + 18, event.verified ? kGreen : kYellow, 2, middle_left);
  char received[32];
  format_event_time(received, sizeof(received), event, millis());
  text(received, x + w - 16, y + 18,
       event.received_utc ? kMuted : kYellow, 1, middle_right);
  const char* message = event.text[0] ? event.text
                                      : (event.encrypted ? "ENCRYPTED FRAME" : "WAITING");
  if (has_non_ascii(message)) {
    char lines[2][116]{};
    const size_t n = wrap_utf8_lines(message, w - 32, 1.25f, lines, 2);
    if (n >= 1) text_utf8(lines[0], x + 16, y + 48, TFT_WHITE, 1.25f, middle_left);
    if (n >= 2) text_utf8(lines[1], x + 16, y + 74, TFT_WHITE, 1.25f, middle_left);
  } else {
    char first[18]{}, second[18]{};
    split_message(message, 17, first, second);
    text(first, x + 16, y + 48, TFT_WHITE, 3, middle_left);
    if (second[0]) text(second, x + 16, y + 76, TFT_WHITE, 3, middle_left);
  }
}

void draw_overview_signal_line() {
  char value[64];
  if (g_snapshot.last_cfo_tenths_hz != INT32_MAX) {
    const float cfo_khz = g_snapshot.last_cfo_tenths_hz / 10000.0f;
    snprintf(value, sizeof(value), "CFO %+.1fk  SIG %.1f", static_cast<double>(cfo_khz),
             static_cast<double>(g_snapshot.relative_dbfs));
    text_opaque(value, 1216, 208, fabsf(cfo_khz) < 2.0f ? kGreen : kYellow, kPanel, 2, 430,
                middle_right);
  } else {
    snprintf(value, sizeof(value), "SIGNAL %.1f dBFS", g_snapshot.relative_dbfs);
    text_opaque(value, 1216, 208, kGreen, kPanel, 2, 430, middle_right);
  }
}

void draw_overview_recent_ages() {
  if (g_snapshot.survey_result_count || g_snapshot.event_count == 0) return;
  const uint32_t now_ms = millis();
  for (size_t i = 0; i < 2 && i < g_snapshot.event_count; ++i) {
    char received[32];
    format_event_time(received, sizeof(received), g_snapshot.events[i], now_ms);
    const int y = 316 + static_cast<int>(i) * 99;
    text_opaque(received, 862 + 350 - 16, y + 18,
                g_snapshot.events[i].received_utc ? kMuted : kYellow, kPanel, 1, 160,
                middle_right);
  }
}

void draw_overview_dynamic() {
  char value[64];
  draw_overview_signal_line();
  M5.Display.fillRect(854, 286, 366, 229, kPanel);
  if (g_snapshot.survey_result_count) {
    text("SCAN RESULTS", 868, 300, kCyan, 2, middle_left);
    text("RELATIVE ENERGY", 1204, 300, kMuted, 1, middle_right);
    for (size_t i = 0; i < g_snapshot.survey_result_count; ++i) {
      const auto& result = g_snapshot.survey_results[i];
      snprintf(value, sizeof(value), "%u  %.3f MHz", static_cast<unsigned>(i + 1),
               result.frequency_hz / 1000000.0);
      text(value, 868, 342 + static_cast<int>(i) * 52, TFT_WHITE, 2, middle_left);
      snprintf(value, sizeof(value), "%.1f dBFS", result.level_dbfs);
      text(value, 1204, 342 + static_cast<int>(i) * 52, kGreen, 2, middle_right);
    }
  } else {
    text("RECENT", 868, 300, kCyan, 2, middle_left);
    for (size_t i = 0; i < 2 && i < g_snapshot.event_count; ++i)
      draw_large_event_row(g_snapshot.events[i], 862, 316 + static_cast<int>(i) * 99, 350);
    if (g_snapshot.event_count == 0)
      text("WAITING FOR VERIFIED TRAFFIC", 1037, 410, kMuted, 1);
  }
}

void draw_nodes_ages_only() {
  const uint32_t now_ms = millis();
  for (size_t shown = 0; shown < 6; ++shown) {
    size_t snapshot_index = 0;
    const Node* node_ptr = visible_node_at(shown, &snapshot_index);
    if (!node_ptr) break;
    const Node& node = *node_ptr;
    const int y = 236 + static_cast<int>(shown) * 54;
    const bool selected = snapshot_index == g_snapshot.selected_node;
    char value[20];
    if (node.seen_ms == 0) strlcpy(value, "SAVED", sizeof(value));
    else snprintf(value, sizeof(value), "%lus", static_cast<unsigned long>(
        node.id == 0 ? 0 : (now_ms - node.seen_ms) / 1000u));
    text_opaque(value, 568, y + 23, kMuted, selected ? 0x1264 : kBg, 2, 100, middle_left);
  }
  if (g_node_details && g_snapshot.node_count > 0) {
    const Node& node = g_snapshot.nodes[
        std::min<size_t>(g_snapshot.selected_node, g_snapshot.node_count - 1)];
    char value[28];
    if (node.seen_ms == 0) strlcpy(value, "SAVED", sizeof(value));
    else snprintf(value, sizeof(value), "LAST %lus", static_cast<unsigned long>(
        node.id == 0 ? 0 : (now_ms - node.seen_ms) / 1000u));
    text_opaque(value, 854, 302, kCyan, kPanel, 2, 220, middle_left);
  }
}

void draw_nodes_dynamic() {
  M5.Display.fillRect(42, 195, 748, 380, kPanel);
  text("NAME", 62, 210, kCyan, 2, middle_left);
  text("HOPS", 356, 210, kCyan, 2, middle_left);
  text("BATTERY", 438, 210, kCyan, 2, middle_left);
  text("AGE", 568, 210, kCyan, 2, middle_left);
  text("SIGNAL", 678, 210, kCyan, 2, middle_left);
  size_t shown = 0;
  for (; shown < 6; ++shown) {
    size_t snapshot_index = 0;
    const Node* node_ptr = visible_node_at(shown, &snapshot_index);
    if (!node_ptr) break;
    const Node& node = *node_ptr;
    const int y = 236 + static_cast<int>(shown) * 54;
    const bool selected = snapshot_index == g_snapshot.selected_node;
    M5.Display.fillRoundRect(48, y, 736, 46, 7, selected ? 0x1264 : kBg);
    M5.Display.drawRoundRect(48, y, 736, 46, 7, selected ? kGreen : kGrid);
    char value[32];
    node_name(node, value, sizeof(value));
    if (node.favorite) draw_star(63, y + 23, kYellow);
    if (has_non_ascii(value)) {
      char clipped[36]{};
      truncate_utf8_px(value, node.favorite ? 260 : 280, 1.0f, clipped, sizeof(clipped));
      text_utf8(clipped, node.favorite ? 82 : 62, y + 23, selected ? kGreen : TFT_WHITE, 1.0f,
                middle_left);
    } else {
      char ascii_clip[23]{};
      strlcpy(ascii_clip, value, sizeof(ascii_clip));
      text(ascii_clip, node.favorite ? 82 : 62, y + 23, selected ? kGreen : TFT_WHITE, 2,
           middle_left);
    }
    snprintf(value, sizeof(value), "%s", node.hops == UINT8_MAX ? "—" : "HOPS");
    if (node.hops != UINT8_MAX) snprintf(value, sizeof(value), "%u", node.hops);
    text(value, 356, y + 23, TFT_WHITE, 2, middle_left);
    if (node.battery_percent == UINT8_MAX) strlcpy(value, "—", sizeof(value));
    else snprintf(value, sizeof(value), "%u%%", node.battery_percent);
    text(value, 450, y + 23, node.battery_percent == UINT8_MAX ? kMuted : kGreen, 2,
         middle_left);
    snprintf(value, sizeof(value), "%lus", static_cast<unsigned long>(
        node.id == 0 ? 0 : (millis() - node.seen_ms) / 1000u));
    if (node.seen_ms == 0) strlcpy(value, "SAVED", sizeof(value));
    text(value, 568, y + 23, kMuted, 2, middle_left);
    if (node.signal_tenths == INT16_MAX) strlcpy(value, "—", sizeof(value));
    else if (node.snr_tenths == INT16_MAX)
      snprintf(value, sizeof(value), "%d", static_cast<int>(node.signal_tenths / 10));
    else
      snprintf(value, sizeof(value), "%d/%d", static_cast<int>(node.signal_tenths / 10),
               static_cast<int>(node.snr_tenths / 10));
    text(value, 678, y + 23, TFT_WHITE, 2, middle_left);
  }
  if (shown == 0)
    text(g_node_filter == 0 ? "NO VERIFIED NODES" : "NO FAVORITE NODES", 416, 400,
         kMuted, 2);
  M5.Display.fillRect(842, 218, 388, 358, kPanel);
  const Node* node = g_snapshot.node_count ? &g_snapshot.nodes[
      std::min<size_t>(g_snapshot.selected_node, g_snapshot.node_count - 1)] : nullptr;
  char value[64];
  if (node) node_name(*node, value, sizeof(value));
  else strlcpy(value, "—", sizeof(value));
  if (node && node->favorite) draw_star(856, 236, kYellow);
  if (node && has_non_ascii(value)) {
    char clipped[40]{};
    truncate_utf8_px(value, node->favorite ? 340 : 362, 1.0f, clipped, sizeof(clipped));
    text_utf8(clipped, node->favorite ? 876 : 854, 236, kGreen, 1.0f, middle_left);
  } else {
    char ascii_clip[32]{};
    strlcpy(ascii_clip, value, node && node->favorite ? 29 : 31);
    text(ascii_clip, node && node->favorite ? 876 : 854, 236, node ? kGreen : kMuted, 2,
         middle_left);
  }
  if (node) {
    format_id(value, sizeof(value), node->id);
    text(value, 854, 268, TFT_WHITE, 2, middle_left);
    if (g_node_details) {
      snprintf(value, sizeof(value), "LAST %lus", static_cast<unsigned long>(
          node->id == 0 ? 0 : (millis() - node->seen_ms) / 1000u));
      if (node->seen_ms == 0) strlcpy(value, "SAVED", sizeof(value));
      text(value, 854, 302, kCyan, 2, middle_left);
      format_coord(value, sizeof(value), node->latitude_e7);
      text(value, 854, 334, TFT_WHITE, 2, middle_left);
      format_coord(value, sizeof(value), node->longitude_e7);
      text(value, 854, 366, TFT_WHITE, 2, middle_left);
      if (node->signal_tenths == INT16_MAX && node->snr_tenths == INT16_MAX)
        strlcpy(value, "RSSI —   SNR —", sizeof(value));
      else if (node->signal_tenths == INT16_MAX)
        snprintf(value, sizeof(value), "RSSI —   SNR %.1f", node->snr_tenths / 10.0);
      else if (node->snr_tenths == INT16_MAX)
        snprintf(value, sizeof(value), "RSSI %d   SNR —", node->signal_tenths / 10);
      else
        snprintf(value, sizeof(value), "RSSI %d   SNR %.1f", node->signal_tenths / 10,
                 node->snr_tenths / 10.0);
      text(value, 854, 398, kCyan, 2, middle_left);
      if (node->battery_percent == UINT8_MAX && node->hops == UINT8_MAX)
        strlcpy(value, "BAT —   HOPS —", sizeof(value));
      else if (node->battery_percent == UINT8_MAX)
        snprintf(value, sizeof(value), "BAT —   HOPS %u", node->hops);
      else if (node->hops == UINT8_MAX)
        snprintf(value, sizeof(value), "BAT %u%%   HOPS —", node->battery_percent);
      else
        snprintf(value, sizeof(value), "BAT %u%%   HOPS %u", node->battery_percent,
                 node->hops);
      text(value, 854, 430, TFT_WHITE, 2, middle_left);
    } else {
      text("PRESS VIEW DETAILS", 854, 334, kMuted, 2, middle_left);
    }
  }
  text(g_snapshot.log_status[0] ? g_snapshot.log_status : "EXPORTS RECENT EVENTS",
       1036, 460, kMuted, 2);
  button(840, 478, 190, 44, g_node_filter == 0 ? "FILTER: ALL" : "FAVORITES", kCyan,
         g_node_filter != 0);
  button(1040, 478, 190, 44, "FAVORITE", node && node->favorite ? kYellow : kCyan,
         node && node->favorite);
  button(840, 532, 190, 44, g_node_details ? "HIDE DETAILS" : "VIEW DETAILS", kCyan,
         g_node_details);
  button(1040, 532, 190, 44, "EXPORT LOG", kCyan);
}

void draw_messages_dynamic() {
  const auto table = lora_channels::snapshot();
  uint8_t enabled[lora_channels::kMaxChannels]{};
  const size_t enabled_n = collect_enabled_channels(enabled);
  bool selected_valid = false;
  for (size_t i = 0; i < enabled_n; ++i) {
    if (enabled[i] == g_msg_channel) {
      selected_valid = true;
      break;
    }
  }
  if (!selected_valid) {
    g_msg_channel = enabled[0];
    g_msg_offset = 0;
  }
  lora_messages::clear_unread(g_msg_channel);

  // Left column: channel list (x=32..336, y=188..620)
  M5.Display.fillRect(30, 186, 308, 434, kPanel);
  for (size_t row = 0; row < enabled_n; ++row) {
    const uint8_t ch_idx = enabled[row];
    const int y = 188 + static_cast<int>(row) * 54;
    const bool selected = (ch_idx == g_msg_channel);
    M5.Display.fillRoundRect(34, y, 300, 48, 8, selected ? 0x1264 : kBg);
    M5.Display.drawRoundRect(34, y, 300, 48, 8, selected ? kGreen : kGrid);

    lora_channels::ResolvedChannel res{};
    (void)lora_channels::resolve_channel(table, ch_idx, primary_fallback_channel_name(), &res);
    char label[40]{};
    snprintf(label, sizeof(label), "#%u %s", static_cast<unsigned>(ch_idx), res.effective_name);
    char clipped_label[40]{};
    truncate_utf8_px(label, 224, 1.0f, clipped_label, sizeof(clipped_label));
    text_utf8(clipped_label, 44, y + 16, selected ? kGreen : TFT_WHITE, 1.0f, middle_left);

    const uint16_t unread_n = lora_messages::unread(ch_idx);
    const size_t msg_n = lora_messages::count(ch_idx);
    if (unread_n > 0) {
      char badge[12];
      snprintf(badge, sizeof(badge), "+%u", static_cast<unsigned>(std::min<uint16_t>(unread_n, 99)));
      M5.Display.fillRoundRect(284, y + 6, 42, 20, 6, kGreen);
      text(badge, 305, y + 16, TFT_BLACK, 1);
    } else if (msg_n > 0) {
      char cnt[12];
      snprintf(cnt, sizeof(cnt), "%u", static_cast<unsigned>(msg_n));
      text(cnt, 324, y + 16, kMuted, 1, middle_right);
    } else {
      char hbuf[10];
      snprintf(hbuf, sizeof(hbuf), "#%02X", static_cast<unsigned>(res.hash));
      text(hbuf, 324, y + 16, kMuted, 1, middle_right);
    }

    lora_messages::Message preview{};
    if (lora_messages::latest_preview(ch_idx, &preview)) {
      char pclip[48]{};
      truncate_utf8_px(preview.text, 276, 1.0f, pclip, sizeof(pclip));
      text_utf8(pclip, 44, y + 36, kMuted, 1.0f, middle_left);
    } else {
      text("No messages yet", 44, y + 36, kMuted, 1, middle_left);
    }
  }

  // Right column header (channel name + PSK summary + hash)
  M5.Display.fillRect(368, 142, 570, 42, kPanel);
  lora_channels::ResolvedChannel active_res{};
  (void)lora_channels::resolve_channel(table, g_msg_channel, primary_fallback_channel_name(),
                                       &active_res);
  char psk_sum[32]{};
  lora_channels::format_psk_summary(table.channels[g_msg_channel], psk_sum, sizeof(psk_sum));
  char title_buf[48]{};
  snprintf(title_buf, sizeof(title_buf), "#%u %s", static_cast<unsigned>(g_msg_channel),
           active_res.effective_name);
  text_utf8(title_buf, 374, 155, kGreen, 1.25f, middle_left);
  char sub_buf[80]{};
  snprintf(sub_buf, sizeof(sub_buf), "%s  |  PSK %s  |  HASH 0x%02X",
           g_msg_channel == 0 ? "PRIMARY" : "SECONDARY", psk_sum,
           static_cast<unsigned>(active_res.hash));
  text(sub_buf, 374, 176, kCyan, 1, middle_left);

  // Right column message list (x=368..1244, y=194..620)
  M5.Display.fillRect(366, 192, 878, 428, kPanel);
  const size_t total = lora_messages::count(g_msg_channel);
  const size_t max_off = message_max_offset(g_msg_channel);
  g_msg_offset = std::min(g_msg_offset, max_off);
  const size_t visible = std::min(kMessageRows, total > g_msg_offset ? total - g_msg_offset : 0);

  const uint32_t now_ms = millis();
  for (size_t i = 0; i < visible; ++i) {
    lora_messages::Message msg{};
    if (!lora_messages::get_newest(g_msg_channel, g_msg_offset + i, &msg)) break;
    const int y = 196 + static_cast<int>(i) * 104;
    M5.Display.fillRoundRect(368, y, 804, 98, 9, kBg);
    M5.Display.drawRoundRect(368, y, 804, 98, 9, kGrid);

    // Resolve live sender name from NodeDB (falls back to stored sender_name or !ID)
    char sender[48]{};
    const Node* node = find_node(msg.sender);
    if (node != nullptr && node->name[0]) {
      snprintf(sender, sizeof(sender), "%s (!%08lX)", node->name,
               static_cast<unsigned long>(msg.sender));
    } else if (msg.sender_name[0]) {
      snprintf(sender, sizeof(sender), "%s (!%08lX)", msg.sender_name,
               static_cast<unsigned long>(msg.sender));
    } else {
      format_id(sender, sizeof(sender), msg.sender);
    }
    char clipped_sender[52]{};
    truncate_utf8_px(sender, 430, 1.0f, clipped_sender, sizeof(clipped_sender));
    text_utf8(clipped_sender, 382, y + 18, kGreen, 1.0f, middle_left);

    // Metadata on top-right: time/age + hops + SNR
    char meta[56]{};
    char tbuf[20]{};
    if (msg.received_utc != 0) {
      const uint32_t ds = msg.received_utc % 86400u;
      snprintf(tbuf, sizeof(tbuf), "%02lu:%02lu:%02luZ",
               static_cast<unsigned long>(ds / 3600u),
               static_cast<unsigned long>((ds / 60u) % 60u),
               static_cast<unsigned long>(ds % 60u));
    } else if (msg.received_ms != 0) {
      snprintf(tbuf, sizeof(tbuf), "%lus ago",
               static_cast<unsigned long>((now_ms - msg.received_ms) / 1000u));
    } else {
      strlcpy(tbuf, "SAVED", sizeof(tbuf));
    }
    char hbuf[12]{};
    if (msg.hops != UINT8_MAX) snprintf(hbuf, sizeof(hbuf), " %uh", static_cast<unsigned>(msg.hops));
    char sbuf[16]{};
    if (msg.snr_tenths != INT16_MAX)
      snprintf(sbuf, sizeof(sbuf), " %+.1fdB", msg.snr_tenths / 10.0);
    snprintf(meta, sizeof(meta), "%s%s%s", tbuf, hbuf, sbuf);
    text(meta, 1158, y + 18, kMuted, 1, middle_right);

    // Body: wrapped UTF-8 text via efontJA_16 (scale 1.5 => 24 px crisp Japanese + ASCII)
    char lines[2][116]{};
    const size_t line_n = wrap_utf8_lines(msg.text, 774, 1.5f, lines, 2);
    if (line_n >= 1) text_utf8(lines[0], 382, y + 48, TFT_WHITE, 1.5f, middle_left);
    if (line_n >= 2) text_utf8(lines[1], 382, y + 78, TFT_WHITE, 1.5f, middle_left);
  }

  if (total == 0) {
    char empty[80]{};
    snprintf(empty, sizeof(empty), "NO MESSAGES ON #%u %s YET",
             static_cast<unsigned>(g_msg_channel), active_res.effective_name);
    text_utf8(empty, 770, 384, kMuted, 1.25f, middle_center);
    char hint[72]{};
    snprintf(hint, sizeof(hint), "Listening on %.3f MHz  (hash 0x%02X)",
             g_snapshot.frequency_hz / 1000000.0, static_cast<unsigned>(active_res.hash));
    text(hint, 770, 424, kMuted, 1);
  }

  const bool can_up = g_msg_offset > 0;
  const bool can_dn = g_msg_offset < max_off;
  button(kMsgUpBtn, "^", can_up ? kCyan : kMuted);
  button(kMsgDnBtn, "v", can_dn ? kCyan : kMuted);
  if (total > 0) {
    char page[20]{};
    snprintf(page, sizeof(page), "%u-%u/%u", static_cast<unsigned>(g_msg_offset + 1),
             static_cast<unsigned>(g_msg_offset + visible), static_cast<unsigned>(total));
    text(page, kMsgUpBtn.x + kMsgUpBtn.w / 2, 404, kMuted, 1);
  }
}

void draw_traffic_dynamic() {
  M5.Display.fillRect(42, 240, 1196, 362, kPanel);
  const size_t event_count = visible_event_count();
  g_traffic_offset = std::min(g_traffic_offset, traffic_max_offset());
  const size_t visible =
      std::min(kTrafficRows, event_count > g_traffic_offset ? event_count - g_traffic_offset : 0);
  for (size_t i = 0; i < visible; ++i) {
    Event event{};
    if (visible_event_at(g_traffic_offset + i, &event))
      draw_event_row(event, 50, 246 + static_cast<int>(i) * 72, 1116);
  }
  if (event_count == 0) text("WAITING FOR DECODED TRAFFIC", 610, 390, kMuted, 2);
  char value[48];
  M5.Display.fillRect(920, 158, 310, 24, kPanel);
  snprintf(value, sizeof(value), "FILTER: %s", g_traffic_filter == 0 ? "ALL" : "SUPPORTED");
  text(value, 1220, 170, kCyan, 1, middle_right);
  const bool can_scroll_up = g_traffic_offset > 0;
  const bool can_scroll_down = g_traffic_offset < traffic_max_offset();
  button(kTrafUpBtn, "^", can_scroll_up ? kCyan : kMuted);
  button(kTrafDnBtn, "v", can_scroll_down ? kCyan : kMuted);
  if (event_count) {
    snprintf(value, sizeof(value), "%u-%u/%u",
             static_cast<unsigned>(g_traffic_offset + 1),
             static_cast<unsigned>(g_traffic_offset + visible),
             static_cast<unsigned>(event_count));
    text(value, kTrafUpBtn.x + kTrafUpBtn.w / 2, 422, kMuted, 1);
  }
}

void draw_map_dynamic(bool details=true) {
  static EXT_RAM_BSS_ATTR maps::FrameInfo map_info;
  g_map_revision_seen=maps::revision();
  const Node* center = g_follow_node ? followed_node() : g_snapshot.node_count ? &g_snapshot.nodes[
      std::min<size_t>(g_snapshot.selected_node, g_snapshot.node_count - 1)] : nullptr;
  if(!g_map_center_set) {
    const auto location=receiver_location::snapshot();
    if(location.configured)center_map(location.latitude_e7,location.longitude_e7);
    if(!g_map_center_set)follow_selected_position();
  }
  if (g_follow_node) follow_selected_position();
  if (!g_map_center_set) {
    M5.Display.fillRect(kMapX,kMapY,kMapW,kMapH,kBg);
    text("NO MAPPABLE POSITION", 470, 350, kMuted, 2);
    text("Set receiver location or select a positioned node.",470,390,kMuted,1);
  } else {
    const auto location=receiver_location::snapshot();
    const auto map=maps::draw_camera(M5.Display,g_map_camera,kMapX,kMapY,
        kBg,kGrid,kMuted,location.map_pack,maps::preferences::labels(maps::preferences::Consumer::lora));
    map_info=map.frame;
    M5.Display.setClipRect(kMapX,kMapY,kMapW,kMapH-24);
    int receiver_x=0,receiver_y=0;
    if(location.configured&&maps::project(map,location.latitude_e7,location.longitude_e7,&receiver_x,&receiver_y)) {
      M5.Display.drawCircle(receiver_x,receiver_y,8,kYellow);
      text("RX",receiver_x+10,receiver_y+12,kYellow,1,middle_left);
    }
    struct MapLabel {int x=0,y=0,width=0,left=0,top=0;bool visible=false,selected=false,placed=false;};
    static EXT_RAM_BSS_ATTR MapLabel labels[kNodeCapacity];
    const size_t count=std::min<size_t>(g_snapshot.node_count,kNodeCapacity);
    for (size_t i = 0; i < count; ++i) {
      labels[i]=MapLabel{};
      const Node& node = g_snapshot.nodes[i];
      if (!has_map_position(node)) continue;
      int x = 0, y = 0;
      if (!maps::project(map,node.latitude_e7,node.longitude_e7,&x,&y))continue;
      const bool selected = g_follow_node ? node.id==g_follow_node_id : i==g_snapshot.selected_node;
      const uint16_t color = selected ? kGreen : kCyan;
      M5.Display.drawCircle(x, y, selected ? 13 : 9, color);
      M5.Display.fillCircle(x, y, 3, color);
      char value[32]; node_name(node, value, sizeof(value));
      M5.Display.setTextSize(2);
      labels[i].x=x;labels[i].y=y;labels[i].width=static_cast<int>(M5.Display.textWidth(value));
      labels[i].visible=true;labels[i].selected=selected;
    }
    const auto intersects=[](int l,int t,int w,int h,int other_l,int other_t,int other_w,int other_h) {
      return l<other_l+other_w&&l+w>other_l&&t<other_t+other_h&&t+h>other_t;
    };
    // Selected/followed node gets first choice. Nearby alternatives keep labels
    // readable; crowded names remain in Nodes instead of overwriting each other.
    for(int pass=0;pass<2;++pass)for(size_t i=0;i<count;++i) {
      auto& label=labels[i];
      if(!label.visible||label.selected!=(pass==0))continue;
      for(int row=0;row<5&&!label.placed;++row)for(int side=0;side<2&&!label.placed;++side) {
        constexpr int offsets[]={-6,-32,20,-58,46};
        const int left=std::clamp(side?label.x-14-label.width:label.x+14,kMapX+4,
            std::max(kMapX+4,kMapX+kMapW-4-label.width));
        const int top=label.y+offsets[row]-12;
        if(label.width<=0||left+label.width>kMapX+kMapW-4||top<kMapY+4||top+24>kMapY+kMapH-24)continue;
        bool blocked=intersects(left,top,label.width,24,kMapZoomX-2,kMapZoomY-2,
            kMapZoomSize+4,kMapZoomStep+kMapZoomSize+4);
        for(size_t j=0;!blocked&&j<count;++j) {
          const auto& other=labels[j];
          if(other.placed)blocked=intersects(left-2,top-2,label.width+4,28,
              other.left,other.top,other.width,24);
          if(!blocked&&j!=i&&other.visible)blocked=intersects(left,top,label.width,24,
              other.x-11,other.y-11,22,22);
        }
        if(blocked)continue;
        label.left=left;label.top=top;label.placed=true;
        char value[32];node_name(g_snapshot.nodes[i],value,sizeof(value));
        text(value,left,top+12,label.selected?kGreen:kCyan,2,middle_left);
      }
    }
    M5.Display.clearClipRect();
    button(kMapZoomX,kMapZoomY,kMapZoomSize,kMapZoomSize,"+",kCyan);
    button(kMapZoomX,kMapZoomY+kMapZoomStep,kMapZoomSize,kMapZoomSize,"-",kCyan);
  }
  if(!details)return;
  M5.Display.fillRect(960, 190, 270, 370, kPanel);
  char value[64];
  if (center) {
    node_name(*center, value, sizeof(value)); text(value, 970, 210, kGreen, 2, middle_left);
    format_coord(value, sizeof(value), center->latitude_e7); text(value, 970, 252, TFT_WHITE, 1, middle_left);
    format_coord(value, sizeof(value), center->longitude_e7); text(value, 970, 284, TFT_WHITE, 1, middle_left);
  } else text("NO NODE SELECTED", 1095, 320, kMuted, 2);
  text(g_follow_node ? (center&&has_map_position(*center)?"FOLLOWING":"WAITING POSITION") : "FREE MAP", 970, 350,
       g_follow_node ? kGreen : kCyan, 2, middle_left);
  text("OFFLINE MAP", 970, 390, kMuted, 1, middle_left);
  text(g_map_center_set ? map_info.title : "NO VERIFIED CENTER",970,420,kMuted,1,middle_left);
  text(g_map_center_set ? map_info.status : "",970,450,kMuted,1,middle_left);
  std::snprintf(value,sizeof(value),"ZOOM %u",g_map_camera.zoom);
  text(g_map_center_set?value:"",970,500,kMuted,2,middle_left);
}

void draw_messages_ages_only() {
  const size_t total = lora_messages::count(g_msg_channel);
  const size_t visible = std::min(kMessageRows, total > g_msg_offset ? total - g_msg_offset : 0);
  const uint32_t now_ms = millis();
  for (size_t i = 0; i < visible; ++i) {
    lora_messages::Message msg{};
    if (!lora_messages::get_newest(g_msg_channel, g_msg_offset + i, &msg)) break;
    if (msg.received_utc != 0 || msg.received_ms == 0) continue;
    const int y = 196 + static_cast<int>(i) * 104;
    char meta[56]{};
    char hbuf[12]{};
    if (msg.hops != UINT8_MAX) snprintf(hbuf, sizeof(hbuf), " %uh", static_cast<unsigned>(msg.hops));
    char sbuf[16]{};
    if (msg.snr_tenths != INT16_MAX)
      snprintf(sbuf, sizeof(sbuf), " %+.1fdB", msg.snr_tenths / 10.0);
    snprintf(meta, sizeof(meta), "%lus ago%s%s",
             static_cast<unsigned long>((now_ms - msg.received_ms) / 1000u), hbuf, sbuf);
    text_opaque(meta, 1158, y + 18, kMuted, kBg, 1, 200, middle_right);
  }
}

void draw_traffic_ages_only() {
  if (!g_traffic_details) return;
  const size_t event_count = visible_event_count();
  const size_t visible =
      std::min(kTrafficRows, event_count > g_traffic_offset ? event_count - g_traffic_offset : 0);
  const uint32_t now_ms = millis();
  for (size_t i = 0; i < visible; ++i) {
    Event event{};
    if (!visible_event_at(g_traffic_offset + i, &event)) break;
    char received[32];
    format_event_time(received, sizeof(received), event, now_ms, true);
    const int y = 246 + static_cast<int>(i) * 72;
    text_opaque(received, 50 + 1116 - 16, y + 19,
                event.received_utc ? kMuted : kYellow, kPanel, 2, 260, middle_right);
  }
}

void draw_health_dynamic(bool include_events = true) {
  char value[48];
  // Single-pass opaque metric updates inside the 5 top cards (centers: 152, 408, 664, 920, 1148).
  snprintf(value, sizeof(value), "%.3f MHz", g_snapshot.frequency_hz / 1000000.0);
  text_opaque(value, 152, 196, TFT_WHITE, kPanel, 2, 236, middle_center);
  text_opaque(g_snapshot.region[0] ? g_snapshot.region : "US", 408, 196, TFT_WHITE, kPanel, 2, 216,
              middle_center);
  text_opaque(g_snapshot.running ? "PASSIVE RX" : "STOPPED", 664, 196,
              g_snapshot.running ? kGreen : kMuted, kPanel, 2, 236, middle_center);
  snprintf(value, sizeof(value), "%lu", static_cast<unsigned long>(g_snapshot.encrypted_frames));
  text_opaque(value, 920, 196, g_snapshot.encrypted_frames ? kYellow : TFT_WHITE, kPanel, 2, 216,
              middle_center);
  snprintf(value, sizeof(value), "%u", g_snapshot.node_count);
  text_opaque(value, 1148, 196, kGreen, kPanel, 2, 180, middle_center);
  if (include_events) {
    M5.Display.fillRect(870, 290, 360, 240, kPanel);
    draw_event_row(g_snapshot.events[0], 880, 306, 340);
    draw_event_row(g_snapshot.events[1], 880, 382, 340);
  }
  snprintf(value, sizeof(value), "RATE %.3f MSPS", g_snapshot.effective_sps / 1000000.0);
  text_opaque(value, 60, 548, kGreen, kPanel, 1, 240, middle_left);
  snprintf(value, sizeof(value), "USB %lu  DROP %lu  CRC %lu  PPM %+d",
           static_cast<unsigned long>(g_snapshot.usb_overruns),
           static_cast<unsigned long>(g_snapshot.consumer_drops),
           static_cast<unsigned long>(g_snapshot.crc_ok),
           static_cast<int>(g_snapshot.dongle_ppm));
  text_opaque(value, 310, 548, kCyan, kPanel, 1, 310, middle_left);
  if (g_snapshot.last_cfo_tenths_hz != INT32_MAX && g_snapshot.frequency_hz > 0) {
    const double cfo_hz = g_snapshot.last_cfo_tenths_hz / 10.0;
    const double cfo_ppm = cfo_hz * 1.0e6 / static_cast<double>(g_snapshot.frequency_hz);
    snprintf(value, sizeof(value), "CFO %+.0fHz (%+.1fppm)", cfo_hz, cfo_ppm);
    text_opaque(value, 820, 548, std::fabs(cfo_ppm) < 2.5 ? kGreen : kYellow, kPanel, 1, 200,
                middle_right);
  } else {
    text_opaque("", 820, 548, kMuted, kPanel, 1, 200, middle_right);
  }
}

void draw_action_buttons() {
  if (g_view != View::overview && g_view != View::rf_health) return;
  char scan_label[24] = "SCAN BAND";
  if (g_snapshot.survey_active) {
    snprintf(scan_label, sizeof(scan_label), "SCANNING %lu/%u",
             static_cast<unsigned long>(g_snapshot.survey_progress),
             static_cast<unsigned>(lora_channel::survey_span_count()));
  }
  const int scan_x = g_view == View::overview ? kOvScanBtn.x : kHealthScanBtn.x;
  const int record_x = g_view == View::overview ? kOvRecBtn.x : kHealthRecBtn.x;
  const int width = g_view == View::overview ? kOvScanBtn.w : kHealthScanBtn.w;
  button(scan_x, 578, width, 48, scan_label,
         g_snapshot.survey_active ? kGreen : kCyan, g_snapshot.survey_active);
  const char* record_label = g_snapshot.iq_recording ? "CAPTURING IQ"
                             : g_snapshot.iq_busy ? "DECODING IQ"
                             : g_snapshot.iq_ready ? "SAVE IQ"
                                                   : "RECORD IQ";
  button(record_x, 578, width, 48, record_label,
         g_snapshot.iq_recording ? kGreen : kCyan, g_snapshot.iq_recording);
}

void draw_dynamic() {
  if (g_view == View::overview) draw_overview_dynamic();
  else if (g_view == View::messages) draw_messages_dynamic();
  else if (g_view == View::nodes) draw_nodes_dynamic();
  else if (g_view == View::traffic) draw_traffic_dynamic();
  else if (g_view == View::map) draw_map_dynamic();
  else draw_health_dynamic(true);
  draw_action_buttons();
}

void draw_channels_overlay() {
  M5.Display.fillRoundRect(kOverlay.x, kOverlay.y, kOverlay.w, kOverlay.h, 14, kBg);
  M5.Display.drawRoundRect(kOverlay.x, kOverlay.y, kOverlay.w, kOverlay.h, 14, kCyan);
  text("LORA SETUP", kOverlay.x + 26, kOverlay.y + 30, kCyan, 2, middle_left);
  button(kTabPresetBtn, "PRESET", g_picker_tab == 0 ? kGreen : kCyan, g_picker_tab == 0);
  button(kTabManualBtn, "MANUAL", g_picker_tab == 1 ? kYellow : kCyan, g_picker_tab == 1);
  button(kCloseBtn, "CLOSE", kYellow);
  M5.Display.drawFastHLine(kOverlay.x + 20, kOverlay.y + 58, kOverlay.w - 40, kGrid);

  char value[120];
  char sub[96];
  char bw_text[16];
  format_bw_short(g_snapshot.bandwidth_hz, bw_text, sizeof(bw_text));
  const auto& reg = lora_channel::region(g_snapshot.region_index);
  const char* eff_ch = g_snapshot.channel_name[0]
                           ? g_snapshot.channel_name
                           : (g_snapshot.use_preset
                                  ? lora_channel::preset_info(g_snapshot.preset_index).display_name
                                  : "Custom");

  if (g_picker_tab == 0) {
    // Row 1: REGION
    text("REGION", kOverlay.x + 28, 228, kCyan, 2, middle_left);
    button(kRegPrevBtn, "<", kCyan);
    text(reg.code, 570, 218, kGreen, 3);
    if (reg.note && reg.note[0]) {
      snprintf(sub, sizeof(sub), "%.1f-%.1f MHz  [%s]",
               reg.start_hz / 1000000.0, reg.end_hz / 1000000.0, reg.note);
    } else {
      snprintf(sub, sizeof(sub), "%.1f - %.1f MHz",
               reg.start_hz / 1000000.0, reg.end_hz / 1000000.0);
    }
    text(sub, 570, 246, kMuted, 1);
    button(kRegNextBtn, ">", kCyan);
    button(kRegDefBtn, "REGION DEFAULT", kCyan);

    // Row 2: PRESET
    text("PRESET", kOverlay.x + 28, 302, kCyan, 2, middle_left);
    button(kPrePrevBtn, "<", kCyan);
    if (g_snapshot.use_preset) {
      const auto& pinfo = lora_channel::preset_info(g_snapshot.preset_index);
      text(pinfo.display_name, 570, 292, TFT_WHITE, 3);
    } else {
      text("MANUAL MODE", 570, 292, kYellow, 3);
    }
    snprintf(sub, sizeof(sub), "SF%u  BW %s  CR 4/%u  LDRO %s",
             g_snapshot.sf, bw_text, g_snapshot.cr, g_snapshot.ldro_effective ? "ON" : "OFF");
    text(sub, 570, 320, g_snapshot.ldro_effective ? kYellow : kMuted, 1);
    button(kPreNextBtn, ">", kCyan);
    button(kPreLongFastBtn, "LONGFAST",
           g_snapshot.use_preset && g_snapshot.preset_index == 0 ? kGreen : kCyan,
           g_snapshot.use_preset && g_snapshot.preset_index == 0);

    // Row 3: SLOT
    text("SLOT", kOverlay.x + 28, 376, kCyan, 2, middle_left);
    button(kSlotPrevBtn, "<", kCyan);
    if (g_snapshot.override_frequency_hz != 0) {
      snprintf(value, sizeof(value), "OVERRIDE");
      text(value, 570, 366, kYellow, 3);
      snprintf(sub, sizeof(sub), "%.3f MHz  (MANUAL OVERRIDE)",
               g_snapshot.frequency_hz / 1000000.0);
    } else if (g_snapshot.channel_count == 0) {
      text("BAND MID", 570, 366, kYellow, 3);
      snprintf(sub, sizeof(sub), "%.3f MHz  (BW > BAND SPAN)",
               g_snapshot.frequency_hz / 1000000.0);
    } else {
      snprintf(value, sizeof(value), "%u / %u", g_snapshot.channel_slot,
               g_snapshot.channel_count);
      text(value, 570, 366, TFT_WHITE, 3);
      uint8_t arib_ch[8]{};
      const float bw_khz = g_snapshot.use_preset
                               ? lora_channel::preset_info(g_snapshot.preset_index).bw_khz
                               : lora_channel::bandwidth_option(g_snapshot.bw_option_index).bw_khz;
      const size_t arib_n = lora_channel::jp_arib_unit_channels(
          g_snapshot.region_index, g_snapshot.channel_slot, bw_khz, arib_ch, std::size(arib_ch));
      if (arib_n > 0) {
        char chs[32]{};
        for (size_t i = 0; i < arib_n; ++i) {
          char tmp[8];
          snprintf(tmp, sizeof(tmp), "%s%u", i ? "," : "", static_cast<unsigned>(arib_ch[i]));
          strlcat(chs, tmp, sizeof(chs));
        }
        snprintf(sub, sizeof(sub), "%.3f MHz   ARIB ch %s   DEF %u",
                 g_snapshot.frequency_hz / 1000000.0, chs, g_snapshot.default_slot);
      } else {
        snprintf(sub, sizeof(sub), "%.3f MHz   DEFAULT SLOT %u",
                 g_snapshot.frequency_hz / 1000000.0, g_snapshot.default_slot);
      }
    }
    text(sub, 570, 394,
         g_snapshot.override_frequency_hz == 0 && g_snapshot.channel_slot == g_snapshot.default_slot
             ? kGreen : kMuted, 1);
    button(kSlotNextBtn, ">", kCyan);
    const bool at_default = g_snapshot.override_frequency_hz == 0 &&
                            g_snapshot.channel_slot == g_snapshot.default_slot;
    button(kSlotDefBtn, "DEFAULT SLOT", at_default ? kGreen : kCyan, at_default);

    // Row 4: RTL PPM & AUTO CAL
    M5.Display.drawFastHLine(kOverlay.x + 20, 418, kOverlay.w - 40, kGrid);
    text("RTL PPM", kOverlay.x + 28, 458, kCyan, 2, middle_left);
    button(kPpmM5Btn, "-5", kCyan);
    button(kPpmM1Btn, "-1", kCyan);
    snprintf(value, sizeof(value), "%+d ppm", static_cast<int>(g_snapshot.dongle_ppm));
    text(value, 533, 458, g_snapshot.dongle_ppm == 0 ? TFT_WHITE : kGreen, 3);
    button(kPpmP1Btn, "+1", kCyan);
    button(kPpmP5Btn, "+5", kCyan);
    const bool have_cfo = g_snapshot.last_cfo_tenths_hz != INT32_MAX && g_snapshot.frequency_hz > 0;
    button(kPpmAutoBtn, "AUTO CAL", have_cfo ? kGreen : kMuted, have_cfo);
    button(kPpmZeroBtn, "0 PPM", kCyan);

    // Bottom Summary Card
    card(144, 502, 996, 110, kGrid);
    snprintf(value, sizeof(value), "TUNED %.3f MHz   |   CH: %s   |   PSK: %s",
             g_snapshot.frequency_hz / 1000000.0, eff_ch,
             g_snapshot.psk_summary[0] ? g_snapshot.psk_summary : "DEFAULT (AQ==)");
    text(value, 642, 528, TFT_WHITE, 2);
    if (have_cfo) {
      const double cfo_hz = g_snapshot.last_cfo_tenths_hz / 10.0;
      const double cfo_ppm = cfo_hz * 1.0e6 / static_cast<double>(g_snapshot.frequency_hz);
      char snr_s[16] = "--", sig_s[16] = "--";
      if (g_snapshot.last_snr_tenths != INT16_MAX)
        snprintf(snr_s, sizeof(snr_s), "%+.1f dB", g_snapshot.last_snr_tenths / 10.0);
      if (g_snapshot.last_signal_tenths != INT16_MAX)
        snprintf(sig_s, sizeof(sig_s), "%.1f dBFS", g_snapshot.last_signal_tenths / 10.0);
      snprintf(value, sizeof(value), "LAST PKT CFO: %+.0f Hz (%+.1f ppm)   |   SNR %s   |   RSSI %s",
               cfo_hz, cfo_ppm, snr_s, sig_s);
      text(value, 642, 560, std::fabs(cfo_ppm) < 2.5 ? kGreen : kYellow, 2);
    } else {
      text("LAST PKT CFO: WAITING FOR DECODED PACKET", 642, 560, kMuted, 2);
    }
    text("AUTO CAL calibrates non-TCXO dongles (FC0013/R820T) from measured packet CFO",
         642, 592, kMuted, 1);
  } else {
    // MANUAL TAB: 2-column x 5-row full Meshtastic manual parameter panel
    // Left column
    text("MODE", 150, 225, kCyan, 2, middle_left);
    button(kManModePresetBtn, "PRESET", g_snapshot.use_preset ? kGreen : kCyan, g_snapshot.use_preset);
    button(kManModeManualBtn, "MANUAL", !g_snapshot.use_preset ? kYellow : kCyan, !g_snapshot.use_preset);

    text("BANDWIDTH", 150, 293, kCyan, 2, middle_left);
    button(kManBwPrev, "<", kCyan);
    text(lora_channel::bandwidth_option(g_snapshot.bw_option_index).label, 463, 293, TFT_WHITE, 2);
    button(kManBwNext, ">", kCyan);

    text("SPREAD SF", 150, 361, kCyan, 2, middle_left);
    button(kManSfPrev, "<", kCyan);
    snprintf(value, sizeof(value), "SF%u", g_snapshot.sf);
    text(value, 463, 361, TFT_WHITE, 3);
    button(kManSfNext, ">", kCyan);

    text("CODING CR", 150, 429, kCyan, 2, middle_left);
    button(kManCrPrev, "<", kCyan);
    snprintf(value, sizeof(value), "4/%u", g_snapshot.cr);
    text(value, 463, 429, TFT_WHITE, 3);
    button(kManCrNext, ">", kCyan);

    text("LDRO", 150, 497, kCyan, 2, middle_left);
    button(kManLdroPrev, "<", kCyan);
    if (g_snapshot.ldro_mode == 0)
      snprintf(value, sizeof(value), "AUTO (%s)", g_snapshot.ldro_effective ? "ON" : "OFF");
    else if (g_snapshot.ldro_mode == 1)
      strlcpy(value, "ON", sizeof(value));
    else
      strlcpy(value, "OFF", sizeof(value));
    text(value, 463, 497, g_snapshot.ldro_effective ? kYellow : TFT_WHITE, 2);
    button(kManLdroNext, ">", kCyan);

    // Right column
    text("FREQ OVR", 654, 215, kCyan, 2, middle_left);
    if (g_snapshot.override_frequency_hz != 0)
      snprintf(sub, sizeof(sub), "%.3f MHz", g_snapshot.override_frequency_hz / 1000000.0);
    else
      snprintf(sub, sizeof(sub), "SLOT %u/%u", g_snapshot.channel_slot, g_snapshot.channel_count);
    text(sub, 654, 240, g_snapshot.override_frequency_hz != 0 ? kYellow : kMuted, 1, middle_left);
    button(kManFreqEnter, "ENTER MHz", g_snapshot.override_frequency_hz != 0 ? kYellow : kCyan,
           g_snapshot.override_frequency_hz != 0);
    button(kManFreqClear, "CLR", kCyan);

    text("OFFSET", 654, 293, kCyan, 2, middle_left);
    button(kManOffMinus, "-1k", kCyan);
    snprintf(value, sizeof(value), "%+.1fk", g_snapshot.frequency_offset_hz / 1000.0);
    text(value, 937, 293, g_snapshot.frequency_offset_hz != 0 ? kYellow : TFT_WHITE, 2);
    button(kManOffPlus, "+1k", kCyan);
    button(kManOffZero, "0", kCyan);

    text("PREAMBLE", 654, 361, kCyan, 2, middle_left);
    button(kManPrePrev, "<", kCyan);
    if (g_snapshot.preamble_length == 0) strlcpy(value, "AUTO (6-32)", sizeof(value));
    else snprintf(value, sizeof(value), "%u SYMS", g_snapshot.preamble_length);
    text(value, 973, 361, TFT_WHITE, 2);
    button(kManPreNext, ">", kCyan);

    text("SYNC WORD", 654, 429, kCyan, 2, middle_left);
    button(kManSwPrev, "<", kCyan);
    if (g_snapshot.sync_word == 0) strlcpy(value, "ANY", sizeof(value));
    else if (g_snapshot.sync_word == 0x2B) strlcpy(value, "0x2B (MESH)", sizeof(value));
    else if (g_snapshot.sync_word == 0x12) strlcpy(value, "0x12 (PRIV)", sizeof(value));
    else if (g_snapshot.sync_word == 0x34) strlcpy(value, "0x34 (WAN)", sizeof(value));
    else snprintf(value, sizeof(value), "0x%02X", g_snapshot.sync_word);
    text(value, 973, 429, g_snapshot.sync_word != 0 ? kGreen : TFT_WHITE, 2);
    button(kManSwNext, ">", kCyan);

    button(kManChEdit, "CH NAME", g_snapshot.channel_name[0] ? kGreen : kCyan,
           g_snapshot.channel_name[0] != '\0');
    button(kManPskEdit, "EDIT PSK", kCyan);
    button(kManPskCycle, "CYC", kCyan);

    // Bottom Summary Card
    card(144, 540, 996, 72, kGrid);
    snprintf(value, sizeof(value), "TUNED %.3f MHz  |  %s  |  SF%u  BW %s  CR 4/%u  LDRO %s",
             g_snapshot.frequency_hz / 1000000.0, reg.code,
             g_snapshot.sf, bw_text, g_snapshot.cr, g_snapshot.ldro_effective ? "ON" : "OFF");
    text(value, 642, 562, TFT_WHITE, 2);
    snprintf(value, sizeof(value), "CH: %s   |   PSK: %s   |   PPM: %+d",
             eff_ch, g_snapshot.psk_summary[0] ? g_snapshot.psk_summary : "DEFAULT (AQ==)",
             static_cast<int>(g_snapshot.dongle_ppm));
    text(value, 642, 592, kCyan, 2);
  }
}

void draw_mesh_channels_overlay() {
  M5.Display.fillRoundRect(kOverlay.x, kOverlay.y, kOverlay.w, kOverlay.h, 14, kBg);
  M5.Display.drawRoundRect(kOverlay.x, kOverlay.y, kOverlay.w, kOverlay.h, 14, kGreen);
  text("MESHTASTIC CHANNELS (0-7)", kOverlay.x + 26, kOverlay.y + 30, kGreen, 2, middle_left);
  button(kMcReloadBtn, "RELOAD SD", kCyan);
  button(kCloseBtn, "CLOSE", kYellow);
  M5.Display.drawFastHLine(kOverlay.x + 20, kOverlay.y + 58, kOverlay.w - 40, kGrid);

  const auto table = lora_channels::snapshot();
  const char* fallback_name = primary_fallback_channel_name();
  size_t active_n = 0;

  for (size_t i = 0; i < lora_channels::kMaxChannels; ++i) {
    const auto& ch = table.channels[i];
    const bool enabled = ch.role != lora_channels::Role::disabled;
    if (enabled) ++active_n;
    const bool selected = (i == g_mesh_channel_selected);
    const Rect r = mc_slot_rect(i);
    M5.Display.fillRoundRect(r.x, r.y, r.w, r.h, 9, selected ? 0x1264 : kPanel);
    M5.Display.drawRoundRect(r.x, r.y, r.w, r.h, 9,
                             selected ? kGreen : (enabled ? kCyan : kGrid));

    if (enabled) {
      lora_channels::ResolvedChannel res{};
      (void)lora_channels::resolve_channel(table, i, fallback_name, &res);
      char top_line[48]{};
      snprintf(top_line, sizeof(top_line), "#%u %s  %s", static_cast<unsigned>(i),
               i == 0 ? "PRI" : "SEC", res.effective_name);
      char clipped[48]{};
      truncate_utf8_px(top_line, r.w - 104, 1.0f, clipped, sizeof(clipped));
      text_utf8(clipped, r.x + 14, r.y + 21, selected ? kGreen : TFT_WHITE, 1.0f, middle_left);

      char hbuf[12]{};
      snprintf(hbuf, sizeof(hbuf), "#0x%02X", static_cast<unsigned>(res.hash));
      text(hbuf, r.x + r.w - 14, r.y + 21, kCyan, 1, middle_right);

      char psk_sum[32]{};
      lora_channels::format_psk_summary(ch, psk_sum, sizeof(psk_sum));
      char bot_line[64]{};
      snprintf(bot_line, sizeof(bot_line), "PSK: %s%s", psk_sum,
               (i == 0 && ch.name[0] == '\0') ? "  (preset name)" : "");
      text(bot_line, r.x + 14, r.y + 49, kMuted, 1, middle_left);
    } else {
      char top_line[32]{};
      snprintf(top_line, sizeof(top_line), "#%u  EMPTY SLOT", static_cast<unsigned>(i));
      text(top_line, r.x + 14, r.y + 23, selected ? kYellow : kMuted, 2, middle_left);
      text("Select and tap + ADD SECONDARY CH", r.x + 14, r.y + 50, kMuted, 1, middle_left);
    }
  }

  const auto& sel_ch = table.channels[g_mesh_channel_selected];
  const bool sel_enabled = sel_ch.role != lora_channels::Role::disabled;
  if (!sel_enabled && g_mesh_channel_selected > 0) {
    button(kMcAddBtn, "+ ADD SECONDARY CH", kGreen, true);
    text("Or edit /orcsdr/lora_channels.cfg on SD", 522, 542, kMuted, 2, middle_left);
  } else {
    button(kMcEditNameBtn, "EDIT NAME", kCyan);
    button(kMcEditPskBtn, "EDIT PSK", kCyan);
    button(kMcCyclePskBtn, "QUICK PSK", kCyan);
    if (g_mesh_channel_selected == 0) {
      button(kMcDeleteBtn, "PRIMARY LOCKED", kMuted);
    } else {
      button(kMcDeleteBtn, "DELETE CH", kYellow);
    }
  }

  M5.Display.drawFastHLine(kOverlay.x + 20, 580, kOverlay.w - 40, kGrid);
  char footer_l[80]{};
  snprintf(footer_l, sizeof(footer_l), "FILE: %s (%s)", lora_channels::kConfigPath,
           lora_channels::sd_synced() ? "SD SYNCED" : "NVS BACKUP");
  text(footer_l, 146, 602, lora_channels::sd_synced() ? kGreen : kYellow, 1, middle_left);
  char footer_r[72]{};
  snprintf(footer_r, sizeof(footer_r), "ACTIVE: %u / %u   |   PSK: AQ== / EQ== / B64 / HEX",
           static_cast<unsigned>(active_n), static_cast<unsigned>(lora_channels::kMaxChannels));
  text(footer_r, 1134, 602, kMuted, 1, middle_right);
}

void draw_static() {
  M5.Display.fillScreen(kBg);
  draw_header();
  if (g_freq_keypad_open) {
    freq_keypad::draw(kHeaderH, kBg, "LORA OVERRIDE FREQUENCY",
                      "24.000 - 1766.000 (0 = SLOT)", "MHz", g_freq_entry);
    return;
  }
  if (g_text_edit != TextEditKind::none && text_editor::active()) {
    text_editor::draw();
    return;
  }
  if (g_view == View::overview) draw_overview_static();
  else if (g_view == View::messages) draw_messages_static();
  else if (g_view == View::nodes) draw_nodes_static();
  else if (g_view == View::traffic) draw_traffic_static();
  else if (g_view == View::map) draw_map_static();
  else draw_health_static();
  draw_tabs();
  draw_dynamic();
  if (g_mesh_channels_open) draw_mesh_channels_overlay();
  else if (g_channels_open && g_view == View::overview) draw_channels_overlay();
}

}  // namespace

void enter(const Snapshot& snapshot) {
  g_snapshot = snapshot;
  g_active = true;
  g_channels_open = false;
  g_mesh_channels_open = false;
  g_freq_keypad_open = false;
  g_local_dirty = false;
  if (g_text_edit != TextEditKind::none) {
    text_editor::close();
    g_text_edit = TextEditKind::none;
  }
  g_map_center_set = false;
  g_map_drag=false;g_follow_node=false;g_follow_node_id=0;
  const auto location=receiver_location::snapshot();
  if(location.configured)center_map(location.latitude_e7,location.longitude_e7);
  if(!g_map_center_set)follow_selected_position();
  g_last_dynamic_ms = 0;
  g_last_spectrum_ms = 0;
  g_waterfall_floor_valid = false;
  draw_static();
}

void leave() {
  g_map_drag=false;
  g_channels_open = false;
  g_mesh_channels_open = false;
  g_freq_keypad_open = false;
  if (g_text_edit != TextEditKind::none) {
    text_editor::close();
    g_text_edit = TextEditKind::none;
  }
  if (!g_active) return;
  M5.Display.clearScrollRect();
  g_active = false;
}

void draw() {
  if (!g_active) return;
  draw_static();
}

void update(const Snapshot& snapshot) {
  if (!g_active) return;
  if (g_freq_keypad_open || (g_text_edit != TextEditKind::none && text_editor::active())) {
    g_snapshot = snapshot;
    return;
  }
  const bool force_redraw = g_local_dirty;
  g_local_dirty = false;

  // Fine-grained change detection: background IQ capture/decode flips only touch the
  // SCAN/RECORD action buttons, never wiping lists, chat bubbles, spectrum, or open modals.
  const bool static_rf_changed =
      snapshot.frequency_hz != g_snapshot.frequency_hz ||
      snapshot.bandwidth_hz != g_snapshot.bandwidth_hz ||
      snapshot.sf != g_snapshot.sf || snapshot.cr != g_snapshot.cr ||
      snapshot.region_index != g_snapshot.region_index ||
      snapshot.preset_index != g_snapshot.preset_index ||
      snapshot.use_preset != g_snapshot.use_preset ||
      snapshot.dongle_ppm != g_snapshot.dongle_ppm;
  const bool setup_modal_changed =
      static_rf_changed ||
      snapshot.channel_slot != g_snapshot.channel_slot ||
      snapshot.channel_count != g_snapshot.channel_count ||
      snapshot.override_frequency_hz != g_snapshot.override_frequency_hz ||
      snapshot.frequency_offset_hz != g_snapshot.frequency_offset_hz ||
      snapshot.ldro_mode != g_snapshot.ldro_mode ||
      snapshot.ldro_effective != g_snapshot.ldro_effective ||
      snapshot.preamble_length != g_snapshot.preamble_length ||
      snapshot.sync_word != g_snapshot.sync_word ||
      snapshot.last_cfo_tenths_hz != g_snapshot.last_cfo_tenths_hz ||
      snapshot.last_snr_tenths != g_snapshot.last_snr_tenths ||
      snapshot.last_signal_tenths != g_snapshot.last_signal_tenths ||
      std::strcmp(snapshot.channel_name, g_snapshot.channel_name) != 0 ||
      std::strcmp(snapshot.psk_summary, g_snapshot.psk_summary) != 0;
  const bool channels_changed = snapshot.channels_revision != g_snapshot.channels_revision;
  const bool messages_changed = snapshot.messages_revision != g_snapshot.messages_revision;
  const bool sd_log_changed = snapshot.sd_logging != g_snapshot.sd_logging;
  const bool action_btns_changed =
      snapshot.survey_active != g_snapshot.survey_active ||
      snapshot.survey_progress != g_snapshot.survey_progress ||
      snapshot.iq_recording != g_snapshot.iq_recording ||
      snapshot.iq_ready != g_snapshot.iq_ready ||
      snapshot.iq_busy != g_snapshot.iq_busy;
  const bool events_changed =
      snapshot.decoded_frames != g_snapshot.decoded_frames ||
      snapshot.event_count != g_snapshot.event_count ||
      snapshot.survey_result_count != g_snapshot.survey_result_count ||
      (snapshot.event_count > 0 &&
       (snapshot.events[0].packet_id != g_snapshot.events[0].packet_id ||
        snapshot.events[0].sender != g_snapshot.events[0].sender)) ||
      (snapshot.event_count > 1 &&
       snapshot.events[1].packet_id != g_snapshot.events[1].packet_id) ||
      (snapshot.survey_result_count > 0 &&
       snapshot.survey_results[0].frequency_hz != g_snapshot.survey_results[0].frequency_hz);
  const bool health_metrics_changed =
      static_rf_changed ||
      snapshot.running != g_snapshot.running ||
      snapshot.encrypted_frames != g_snapshot.encrypted_frames ||
      snapshot.node_count != g_snapshot.node_count ||
      snapshot.effective_sps != g_snapshot.effective_sps ||
      snapshot.usb_overruns != g_snapshot.usb_overruns ||
      snapshot.consumer_drops != g_snapshot.consumer_drops ||
      snapshot.crc_ok != g_snapshot.crc_ok ||
      snapshot.last_cfo_tenths_hz != g_snapshot.last_cfo_tenths_hz;

  bool nodes_changed = snapshot.node_count != g_snapshot.node_count ||
                       snapshot.selected_node != g_snapshot.selected_node ||
                       std::strcmp(snapshot.log_status, g_snapshot.log_status) != 0;
  bool map_content_changed = snapshot.node_count != g_snapshot.node_count ||
                             snapshot.selected_node != g_snapshot.selected_node;
  const size_t ncount = std::min<size_t>(snapshot.node_count, kNodeCapacity);
  for (size_t i = 0; (!nodes_changed || !map_content_changed) && i < ncount; ++i) {
    const auto& before = g_snapshot.nodes[i];
    const auto& after = snapshot.nodes[i];
    const bool pos_or_name =
        before.id != after.id || before.latitude_e7 != after.latitude_e7 ||
        before.longitude_e7 != after.longitude_e7 || std::strcmp(before.name, after.name) != 0;
    if (pos_or_name) map_content_changed = true;
    if (pos_or_name || before.signal_tenths != after.signal_tenths ||
        before.snr_tenths != after.snr_tenths || before.hops != after.hops ||
        before.battery_percent != after.battery_percent || before.favorite != after.favorite ||
        before.seen_ms != after.seen_ms) {
      nodes_changed = true;
    }
  }

  g_snapshot = snapshot;

  if (g_header_running != g_snapshot.running || g_header_wifi != g_snapshot.wifi_connected ||
      g_header_decoder != g_snapshot.native_decoder_ready ||
      g_header_key != g_snapshot.key_loaded ||
      g_header_channels != g_snapshot.active_channel_count) {
    M5.Display.startWrite();
    draw_header();
    M5.Display.endWrite();
  }
  if (lora_messages::total_unread() != g_last_unread_seen) {
    M5.Display.startWrite();
    draw_messages_tab_badge();
    M5.Display.endWrite();
  }

  // Open modals never run the 1 Hz age timer: redraw only on actual state changes.
  if (g_mesh_channels_open) {
    if (force_redraw || channels_changed || static_rf_changed) {
      M5.Display.startWrite();
      draw_mesh_channels_overlay();
      M5.Display.endWrite();
    }
    return;
  }
  if (g_channels_open && g_view == View::overview) {
    if (force_redraw || setup_modal_changed || channels_changed) {
      M5.Display.startWrite();
      draw_channels_overlay();
      M5.Display.endWrite();
    }
    return;
  }

  const uint32_t now = millis();
  const bool timer_due = now - g_last_dynamic_ms >= kDynamicRefreshIntervalMs;

  if (g_view == View::map) {
    const bool map_changed = g_map_revision_seen != maps::revision();
    if (!map_changed && !map_content_changed && !force_redraw) return;
    g_last_dynamic_ms = now;
    M5.Display.startWrite();
    draw_map_dynamic();
    M5.Display.endWrite();
    return;
  }

  if (g_view == View::overview) {
    const bool full_recent = force_redraw || static_rf_changed || events_changed;
    const bool need_sig_or_age = timer_due;
    if (!full_recent && !action_btns_changed && !sd_log_changed && !need_sig_or_age) return;
    if (need_sig_or_age || full_recent) g_last_dynamic_ms = now;
    M5.Display.startWrite();
    if (static_rf_changed) {
      draw_overview_static();
      draw_overview_dynamic();
      draw_action_buttons();
    } else {
      if (sd_log_changed) {
        button(kOvLogBtn, g_snapshot.sd_logging ? "SD LOG ON" : "SD LOG OFF",
               g_snapshot.sd_logging ? kGreen : kCyan, g_snapshot.sd_logging);
      }
      if (action_btns_changed) draw_action_buttons();
      if (full_recent) {
        draw_overview_dynamic();
      } else if (need_sig_or_age) {
        draw_overview_signal_line();
        draw_overview_recent_ages();
      }
    }
    M5.Display.endWrite();
    return;
  }

  if (g_view == View::messages) {
    const bool full = force_redraw || messages_changed || channels_changed || nodes_changed ||
                      static_rf_changed;
    if (!full && !timer_due) return;
    g_last_dynamic_ms = now;
    M5.Display.startWrite();
    if (full) {
      draw_messages_dynamic();
      if (lora_messages::total_unread() != g_last_unread_seen) draw_messages_tab_badge();
    } else {
      draw_messages_ages_only();
    }
    M5.Display.endWrite();
    return;
  }

  if (g_view == View::nodes) {
    const bool full = force_redraw || nodes_changed;
    if (!full && !timer_due) return;
    g_last_dynamic_ms = now;
    M5.Display.startWrite();
    if (full) draw_nodes_dynamic();
    else draw_nodes_ages_only();
    M5.Display.endWrite();
    return;
  }

  if (g_view == View::traffic) {
    const bool full = force_redraw || messages_changed || channels_changed || nodes_changed ||
                      events_changed;
    const bool age_only = !full && g_traffic_details && timer_due;
    if (!full && !age_only) return;
    g_last_dynamic_ms = now;
    M5.Display.startWrite();
    if (full) draw_traffic_dynamic();
    else draw_traffic_ages_only();
    M5.Display.endWrite();
    return;
  }

  // View::rf_health
  const bool need_metrics = force_redraw || health_metrics_changed || timer_due;
  const bool need_events = force_redraw || events_changed;
  if (!need_metrics && !need_events && !action_btns_changed) return;
  if (need_metrics) g_last_dynamic_ms = now;
  M5.Display.startWrite();
  if (need_metrics || need_events) draw_health_dynamic(need_events);
  if (action_btns_changed || force_redraw) draw_action_buttons();
  M5.Display.endWrite();
}

void draw_spectrum(const float* levels, size_t first_bin, size_t visible_bins, float /*floor*/) {
  if (!spectrum_active() || levels == nullptr || visible_bins < 2) return;
  const uint32_t now = millis();
  if (now - g_last_spectrum_ms < kSpectrumRefreshIntervalMs) return;
  g_last_spectrum_ms = now;
  const int x = g_view == View::rf_health ? 42 : kPlotX;
  const int y = g_view == View::rf_health ? 300 : kPlotY;
  const int w = g_view == View::rf_health ? 770 : kPlotW;
  const int h = g_view == View::rf_health ? 130 : kPlotH;
  const int trace_w = w - 2;
  const int trace_h = h - 2;
  visible_bins = std::min(visible_bins, kSpectrumTraceCapacity);
  const float target_floor = estimate_noise_floor(levels, first_bin, visible_bins);
  g_waterfall_floor = g_waterfall_floor_valid
                          ? 0.97f * g_waterfall_floor + 0.03f * target_floor
                          : target_floor;
  g_waterfall_floor_valid = true;
  const float display_floor = g_waterfall_floor;

  // Render the spectrum into an off-screen PSRAM sprite and push in one atomic blit
  // (matching fm_dashboard/am_dashboard) so the plot never flickers.
  M5Canvas* canvas = g_scope_trace.begin(trace_w, trace_h, kBg);
  if (canvas != nullptr) {
    for (int i = 1; i < 5; ++i) {
      canvas->drawFastHLine(0, i * h / 5 - 1, trace_w, kGrid);
      canvas->drawFastVLine(i * w / 5 - 1, 0, trace_h, kGrid);
    }
    if (g_view == View::overview && g_snapshot.span_hz != 0 &&
        g_snapshot.bandwidth_hz < g_snapshot.span_hz) {
      const int half_width = static_cast<int>(
          static_cast<uint64_t>(kPlotW) * g_snapshot.bandwidth_hz / g_snapshot.span_hz / 2u);
      const int center = trace_w / 2;
      if (center - half_width >= 0) canvas->drawFastVLine(center - half_width, 0, trace_h, kYellow);
      if (center + half_width < trace_w)
        canvas->drawFastVLine(center + half_width, 0, trace_h, kYellow);
      canvas->drawFastVLine(center, 0, trace_h, kGreen);
    }
    int px = 0;
    int py = trace_h - 2 - static_cast<int>(
        std::clamp((levels[first_bin] - display_floor) / kSpectrumRangeDb, 0.0f, 1.0f) *
        (trace_h - 4));
    for (size_t i = 1; i < visible_bins; ++i) {
      const size_t source = first_bin + i;
      const int next_x = static_cast<int>(i * static_cast<size_t>(trace_w - 1) /
                                          (visible_bins - 1));
      const float normalized = std::clamp(
          (levels[source] - display_floor) / kSpectrumRangeDb, 0.0f, 1.0f);
      const int next_y = trace_h - 2 - static_cast<int>(normalized * (trace_h - 4));
      canvas->drawLine(px, py, next_x, next_y, kGreen);
      px = next_x;
      py = next_y;
    }
  }

  M5.Display.startWrite();
  if (canvas != nullptr) canvas->pushSprite(x + 1, y + 1);
  if (g_view == View::overview) {
    const int rows = waterfall_style::rows_due(waterfall_style::Screen::lora, now);
    if (rows > 0) {
      const int wf_w = kPlotW - 2;
      for (int i = 0; i < wf_w; ++i) {
        const size_t source = first_bin + std::min<size_t>(visible_bins - 1,
            static_cast<size_t>(i) * visible_bins / static_cast<size_t>(wf_w));
        const float normalized = (levels[source] - display_floor) / kSpectrumRangeDb;
        g_waterfall_row[i] = waterfall_color(normalized);
      }
      M5.Display.scroll(0, -rows);
      for (int row = 0; row < rows; ++row)
        // Native RGB565 row pushed inside the 1-px cyan waterfall border.
        M5.Display.pushImage(kPlotX + 1, kWaterfallY + kWaterfallH - 2 - rows + row, wf_w, 1,
                             reinterpret_cast<const lgfx::rgb565_t*>(g_waterfall_row));
      if (g_snapshot.span_hz != 0 && g_snapshot.bandwidth_hz < g_snapshot.span_hz) {
        const int half_width = static_cast<int>(
            static_cast<uint64_t>(kPlotW) * g_snapshot.bandwidth_hz / g_snapshot.span_hz / 2u);
        const int center = kPlotX + kPlotW / 2;
        M5.Display.drawFastVLine(center - half_width, kWaterfallY + 1, kWaterfallH - 2, kGrid);
        M5.Display.drawFastVLine(center + half_width, kWaterfallY + 1, kWaterfallH - 2, kGrid);
      }
    }
  }
  M5.Display.endWrite();
}

Action handle_touch(int32_t x, int32_t y) {
  if (!g_active) return {};
  if (g_freq_keypad_open) {
    const auto res = freq_keypad::handle_touch(x, y, g_freq_entry, sizeof(g_freq_entry));
    if (res == freq_keypad::Result::cancelled) {
      g_freq_keypad_open = false;
      draw_static();
      return {};
    }
    if (res == freq_keypad::Result::submitted) {
      char* end = nullptr;
      const double mhz = std::strtod(g_freq_entry, &end);
      if (end == g_freq_entry || *end != '\0' || (mhz != 0.0 && (mhz < 24.0 || mhz > 1766.0))) {
        freq_keypad::show_title("RANGE 24.0 - 1766.0 MHz (0 = SLOT)", kYellow);
        return {};
      }
      g_freq_keypad_open = false;
      const uint32_t hz = mhz == 0.0 ? 0u : static_cast<uint32_t>(std::llround(mhz * 1000000.0));
      draw_static();
      return {ActionKind::set_override_frequency, hz};
    }
    return {};
  }
  if (g_text_edit != TextEditKind::none && text_editor::active()) {
    const auto res = text_editor::handle_touch(x, y);
    if (res == text_editor::Result::cancelled) {
      text_editor::close();
      g_text_edit = TextEditKind::none;
      draw_static();
      return {};
    }
    if (res == text_editor::Result::accepted) {
      const TextEditKind kind = g_text_edit;
      strlcpy(g_pending_text, text_editor::value(), sizeof(g_pending_text));
      text_editor::close();
      g_text_edit = TextEditKind::none;
      draw_static();
      if (kind == TextEditKind::channel_name) return {ActionKind::set_channel_name};
      if (kind == TextEditKind::psk) return {ActionKind::set_psk_text};
      if (kind == TextEditKind::mesh_ch_add)
        return {ActionKind::mesh_channel_add, g_text_edit_slot};
      if (kind == TextEditKind::mesh_ch_name)
        return {ActionKind::mesh_channel_set_name, g_text_edit_slot};
      return {ActionKind::mesh_channel_set_psk, g_text_edit_slot};
    }
    return {};
  }
  if (g_mesh_channels_open) {
    if (hit(x, y, kCloseBtn)) {
      g_mesh_channels_open = false;
      draw_static();
      return {};
    }
    if (hit(x, y, kMcReloadBtn)) return {ActionKind::mesh_channel_reload_sd};
    for (size_t i = 0; i < lora_channels::kMaxChannels; ++i) {
      if (hit(x, y, mc_slot_rect(i))) {
        g_mesh_channel_selected = static_cast<uint8_t>(i);
        g_local_dirty = true;
        return {ActionKind::refresh};
      }
    }
    const auto sel_ch = lora_channels::channel_at(g_mesh_channel_selected);
    const bool sel_enabled = sel_ch.role != lora_channels::Role::disabled;
    if (!sel_enabled && g_mesh_channel_selected > 0) {
      if (hit(x, y, kMcAddBtn)) {
        g_text_edit = TextEditKind::mesh_ch_add;
        g_text_edit_slot = g_mesh_channel_selected;
        char title[40];
        snprintf(title, sizeof(title), "NEW SECONDARY CH #%u NAME",
                 static_cast<unsigned>(g_mesh_channel_selected));
        text_editor::begin(title, "", 15, false, "CREATE");
        text_editor::draw();
        return {};
      }
    } else {
      if (hit(x, y, kMcEditNameBtn)) {
        g_text_edit = TextEditKind::mesh_ch_name;
        g_text_edit_slot = g_mesh_channel_selected;
        char title[48];
        snprintf(title, sizeof(title),
                 g_mesh_channel_selected == 0 ? "CH #0 NAME (EMPTY = PRESET)" : "CH #%u NAME",
                 static_cast<unsigned>(g_mesh_channel_selected));
        text_editor::begin(title, sel_ch.name, 15, false, "APPLY");
        text_editor::draw();
        return {};
      }
      if (hit(x, y, kMcEditPskBtn)) {
        g_text_edit = TextEditKind::mesh_ch_psk;
        g_text_edit_slot = g_mesh_channel_selected;
        char psk_cfg[64]{};
        lora_channels::format_psk_config(sel_ch, psk_cfg, sizeof(psk_cfg));
        text_editor::begin("PSK (AQ==, EQ==, NONE, B64, HEX)", psk_cfg, 64, false, "APPLY");
        text_editor::draw();
        return {};
      }
      if (hit(x, y, kMcCyclePskBtn))
        return {ActionKind::mesh_channel_cycle_psk, g_mesh_channel_selected};
      if (g_mesh_channel_selected > 0 && hit(x, y, kMcDeleteBtn))
        return {ActionKind::mesh_channel_delete, g_mesh_channel_selected};
    }
    if (hit(x, y, kOverlay)) return {};
    g_mesh_channels_open = false;
    draw_static();
    return {};
  }
  if (g_channels_open && g_view == View::overview) {
    if (hit(x, y, kCloseBtn)) {
      g_channels_open = false;
      draw_static();
      return {};
    }
    if (hit(x, y, kTabPresetBtn)) {
      if (g_picker_tab != 0) {
        g_picker_tab = 0;
        M5.Display.startWrite();
        draw_channels_overlay();
        M5.Display.endWrite();
      }
      return {};
    }
    if (hit(x, y, kTabManualBtn)) {
      if (g_picker_tab != 1) {
        g_picker_tab = 1;
        M5.Display.startWrite();
        draw_channels_overlay();
        M5.Display.endWrite();
      }
      return {};
    }
    if (g_picker_tab == 0) {
      if (hit(x, y, kRegPrevBtn)) return {ActionKind::region_previous};
      if (hit(x, y, kRegNextBtn)) return {ActionKind::region_next};
      if (hit(x, y, kRegDefBtn)) return {ActionKind::region_default_preset};
      if (hit(x, y, kPrePrevBtn)) return {ActionKind::preset_previous};
      if (hit(x, y, kPreNextBtn)) return {ActionKind::preset_next};
      if (hit(x, y, kPreLongFastBtn)) return {ActionKind::preset_select, 0};
      if (hit(x, y, kSlotPrevBtn)) return {ActionKind::channel_previous};
      if (hit(x, y, kSlotNextBtn)) return {ActionKind::channel_next};
      if (hit(x, y, kSlotDefBtn)) return {ActionKind::channel_default};
      if (hit(x, y, kPpmM5Btn)) return {ActionKind::adjust_dongle_ppm, static_cast<uint32_t>(-5)};
      if (hit(x, y, kPpmM1Btn)) return {ActionKind::adjust_dongle_ppm, static_cast<uint32_t>(-1)};
      if (hit(x, y, kPpmP1Btn)) return {ActionKind::adjust_dongle_ppm, 1u};
      if (hit(x, y, kPpmP5Btn)) return {ActionKind::adjust_dongle_ppm, 5u};
      if (hit(x, y, kPpmAutoBtn)) return {ActionKind::auto_calibrate_ppm};
      if (hit(x, y, kPpmZeroBtn)) return {ActionKind::reset_dongle_ppm};
    } else {
      if (hit(x, y, kManModePresetBtn)) return {ActionKind::set_use_preset, 1};
      if (hit(x, y, kManModeManualBtn)) return {ActionKind::set_use_preset, 0};
      if (hit(x, y, kManBwPrev)) return {ActionKind::manual_bw_previous};
      if (hit(x, y, kManBwNext)) return {ActionKind::manual_bw_next};
      if (hit(x, y, kManSfPrev)) return {ActionKind::manual_sf_previous};
      if (hit(x, y, kManSfNext)) return {ActionKind::manual_sf_next};
      if (hit(x, y, kManCrPrev)) return {ActionKind::manual_cr_previous};
      if (hit(x, y, kManCrNext)) return {ActionKind::manual_cr_next};
      if (hit(x, y, kManLdroPrev)) return {ActionKind::manual_ldro_previous};
      if (hit(x, y, kManLdroNext)) return {ActionKind::manual_ldro_next};
      if (hit(x, y, kManFreqEnter)) {
        if (g_snapshot.override_frequency_hz != 0)
          snprintf(g_freq_entry, sizeof(g_freq_entry), "%.3f",
                   g_snapshot.override_frequency_hz / 1000000.0);
        else
          snprintf(g_freq_entry, sizeof(g_freq_entry), "%.3f",
                   g_snapshot.frequency_hz / 1000000.0);
        g_freq_keypad_open = true;
        draw_static();
        return {};
      }
      if (hit(x, y, kManFreqClear)) return {ActionKind::set_override_frequency, 0};
      if (hit(x, y, kManOffMinus)) return {ActionKind::adjust_frequency_offset, static_cast<uint32_t>(-1000)};
      if (hit(x, y, kManOffPlus)) return {ActionKind::adjust_frequency_offset, 1000u};
      if (hit(x, y, kManOffZero)) return {ActionKind::clear_frequency_offset};
      if (hit(x, y, kManPrePrev)) return {ActionKind::manual_preamble_previous};
      if (hit(x, y, kManPreNext)) return {ActionKind::manual_preamble_next};
      if (hit(x, y, kManSwPrev)) return {ActionKind::manual_sync_word_previous};
      if (hit(x, y, kManSwNext)) return {ActionKind::manual_sync_word_next};
      if (hit(x, y, kManChEdit)) {
        g_text_edit = TextEditKind::channel_name;
        text_editor::begin("CHANNEL NAME (EMPTY = PRESET)", g_snapshot.channel_name, 15, false, "APPLY");
        text_editor::draw();
        return {};
      }
      if (hit(x, y, kManPskEdit)) {
        g_text_edit = TextEditKind::psk;
        text_editor::begin("PSK (AQ==, NONE, B64, HEX)", "", 64, false, "APPLY");
        text_editor::draw();
        return {};
      }
      if (hit(x, y, kManPskCycle)) return {ActionKind::cycle_psk_quick};
    }
    if (hit(x, y, kOverlay)) return {};
    g_channels_open = false;
    draw_static();
    return {};
  }
  if (audio_header::home_hit(x, y)) return {ActionKind::exit_home};
  if (audio_header::settings_hit(x, y)) return {ActionKind::open_settings};
  if (hit(x, y, 0, kTabsY, 1280, 80)) {
    const uint32_t tab_idx =
        std::min<uint32_t>(static_cast<uint32_t>(x / kTabW),
                           static_cast<uint32_t>(View::count) - 1u);
    return {ActionKind::select_view, tab_idx};
  }
  if (g_view == View::overview) {
    if (hit(x, y, kPaletteChipX, kStyleChipY, kStyleChipW, kStyleChipH)) {
      waterfall_style::next_palette(waterfall_style::Screen::lora);
      M5.Display.startWrite();
      draw_style_chips();
      M5.Display.endWrite();
      return {};
    }
    if (hit(x, y, kSpeedChipX, kStyleChipY, kStyleChipW, kStyleChipH)) {
      waterfall_style::next_speed(waterfall_style::Screen::lora);
      M5.Display.startWrite();
      draw_style_chips();
      M5.Display.endWrite();
      return {};
    }
    if (hit(x, y, kOvScanBtn)) return {ActionKind::scan_toggle};
    if (hit(x, y, kOvRecBtn)) return {ActionKind::record_iq_toggle};
    if (hit(x, y, kOvSetupBtn)) return {ActionKind::open_channels};
    if (hit(x, y, kOvChanBtn)) return {ActionKind::open_mesh_channels};
    if (hit(x, y, kOvLogBtn)) return {ActionKind::logging_toggle};
  } else if (g_view == View::messages) {
    if (hit(x, y, kMsgEditChBtn)) return {ActionKind::open_mesh_channels};
    if (hit(x, y, kMsgLatestBtn)) {
      if (g_msg_offset != 0) {
        g_msg_offset = 0;
        g_local_dirty = true;
        return {ActionKind::refresh};
      }
      return {};
    }
    if (hit(x, y, kMsgClearBtn)) return {ActionKind::clear_channel_messages, g_msg_channel};
    if (hit(x, y, kMsgUpBtn) && g_msg_offset > 0) {
      --g_msg_offset;
      g_local_dirty = true;
      return {ActionKind::refresh};
    }
    if (hit(x, y, kMsgDnBtn) && g_msg_offset < message_max_offset(g_msg_channel)) {
      ++g_msg_offset;
      g_local_dirty = true;
      return {ActionKind::refresh};
    }
    // Left column channel list rows (x=34..334, y=188 + row*54, h=48)
    if (x >= 34 && x < 334 && y >= 188 && y < 620) {
      uint8_t enabled[lora_channels::kMaxChannels]{};
      const size_t enabled_n = collect_enabled_channels(enabled);
      const size_t row = static_cast<size_t>((y - 188) / 54);
      if (row < enabled_n && (y - 188) % 54 < 48) {
        g_msg_channel = enabled[row];
        g_msg_offset = 0;
        lora_messages::clear_unread(g_msg_channel);
        g_local_dirty = true;
        return {ActionKind::refresh};
      }
    }
  } else if (g_view == View::nodes) {
    if (hit(x, y, 48, 236, 736, 324)) return {ActionKind::select_node,
        [&]() {
          size_t index = 0;
          return visible_node_at(static_cast<size_t>((y - 236) / 54), &index)
                     ? static_cast<uint32_t>(index)
                     : UINT32_MAX;
        }()};
    if (hit(x, y, 840, 478, 190, 44)) return {ActionKind::filter_next};
    if (hit(x, y, 1040, 478, 190, 44)) return {ActionKind::toggle_favorite};
    if (hit(x, y, 840, 532, 190, 44)) {
      g_node_details = !g_node_details;
      g_local_dirty = true;
      return {ActionKind::refresh};
    }
    if (hit(x, y, 1040, 532, 190, 44)) return {ActionKind::export_log};
  } else if (g_view == View::traffic) {
    if (hit(x, y, kTrafUpBtn) && g_traffic_offset > 0) {
      --g_traffic_offset;
      g_local_dirty = true;
      return {ActionKind::refresh};
    }
    if (hit(x, y, kTrafDnBtn) && g_traffic_offset < traffic_max_offset()) {
      ++g_traffic_offset;
      g_local_dirty = true;
      return {ActionKind::refresh};
    }
    if (hit(x, y, 50, 188, 270, 44)) return {ActionKind::toggle_packet_details};
    if (hit(x, y, 334, 188, 270, 44)) return {ActionKind::export_log};
    if (hit(x, y, 618, 188, 270, 44)) return {ActionKind::filter_next};
    if (hit(x, y, 902, 188, 270, 44)) return {ActionKind::clear_events};
  } else if (g_view == View::map) {
    if(hit(x,y,kMapZoomX,kMapZoomY,kMapZoomSize,kMapZoomSize)) {map_control(MapControl::zoom_in);return {};}
    if(hit(x,y,kMapZoomX,kMapZoomY+kMapZoomStep,kMapZoomSize,kMapZoomSize)) {map_control(MapControl::zoom_out);return {};}
    if(hit(x,y,430,584,220,48)) {
      using maps::preferences::Consumer;
      g_map_label_error=!maps::preferences::set_labels(Consumer::lora,!maps::preferences::labels(Consumer::lora));
      draw_map_label_control();draw_map_dynamic(false);return {};
    }
    if (hit(x, y, 26, 584, 190, 48)) return {ActionKind::center_map};
    if (hit(x, y, 228, 584, 190, 48)) return {ActionKind::follow_node};
    if (hit(x,y,664,584,200,48)) {map_control(MapControl::receiver);return {};}
  } else {
    if (hit(x, y, kHealthScanBtn)) return {ActionKind::scan_toggle};
    if (hit(x, y, kHealthRecBtn)) return {ActionKind::record_iq_toggle};
    if (hit(x, y, kHealthExportBtn)) return {ActionKind::export_log};
    if (hit(x, y, kHealthClearBtn)) return {ActionKind::clear_events};
    if (hit(x, y, kHealthResetUsbBtn)) return {ActionKind::reset_usb_dongle};
  }
  return {};
}

bool active() { return g_active; }
bool spectrum_active() {
  return !g_channels_open && !g_mesh_channels_open && !g_freq_keypad_open &&
         g_text_edit == TextEditKind::none && g_active &&
         (g_view == View::overview || g_view == View::rf_health);
}
View view() { return g_view; }

void open_channel_picker() {
  if (!g_active) return;
  g_view = View::overview;
  g_mesh_channels_open = false;
  g_channels_open = true;
  g_picker_tab = g_snapshot.use_preset ? 0 : 1;
  draw_static();
}

void open_mesh_channels() {
  if (!g_active) return;
  g_channels_open = false;
  g_mesh_channels_open = true;
  if (g_mesh_channel_selected >= lora_channels::kMaxChannels) g_mesh_channel_selected = 0;
  draw_static();
}

const char* pending_text() { return g_pending_text; }

void show_documentation_view(View view_value, const Snapshot& snapshot) {
  g_view = view_value;
  enter(snapshot);
}

void toggle_filter() {
  uint8_t& filter = g_view == View::traffic ? g_traffic_filter : g_node_filter;
  filter = (filter + 1) % 2;
  g_traffic_offset = 0;
  if (g_active) draw_static();
}

void toggle_packet_details() {
  g_traffic_details = !g_traffic_details;
  if (g_active) draw_static();
}

void center_on_selected() {
  map_control(MapControl::node);
}

void toggle_follow_node() {
  map_control(g_follow_node?MapControl::follow_off:MapControl::follow_on);
}

MapState map_state() {
  MapState state;state.ready=g_map_center_set;state.following=g_follow_node;
  state.following_node_id=g_follow_node?g_follow_node_id:0;
  if(state.ready) {
    state.latitude_e7=static_cast<int32_t>(std::llround(g_map_camera.center_lat_deg*1e7));
    state.longitude_e7=static_cast<int32_t>(std::llround(g_map_camera.center_lon_deg*1e7));
    state.zoom=g_map_camera.zoom;
  }
  return state;
}

void service_map() {
  if(g_active&&g_view==View::map&&!g_channels_open&&!g_mesh_channels_open&&screens::owns(screens::Id::lora)&&
     g_map_revision_seen!=maps::revision()) {
    M5.Display.startWrite();draw_map_dynamic();M5.Display.endWrite();
  }
}

bool map_control(MapControl control,int east,int south) {
  if(!g_active||g_view!=View::map||g_channels_open||g_mesh_channels_open||!screens::owns(screens::Id::lora))return false;
  const bool was_following=g_follow_node;
  bool changed=false;
  switch(control) {
    case MapControl::pan:
      if(!g_map_center_set||east<-kMapW||east>kMapW||south<-kMapH||south>kMapH||(!east&&!south))return false;
      changed=orcmap::PanByPixels(&g_map_camera,east,south);
      if(changed)g_follow_node=false;
      break;
    case MapControl::zoom_in:
    case MapControl::zoom_out:
      if(!g_map_center_set)return false;
      if(control==MapControl::zoom_in&&g_map_camera.zoom<16)changed=orcmap::ZoomIn(&g_map_camera);
      if(control==MapControl::zoom_out&&g_map_camera.zoom>0)changed=orcmap::ZoomOut(&g_map_camera);
      break;
    case MapControl::receiver: {
      const auto location=receiver_location::snapshot();
      if(location.configured)changed=center_map(location.latitude_e7,location.longitude_e7);
      if(changed)g_follow_node=false;
      break;
    }
    case MapControl::node:
    case MapControl::follow_on: {
      const auto* node=selected_positioned_node();
      if(node)changed=center_map(node->latitude_e7,node->longitude_e7);
      if(changed) {
        g_follow_node=control==MapControl::follow_on;
        g_follow_node_id=g_follow_node?node->id:0;
      }
      break;
    }
    case MapControl::follow_off: g_follow_node=false;changed=true;break;
    default:return false;
  }
  if(!changed)return false;
  if(!g_follow_node)g_follow_node_id=0;
  M5.Display.startWrite();
  draw_map_dynamic(control!=MapControl::pan||was_following!=g_follow_node);
  if(was_following!=g_follow_node)draw_map_controls();
  M5.Display.endWrite();
  return true;
}

bool map_touch(int32_t x,int32_t y,bool pressed,bool new_press) {
  if(!g_active||g_view!=View::map||g_channels_open||g_mesh_channels_open||!screens::owns(screens::Id::lora)) {
    g_map_drag=false;return false;
  }
  if(new_press) {
    g_map_drag=false;
    if(!hit(x,y,kMapX,kMapY,kMapW,kMapH)||
       hit(x,y,kMapZoomX,kMapZoomY,kMapZoomSize,kMapZoomSize)||
       hit(x,y,kMapZoomX,kMapZoomY+kMapZoomStep,kMapZoomSize,kMapZoomSize))return false;
    g_map_drag=true;g_map_moved=false;
    g_map_start_x=g_map_last_x=x;g_map_start_y=g_map_last_y=y;
  }
  if(!g_map_drag)return false;
  if(!pressed){g_map_drag=false;return true;}
  x=std::clamp<int32_t>(x,kMapX,kMapX+kMapW-1);y=std::clamp<int32_t>(y,kMapY,kMapY+kMapH-1);
  if(!g_map_moved&&std::abs(x-g_map_start_x)+std::abs(y-g_map_start_y)<6)return true;
  g_map_moved=true;
  map_control(MapControl::pan,g_map_last_x-x,g_map_last_y-y);
  g_map_last_x=x;g_map_last_y=y;return true;
}

bool handle_map_command(const char* command,bool authenticated,void (*write)(const char*)) {
  if(!command||std::strncmp(command,"RTL_LORA_MAP ",13))return false;
  if(!write)return true;
  if(std::strlen(command)>127){write("RTL_LORA_MAP_ERROR invalid_command\n");return true;}
  char op[16]{},arg[32]{},value[32]{},extra=0;
  const int count=std::sscanf(command+13,"%15s %31s %31s %c",op,arg,value,&extra);
  const auto same=[](const char* a,const char* b){return std::strcmp(a,b)==0;};
  if(count==1&&same(op,"HELP")) {
    write("RTL_LORA_MAP STATUS|ZOOM IN|OUT|PAN <east_px> <south_px>|CENTER RECEIVER|NODE|FOLLOW ON|OFF\n");return true;
  }
  if(count==1&&same(op,"STATUS")) {
    const auto state=map_state();char line[192];
    if(!authenticated) {
      std::snprintf(line,sizeof(line),"RTL_LORA_MAP_STATUS active=%u ready=%u following=%u zoom=%u\n",
          g_active&&g_view==View::map&&screens::owns(screens::Id::lora),state.ready,state.following,state.zoom);
      write(line);return true;
    }
    std::snprintf(line,sizeof(line),"RTL_LORA_MAP_STATUS active=%u ready=%u following=%u latitude_e7=%ld longitude_e7=%ld zoom=%u following_node=%08lx\n",
        g_active&&g_view==View::map&&screens::owns(screens::Id::lora),state.ready,state.following,
        static_cast<long>(state.latitude_e7),static_cast<long>(state.longitude_e7),state.zoom,
        static_cast<unsigned long>(state.following_node_id));
    write(line);return true;
  }
  if(!authenticated){write("RTL_LORA_MAP_ERROR auth_required\n");return true;}
  bool valid=true,ok=false;
  if(count==2&&same(op,"ZOOM")&&(same(arg,"IN")||same(arg,"OUT")))
    ok=map_control(same(arg,"IN")?MapControl::zoom_in:MapControl::zoom_out);
  else if(count==2&&same(op,"CENTER")&&(same(arg,"RECEIVER")||same(arg,"NODE")))
    ok=map_control(same(arg,"RECEIVER")?MapControl::receiver:MapControl::node);
  else if(count==2&&same(op,"FOLLOW")&&(same(arg,"ON")||same(arg,"OFF")))
    ok=map_control(same(arg,"ON")?MapControl::follow_on:MapControl::follow_off);
  else if(count==3&&same(op,"PAN")) {
    int32_t east=0,south=0;
    valid=setup::parse_e7(arg,false,&east)&&setup::parse_e7(value,false,&south);
    if(valid)ok=map_control(MapControl::pan,east,south);
  } else valid=false;
  write(!valid?"RTL_LORA_MAP_ERROR invalid_command\n":ok?"RTL_LORA_MAP_OK\n":"RTL_LORA_MAP_ERROR rejected\n");
  return true;
}

bool self_check() {
  Snapshot snapshot{};
  snapshot.frequency_hz = 906875000;
  snapshot.sf = 11;
  snapshot.bandwidth_hz = 250000;
  snapshot.node_count = 1;
  snapshot.nodes[0].id = 0xA1B2C3D4;
  snapshot.nodes[0].favorite = true;
  snapshot.nodes[0].latitude_e7 = 440500000;
  snapshot.nodes[0].longitude_e7 = -1230900000;
  snapshot.event_count = 1;
  snapshot.events[0].sender = snapshot.nodes[0].id;
  snapshot.events[0].received_ms = 1000;
  snapshot.events[0].received_utc = 52328;
  if (static_cast<uint8_t>(View::count) != 6 || tab_x(5) + tab_w(5) != 1280 ||
      !has_position(snapshot.nodes[0])) return false;
  const float scope_levels[] = {-50.0f, -49.0f, -48.0f, -10.0f};
  if (fabsf(estimate_noise_floor(scope_levels, 0, 4) + 52.0f) > 0.01f ||
      kSpectrumRefreshIntervalMs != 33 ||
      kSpectrumTraceCapacity != 256) return false;
  char value[16];
  format_id(value, sizeof(value), snapshot.nodes[0].id);
  if (strcmp(value, "!A1B2C3D4") != 0) return false;
  char first[18]{}, second[18]{};
  split_message("GPS 44.05641, -123.02418", 17, first, second);
  if (strcmp(first, "GPS 44.05641,") != 0 || strcmp(second, "-123.02418") != 0) return false;
  char received[32];
  format_event_time(received, sizeof(received), snapshot.events[0], 13000);
  if (strcmp(received, "14:32:08Z | 12s") != 0) return false;
  format_event_time(received, sizeof(received), snapshot.events[0], 13000, false);
  if (strcmp(received, "14:32:08Z") != 0) return false;
  snapshot.events[0].received_utc = 0;
  format_event_time(received, sizeof(received), snapshot.events[0], 13000);
  if (strcmp(received, "TIME NOT SET | 12s") != 0) return false;
  format_event_time(received, sizeof(received), snapshot.events[0], 13000, false);
  if (strcmp(received, "TIME NOT SET") != 0) return false;
  snapshot.events[0].destination = 0xFFFFFFFF;
  snapshot.events[0].packet_id = 0x10203040;
  snapshot.events[0].port = 1;
  snapshot.events[0].signal_tenths = -720;
  snapshot.events[0].snr_tenths = 94;
  char details[96]{};
  format_event_details(details, sizeof(details), snapshot.events[0]);
  if (strcmp(details, "TO !FFFFFFFF  ID 10203040  PORT 1  RSSI -72.0  SNR 9.4") != 0)
    return false;
  const Snapshot saved_snapshot = g_snapshot;
  const uint8_t saved_node_filter = g_node_filter;
  const uint8_t saved_traffic_filter = g_traffic_filter;
  const View saved_view = g_view;
  const bool saved_active = g_active;
  const bool saved_details = g_node_details;
  const bool saved_traffic_details = g_traffic_details;
  const size_t saved_traffic_offset = g_traffic_offset;
  g_snapshot = snapshot;
  g_node_filter = 1;
  g_traffic_filter = 0;
  g_view = View::nodes;
  g_active = true;
  g_node_details = false;
  size_t index = 99;
  const bool filter_ok = visible_node_at(0, &index) == &g_snapshot.nodes[0] && index == 0 &&
                         visible_node_at(1) == nullptr;
  const bool controls_ok =
      handle_touch(60, 240).kind == ActionKind::select_node &&
      handle_touch(850, 490).kind == ActionKind::filter_next &&
      handle_touch(1050, 490).kind == ActionKind::toggle_favorite &&
      handle_touch(850, 540).kind == ActionKind::refresh && g_node_details &&
      handle_touch(1050, 540).kind == ActionKind::export_log && 576 < kTabsY;
  g_view = View::traffic;
  g_snapshot.event_count = 8;
  g_traffic_offset = 0;
  const bool traffic_scroll_ok = traffic_max_offset() == 3 &&
                                 handle_touch(1200, 560).kind == ActionKind::refresh &&
                                 g_traffic_offset == 1 && g_local_dirty &&
                                 handle_touch(1200, 260).kind == ActionKind::refresh &&
                                 g_traffic_offset == 0;
  const bool traffic_controls_ok =
      handle_touch(100, 210).kind == ActionKind::toggle_packet_details &&
      handle_touch(400, 210).kind == ActionKind::export_log &&
      handle_touch(680, 210).kind == ActionKind::filter_next &&
      handle_touch(960, 210).kind == ActionKind::clear_events;
  g_snapshot.events[1].port = 99;
  g_traffic_filter = 1;
  Event ev0{}, ev1{};
  const bool traffic_filter_ok = visible_event_count() == 1 &&
                                 visible_event_at(0, &ev0) && ev0.sender == snapshot.events[0].sender &&
                                 !visible_event_at(1, &ev1);
  g_view = View::overview;
  const bool ov_controls_ok =
      handle_touch(kOvSetupBtn.x + 20, kOvSetupBtn.y + 20).kind == ActionKind::open_channels &&
      handle_touch(kOvChanBtn.x + 20, kOvChanBtn.y + 20).kind == ActionKind::open_mesh_channels;
  g_view = View::messages;
  const bool msg_controls_ok =
      handle_touch(kMsgEditChBtn.x + 20, kMsgEditChBtn.y + 10).kind == ActionKind::open_mesh_channels &&
      handle_touch(kMsgClearBtn.x + 20, kMsgClearBtn.y + 10).kind == ActionKind::clear_channel_messages;
  g_view = View::rf_health;
  const bool health_controls_ok =
      handle_touch(kHealthScanBtn.x + 20, kHealthScanBtn.y + 20).kind == ActionKind::scan_toggle &&
      handle_touch(kHealthRecBtn.x + 20, kHealthRecBtn.y + 20).kind == ActionKind::record_iq_toggle &&
      handle_touch(kHealthExportBtn.x + 20, kHealthExportBtn.y + 20).kind == ActionKind::export_log &&
      handle_touch(kHealthClearBtn.x + 20, kHealthClearBtn.y + 20).kind == ActionKind::clear_events &&
      handle_touch(kHealthResetUsbBtn.x + 20, kHealthResetUsbBtn.y + 20).kind == ActionKind::reset_usb_dongle;
  g_snapshot = saved_snapshot;
  g_node_filter = saved_node_filter;
  g_traffic_filter = saved_traffic_filter;
  g_view = saved_view;
  g_active = saved_active;
  g_node_details = saved_details;
  g_traffic_details = saved_traffic_details;
  g_traffic_offset = saved_traffic_offset;
  g_local_dirty = false;
  if (!filter_ok || !controls_ok || !traffic_scroll_ok || !traffic_controls_ok ||
      !traffic_filter_ok || !ov_controls_ok || !msg_controls_ok || !health_controls_ok) return false;
  return audio_header::self_check() && lora_channel::self_check() &&
         lora_channels::self_check() && lora_messages::self_check();
}

}  // namespace orcsdr::lora
