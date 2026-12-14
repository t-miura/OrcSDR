#pragma once

#include <cstddef>
#include <cstdint>

namespace orcsdr::lora {

constexpr size_t kNodeCapacity = 16;
constexpr size_t kEventCapacity = 16;
constexpr size_t kSurveyResultCapacity = 3;

enum class View : uint8_t { overview, messages, nodes, traffic, map, rf_health, count };

struct Node {
  uint32_t id = 0;
  uint32_t seen_ms = 0;
  int32_t latitude_e7 = INT32_MAX;
  int32_t longitude_e7 = INT32_MAX;
  int16_t signal_tenths = INT16_MAX;
  int16_t snr_tenths = INT16_MAX;
  int16_t altitude_m = INT16_MIN;
  uint8_t battery_percent = UINT8_MAX;
  uint8_t hops = UINT8_MAX;
  bool favorite = false;
  char name[32]{};
  char role[16]{};
};

struct Event {
  uint32_t sender = 0;
  uint32_t destination = 0;
  uint32_t packet_id = 0;
  uint32_t received_ms = 0;
  uint32_t received_utc = 0;
  int32_t latitude_e7 = INT32_MAX;
  int32_t longitude_e7 = INT32_MAX;
  int16_t signal_tenths = INT16_MAX;
  int16_t snr_tenths = INT16_MAX;
  uint16_t port = 0;
  uint8_t hops = UINT8_MAX;
  uint8_t channel_index = UINT8_MAX;
  uint8_t channel_hash = 0;
  bool encrypted = false;
  bool verified = false;
  char text[112]{};
};

struct SurveyReading {
  uint32_t frequency_hz = 0;
  float level_dbfs = -120.0f;
};

struct Snapshot {
  uint32_t revision = 0;
  uint32_t frequency_hz = 0;
  uint32_t span_hz = 0;
  uint32_t effective_sps = 0;
  uint32_t target_sps = 960000;
  uint32_t usb_overruns = 0;
  uint32_t consumer_drops = 0;
  uint32_t decoded_frames = 0;
  uint32_t crc_ok = 0;
  uint32_t encrypted_frames = 0;
  uint32_t log_drops = 0;
  uint32_t uptime_seconds = 0;
  uint32_t survey_progress = 0;
  uint8_t sf = 11;
  uint8_t cr = 5;
  uint8_t region_index = 0;
  uint8_t region_count = 0;
  uint8_t preset_index = 0;
  uint8_t bw_option_index = 8;
  uint8_t ldro_mode = 0;       // 0=Auto, 1=On, 2=Off
  uint8_t preamble_length = 0; // 0=Auto, or 8, 12, 16, 32
  uint8_t sync_word = 0;       // 0=Any, or 0x2B, 0x12, 0x34
  bool use_preset = true;
  bool ldro_effective = false;
  uint16_t channel_slot = 0;
  uint16_t channel_count = 0;
  uint16_t default_slot = 0;
  uint32_t bandwidth_hz = 250000;
  uint32_t override_frequency_hz = 0;
  int32_t frequency_offset_hz = 0;
  int16_t dongle_ppm = 0;
  int32_t last_cfo_tenths_hz = INT32_MAX;  // INT32_MAX = no packet decoded yet
  int16_t last_snr_tenths = INT16_MAX;
  int16_t last_signal_tenths = INT16_MAX;
  int32_t battery_percent = -1;
  float noise_dbfs = -90.0f;
  float trigger_dbfs = -75.0f;
  float relative_dbfs = -90.0f;
  bool running = false;
  bool driver_ready = false;
  bool wifi_connected = false;
  bool sound_enabled = true;
  bool sd_logging = false;
  bool survey_active = false;
  bool iq_recording = false;
  bool iq_ready = false;
  bool iq_busy = false;
  bool native_decoder_ready = false;
  bool key_loaded = false;
  char profile[24]{};
  char region[24]{};
  char channel_name[16]{};
  char psk_summary[24]{};
  char log_status[48]{};
  SurveyReading survey_results[kSurveyResultCapacity]{};
  Node nodes[kNodeCapacity]{};
  Event events[kEventCapacity]{};
  uint8_t node_count = 0;
  uint8_t event_count = 0;
  uint8_t selected_node = 0;
  uint8_t survey_result_count = 0;
  uint8_t active_channel_count = 1;
  uint32_t messages_revision = 0;
  uint32_t channels_revision = 0;
};

enum class ActionKind : uint8_t {
  none,
  refresh,
  select_view,
  select_node,
  toggle_favorite,
  toggle_packet_details,
  filter_next,
  scan_toggle,
  record_iq_toggle,
  logging_toggle,
  clear_events,
  export_log,
  reset_usb_dongle,
  center_map,
  follow_node,
  mark_point,
  save_snapshot,
  open_channels,
  region_previous,
  region_next,
  region_select,
  channel_previous,
  channel_next,
  channel_select,
  channel_default,
  region_default_preset,
  preset_previous,
  preset_next,
  preset_select,
  set_use_preset,
  manual_bw_previous,
  manual_bw_next,
  manual_sf_previous,
  manual_sf_next,
  manual_cr_previous,
  manual_cr_next,
  manual_ldro_previous,
  manual_ldro_next,
  manual_preamble_previous,
  manual_preamble_next,
  manual_sync_word_previous,
  manual_sync_word_next,
  set_override_frequency,
  adjust_frequency_offset,
  clear_frequency_offset,
  set_channel_name,
  set_psk_text,
  cycle_psk_quick,
  adjust_dongle_ppm,
  reset_dongle_ppm,
  auto_calibrate_ppm,
  open_mesh_channels,
  mesh_channel_add,
  mesh_channel_set_name,
  mesh_channel_set_psk,
  mesh_channel_cycle_psk,
  mesh_channel_delete,
  mesh_channel_reload_sd,
  clear_channel_messages,
  open_settings,
  exit_home,
};

struct Action {
  ActionKind kind = ActionKind::none;
  uint32_t value = 0;
};

void enter(const Snapshot& snapshot);
void leave();
void draw();
void update(const Snapshot& snapshot);
void draw_spectrum(const float* levels, size_t first_bin, size_t visible_bins, float floor);
Action handle_touch(int32_t x, int32_t y);
bool active();
bool spectrum_active();
void open_channel_picker();
void open_mesh_channels();
const char* pending_text();
View view();
void show_documentation_view(View view, const Snapshot& snapshot);
void toggle_filter();
void toggle_packet_details();
void center_on_selected();
void toggle_follow_node();
enum class MapControl : uint8_t { pan, zoom_in, zoom_out, receiver, node, follow_on, follow_off };
struct MapState {
  bool ready=false,following=false;
  uint32_t following_node_id=0;
  int32_t latitude_e7=0,longitude_e7=0;
  uint8_t zoom=0;
};
MapState map_state();
void service_map();
bool map_control(MapControl,int east_px=0,int south_px=0);
bool map_touch(int32_t x,int32_t y,bool pressed,bool new_press);
bool handle_map_command(const char*,bool authenticated,void (*write)(const char*));
bool self_check();

}  // namespace orcsdr::lora
