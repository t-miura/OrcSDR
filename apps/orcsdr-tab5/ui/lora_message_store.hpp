#pragma once

#include "lora_channels.hpp"
#include "lora_packet_log.hpp"

#include <cstddef>
#include <cstdint>

namespace orcsdr::lora_messages {

constexpr size_t kChannels = lora_channels::kMaxChannels;  // 8 channels (0..7)
constexpr size_t kMessagesPerChannel = 32;
constexpr size_t kTrafficCapacity = 64;

struct Message {
  uint32_t sender = 0;
  uint32_t destination = 0;
  uint32_t packet_id = 0;
  uint32_t received_ms = 0;
  uint32_t received_utc = 0;
  int16_t snr_tenths = INT16_MAX;
  int16_t signal_tenths = INT16_MAX;
  uint16_t port = 1;
  uint8_t hops = UINT8_MAX;
  uint8_t channel_index = 0;
  uint8_t channel_hash = 0;
  bool encrypted = false;
  char sender_name[32]{};
  char text[112]{};
};

// Stores a decoded text message (port == 1) in its matched channel bucket (0..7).
// Returns true if inserted (false if ignored or duplicate sender+packet_id).
bool observe(const lora_log::Record& record, const char* resolved_sender_name, bool mark_unread);

size_t count(uint8_t channel_index);
uint16_t unread(uint8_t channel_index);
uint32_t total_unread();
uint32_t revision();

// Reads message by newest-first index (0 = newest message in that channel).
bool get_newest(uint8_t channel_index, size_t newest_index, Message* out);
bool latest_preview(uint8_t channel_index, Message* out);

void clear_unread(uint8_t channel_index);
void clear_channel(uint8_t channel_index);
void clear_all();

// 64-packet PSRAM ring buffer for the TRAFFIC view (all ports, including encrypted frames).
void observe_traffic(const lora_log::Record& record);
size_t traffic_count();
bool traffic_get_newest(size_t newest_index, lora_log::Record* out);
void clear_traffic();

bool self_check();

}  // namespace orcsdr::lora_messages
