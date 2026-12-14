#include "lora_message_store.hpp"

#ifdef ESP_PLATFORM
#include <esp_attr.h>
#else
#ifndef EXT_RAM_BSS_ATTR
#define EXT_RAM_BSS_ATTR
#endif
#endif

#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace orcsdr::lora_messages {
namespace {

struct ChannelBucket {
  Message ring[kMessagesPerChannel]{};
  size_t head = 0;   // next write index
  size_t count = 0;  // 0..kMessagesPerChannel
  uint16_t unread = 0;
};

struct StoreState {
  ChannelBucket buckets[kChannels]{};
  lora_log::Record traffic[kTrafficCapacity]{};
  size_t traffic_head = 0;
  size_t traffic_count = 0;
};

EXT_RAM_BSS_ATTR StoreState g_store{};
std::mutex g_mutex;
std::atomic<uint32_t> g_revision{0};

}  // namespace

bool observe(const lora_log::Record& record, const char* resolved_sender_name, bool mark_unread) {
  if (record.port != 1 || record.channel_index >= kChannels || record.text[0] == '\0') return false;

  std::lock_guard<std::mutex> lock(g_mutex);
  auto& bucket = g_store.buckets[record.channel_index];

  // Deduplicate mesh rebroadcasts by (sender, packet_id) within this channel.
  if (record.packet_id != 0) {
    for (size_t i = 0; i < bucket.count; ++i) {
      const size_t idx = (bucket.head + kMessagesPerChannel - 1u - i) % kMessagesPerChannel;
      const auto& existing = bucket.ring[idx];
      if (existing.sender == record.sender && existing.packet_id == record.packet_id) return false;
    }
  }

  Message msg{};
  msg.sender = record.sender;
  msg.destination = record.destination;
  msg.packet_id = record.packet_id;
  msg.received_ms = record.received_ms;
  msg.received_utc = record.received_utc;
  msg.snr_tenths = record.snr_tenths;
  msg.signal_tenths = record.signal_tenths;
  msg.port = record.port;
  msg.hops = record.hops;
  msg.channel_index = record.channel_index;
  msg.channel_hash = record.channel_hash;
  msg.encrypted = record.encrypted;
  if (resolved_sender_name != nullptr && resolved_sender_name[0] != '\0') {
    std::snprintf(msg.sender_name, sizeof(msg.sender_name), "%s", resolved_sender_name);
  } else if (record.long_name[0] != '\0') {
    std::snprintf(msg.sender_name, sizeof(msg.sender_name), "%s", record.long_name);
  } else if (record.short_name[0] != '\0') {
    std::snprintf(msg.sender_name, sizeof(msg.sender_name), "%s", record.short_name);
  }
  std::snprintf(msg.text, sizeof(msg.text), "%s", record.text);

  bucket.ring[bucket.head] = msg;
  bucket.head = (bucket.head + 1u) % kMessagesPerChannel;
  if (bucket.count < kMessagesPerChannel) ++bucket.count;
  if (mark_unread && bucket.unread < UINT16_MAX) ++bucket.unread;
  g_revision.fetch_add(1u, std::memory_order_release);
  return true;
}

size_t count(uint8_t channel_index) {
  if (channel_index >= kChannels) return 0;
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_store.buckets[channel_index].count;
}

uint16_t unread(uint8_t channel_index) {
  if (channel_index >= kChannels) return 0;
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_store.buckets[channel_index].unread;
}

uint32_t total_unread() {
  std::lock_guard<std::mutex> lock(g_mutex);
  uint32_t sum = 0;
  for (size_t i = 0; i < kChannels; ++i) sum += g_store.buckets[i].unread;
  return sum;
}

uint32_t revision() { return g_revision.load(std::memory_order_acquire); }

bool get_newest(uint8_t channel_index, size_t newest_index, Message* out) {
  if (channel_index >= kChannels || out == nullptr) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  const auto& bucket = g_store.buckets[channel_index];
  if (newest_index >= bucket.count) return false;
  const size_t idx =
      (bucket.head + kMessagesPerChannel - 1u - newest_index) % kMessagesPerChannel;
  *out = bucket.ring[idx];
  return true;
}

bool latest_preview(uint8_t channel_index, Message* out) {
  return get_newest(channel_index, 0, out);
}

void clear_unread(uint8_t channel_index) {
  if (channel_index >= kChannels) return;
  std::lock_guard<std::mutex> lock(g_mutex);
  if (g_store.buckets[channel_index].unread != 0) {
    g_store.buckets[channel_index].unread = 0;
    g_revision.fetch_add(1u, std::memory_order_release);
  }
}

void clear_channel(uint8_t channel_index) {
  if (channel_index >= kChannels) return;
  std::lock_guard<std::mutex> lock(g_mutex);
  g_store.buckets[channel_index] = ChannelBucket{};
  g_revision.fetch_add(1u, std::memory_order_release);
}

void clear_all() {
  std::lock_guard<std::mutex> lock(g_mutex);
  for (size_t i = 0; i < kChannels; ++i) g_store.buckets[i] = ChannelBucket{};
  g_revision.fetch_add(1u, std::memory_order_release);
}

void observe_traffic(const lora_log::Record& record) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_store.traffic[g_store.traffic_head] = record;
  g_store.traffic_head = (g_store.traffic_head + 1u) % kTrafficCapacity;
  if (g_store.traffic_count < kTrafficCapacity) ++g_store.traffic_count;
  g_revision.fetch_add(1u, std::memory_order_release);
}

size_t traffic_count() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_store.traffic_count;
}

bool traffic_get_newest(size_t newest_index, lora_log::Record* out) {
  if (out == nullptr) return false;
  std::lock_guard<std::mutex> lock(g_mutex);
  if (newest_index >= g_store.traffic_count) return false;
  const size_t idx =
      (g_store.traffic_head + kTrafficCapacity - 1u - newest_index) % kTrafficCapacity;
  *out = g_store.traffic[idx];
  return true;
}

void clear_traffic() {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_store.traffic_head = 0;
  g_store.traffic_count = 0;
  g_revision.fetch_add(1u, std::memory_order_release);
}

bool self_check() {
  clear_all();
  clear_traffic();
  lora_log::Record r{};
  r.sender = 0x11223344;
  r.packet_id = 100;
  r.port = 1;
  r.channel_index = 1;
  r.channel_hash = 0x55;
  std::snprintf(r.text, sizeof(r.text), "hello ch1");
  if (!observe(r, "NodeA", true)) return false;
  if (observe(r, "NodeA", true)) return false;  // duplicate rejected
  if (count(1) != 1 || unread(1) != 1 || total_unread() != 1) return false;

  r.packet_id = 101;
  std::snprintf(r.text, sizeof(r.text), "second msg");
  if (!observe(r, "NodeA", true)) return false;
  Message m{};
  if (!get_newest(1, 0, &m) || std::strcmp(m.text, "second msg") != 0) return false;
  if (!get_newest(1, 1, &m) || std::strcmp(m.text, "hello ch1") != 0) return false;

  // Non-text port or unmatched channel must be ignored by message store.
  r.packet_id = 102;
  r.port = 67;
  if (observe(r, "NodeA", true)) return false;
  r.port = 1;
  r.channel_index = UINT8_MAX;
  if (observe(r, "NodeA", true)) return false;

  // Traffic ring stores all packets newest-first up to kTrafficCapacity.
  observe_traffic(r);
  lora_log::Record t{};
  if (traffic_count() != 1 || !traffic_get_newest(0, &t) || t.packet_id != 102) return false;

  clear_unread(1);
  if (unread(1) != 0 || total_unread() != 0) return false;
  clear_all();
  clear_traffic();
  return count(1) == 0 && traffic_count() == 0;
}

}  // namespace orcsdr::lora_messages
