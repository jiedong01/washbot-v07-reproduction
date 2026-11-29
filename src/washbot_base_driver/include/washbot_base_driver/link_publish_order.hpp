#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace washbot {
struct LinkPublishRecord {
  uint64_t publish_seq{0}, thread_id{0}, command_generation{0};
  int64_t stamp_capture_ns{0}, publish_call_ns{0};
  uint16_t session_id{0};
  bool communication_ready{false}, motion_allowed{false};
  std::string source;
};
struct LinkPublishStats { uint64_t seq{0}, reorder_count{0}; int64_t stamp{0}; };
// No state/runtime locks are acquired here. Callers finish snapshots first.
class LinkPublishOrder {
public:
  template<class Capture, class Now, class Publish>
  std::vector<LinkPublishRecord> publish(LinkPublishRecord record, Capture capture,
                                       Now now, Publish publish_message) {
    std::lock_guard<std::mutex> lock(mutex_);
    record.publish_seq = stats_.seq + 1;
    record.thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());
    record.stamp_capture_ns = capture();
    record.publish_call_ns = now();
    publish_message(record.stamp_capture_ns);
    const bool backwards = stats_.seq && record.stamp_capture_ns < stats_.stamp;
    stats_.seq = record.publish_seq;
    stats_.stamp = record.stamp_capture_ns;
    if (backwards) ++stats_.reorder_count;
    recent_.push_back(record);
    if (recent_.size() > 64) recent_.pop_front();
    // At most three dumps per process; counters remain exact thereafter.
    if (backwards && stats_.reorder_count <= 3) return {recent_.begin(), recent_.end()};
    return {};
  }
  LinkPublishStats stats() const { std::lock_guard<std::mutex> lock(mutex_); return stats_; }
private:
  mutable std::mutex mutex_;
  LinkPublishStats stats_;
  std::deque<LinkPublishRecord> recent_;
};
}  // namespace washbot
