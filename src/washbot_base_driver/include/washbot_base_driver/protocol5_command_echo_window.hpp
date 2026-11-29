#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>

namespace washbot::protocol5
{

// A matching MCU command echo is causal evidence that this BASE_STATE was
// generated after the host sent that command. Only successful sends may be
// recorded. This bounds frame age by the host's monotonic send-to-receipt time;
// it does not prove physical sensor accuracy or authenticate the transport.
class CommandEchoWindow
{
public:
  bool record_sent(uint16_t session_id, uint16_t sequence, int64_t sent_ns,
                   bool explicit_stop = false)
  {
    if (session_id == 0U || sent_ns < 0) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    entries_[next_] = {session_id, sequence, sent_ns, true, explicit_stop};
    next_ = (next_ + 1U) % entries_.size();
    return true;
  }

  // An upper bound on the age of a BASE_STATE that echoes this send.
  std::optional<int64_t> age_ns(
    uint16_t session_id, uint16_t sequence, int64_t now_ns) const
  {
    if (session_id == 0U || now_ns < 0) {
      return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t offset = 0U; offset < entries_.size(); ++offset) {
      const std::size_t index = (next_ + entries_.size() - 1U - offset) % entries_.size();
      const auto &entry = entries_[index];
      if (entry.valid && entry.session_id == session_id && entry.sequence == sequence) {
        if (now_ns < entry.sent_ns) {
          return std::nullopt;
        }
        return now_ns - entry.sent_ns;
      }
    }
    return std::nullopt;
  }

  // Only successfully sent explicit STOP frames may establish a mode anchor.
  std::optional<int64_t> stop_sent_ns(uint16_t session_id, uint16_t sequence) const
  {
    if (session_id == 0U) {return std::nullopt;}
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t offset = 0U; offset < entries_.size(); ++offset) {
      const std::size_t index = (next_ + entries_.size() - 1U - offset) % entries_.size();
      const auto &entry = entries_[index];
      if (entry.valid && entry.session_id == session_id && entry.sequence == sequence) {
        return entry.explicit_stop ? std::optional<int64_t>(entry.sent_ns) : std::nullopt;
      }
    }
    return std::nullopt;
  }

  bool is_fresh(
    uint16_t session_id, uint16_t sequence, int64_t now_ns, int max_age_ms) const
  {
    if (max_age_ms <= 0 || max_age_ms > 60'000) {
      return false;
    }
    const auto age = age_ns(session_id, sequence, now_ns);
    return age.has_value() && *age < static_cast<int64_t>(max_age_ms) * 1'000'000LL;
  }

private:
  struct Entry
  {
    uint16_t session_id{0U};
    uint16_t sequence{0U};
    int64_t sent_ns{0};
    bool valid{false};
    bool explicit_stop{false};
  };
  mutable std::mutex mutex_;
  std::array<Entry, 1024U> entries_{};
  std::size_t next_{0U};
};

}  // namespace washbot::protocol5
