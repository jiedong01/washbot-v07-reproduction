#pragma once

#include <cstdint>
#include <mutex>

namespace washbot::protocol5
{

// A mode ACK alone does not order delayed SYSTEM_STATE packets. A BASE_STATE
// echo of a STOP sent after that ACK provides a same-boot MCU timestamp anchor.
// A later RUNNING SYSTEM_STATE is then causally newer than the mode request.
class ModeCausality
{
public:
  void acknowledge(uint16_t boot, uint16_t session, uint64_t generation, int64_t now_ns)
  {
    if (boot == 0U || session == 0U || generation == 0U || now_ns <= 0) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (boot_ == boot && session_ == session && generation_ == generation && acknowledged_) {
      return;  // An idempotent duplicate ACK must not reset a valid anchor.
    }
    boot_ = boot;
    session_ = session;
    generation_ = generation;
    ack_ns_ = now_ns;
    acknowledged_ = true;
    have_anchor_ = false;
    confirmed_ = false;
  }

  void invalidate(uint16_t boot, uint16_t session, uint64_t generation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (boot == boot_ && session == session_ && generation == generation_) {
      acknowledged_ = have_anchor_ = confirmed_ = false;
    }
  }

  void observe_base(uint16_t boot, uint16_t session, uint32_t stamp_ms,
                    int64_t echoed_send_ns, bool echoed_stop)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!acknowledged_ || have_anchor_ || boot != boot_ || session != session_ ||
        !echoed_stop || echoed_send_ns < ack_ns_)
    {
      return;
    }
    anchor_stamp_ms_ = stamp_ms;
    have_anchor_ = true;
  }

  void observe_system(uint16_t boot, uint16_t session, uint64_t generation,
                      uint32_t stamp_ms, bool running_and_matching)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!acknowledged_ || !have_anchor_ || boot != boot_ || session != session_ ||
        generation != generation_)
    {
      return;
    }
    const uint32_t delta = stamp_ms - anchor_stamp_ms_;
    if (delta == 0U || delta >= (uint32_t{1} << 31U)) {return;}
    confirmed_ = running_and_matching;
  }

  bool confirmed(uint16_t boot, uint16_t session, uint64_t generation) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return acknowledged_ && have_anchor_ && confirmed_ && boot == boot_ &&
           session == session_ && generation == generation_;
  }

private:
  mutable std::mutex mutex_;
  uint16_t boot_{0U};
  uint16_t session_{0U};
  uint64_t generation_{0U};
  int64_t ack_ns_{0};
  uint32_t anchor_stamp_ms_{0U};
  bool acknowledged_{false};
  bool have_anchor_{false};
  bool confirmed_{false};
};

}  // namespace washbot::protocol5
