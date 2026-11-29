#pragma once

#include <cstdint>

namespace washbot::protocol5
{

// HeadingGate accepts at most 300 ms validity and 20 ms future clock skew.
// Wait past both bounds before releasing a vanished publisher's ownership.
constexpr int64_t kHeadingOwnerQuietNs = 320'000'000LL;

struct HeadingOwnerReleaseEvidence
{
  bool previous_owner_present{true};
  bool candidate_stop_valid{false};
  bool current_identity_matches{false};
  bool fresh_stopped_feedback{false};
  int64_t last_owner_input_ns{0};
  int64_t now_ns{0};
};

inline bool can_release_heading_owner(const HeadingOwnerReleaseEvidence &evidence) noexcept
{
  return !evidence.previous_owner_present && evidence.candidate_stop_valid &&
         evidence.current_identity_matches &&
         evidence.fresh_stopped_feedback && evidence.last_owner_input_ns > 0 &&
         evidence.now_ns >= evidence.last_owner_input_ns &&
         evidence.now_ns - evidence.last_owner_input_ns > kHeadingOwnerQuietNs;
}

}  // namespace washbot::protocol5
