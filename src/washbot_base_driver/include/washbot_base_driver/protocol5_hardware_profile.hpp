#pragma once

#include "washbot_base_driver/protocol5.hpp"
#include <stdexcept>
#include <string>

namespace washbot::protocol5
{
inline uint32_t hardware_profile_mask(const std::string & profile)
{
  if (profile == "full_product") {
    return kRequiredCapabilityMask;
  }
  if (profile == "motion_only") {
    return kCapabilityUltrasonic | kCapabilityImuOnMcu;
  }
  throw std::invalid_argument("hardware_profile must be full_product or motion_only");
}

inline uint32_t validate_hardware_profile(const std::string & profile, int64_t mask)
{
  const auto required = hardware_profile_mask(profile);
  if (mask != static_cast<int64_t>(required)) {
    throw std::invalid_argument(
            "capability mask must match the explicitly selected hardware_profile");
  }
  return required;
}

inline bool hardware_profile_allows_mode(const std::string & profile, RobotMode mode)
{
  return profile != "motion_only" || mode != RobotMode::AutoWork;
}
}  // namespace washbot::protocol5
