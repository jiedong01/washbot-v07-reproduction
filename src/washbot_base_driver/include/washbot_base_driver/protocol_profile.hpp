#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace washbot
{

enum class ProtocolProfileKind
{
  FullProtocol4,
  BasicProtocol41,
  BasicProtocol42,
  BasicProtocol43,
  AdvancedProtocol44,
  AdvancedProtocol5,
};

struct ProtocolProfile
{
  ProtocolProfileKind kind;
  const char *version;
  bool requires_udp;
  bool requires_ultrasonic_readiness;
  bool enforce_state_sequence;
  bool requires_protocol41_invalid_odometry;
  bool enables_protocol42_odometry;
  int valid_ms_min;
  int valid_ms_max;
  int default_valid_ms;
  double default_command_send_rate_hz;
  int default_command_timeout_ms;
};

enum class SequenceRelation
{
  Newer,
  Duplicate,
  Older,
};

constexpr SequenceRelation compare_modular_sequence(
  uint16_t candidate, uint16_t reference) noexcept
{
  const uint16_t delta = static_cast<uint16_t>(candidate - reference);
  if (delta == 0U) {
    return SequenceRelation::Duplicate;
  }
  return delta < 0x8000U ?
         SequenceRelation::Newer : SequenceRelation::Older;
}

class SequenceTracker
{
public:
  enum class Result {Accepted, Duplicate, Old};

  Result accept(uint16_t sequence) noexcept
  {
    if (!initialized_) {
      initialized_ = true;
      last_ = sequence;
      return Result::Accepted;
    }
    const SequenceRelation relation = compare_modular_sequence(sequence, last_);
    if (relation == SequenceRelation::Duplicate) {
      return Result::Duplicate;
    }
    if (relation == SequenceRelation::Older) {
      return Result::Old;
    }
    last_ = sequence;
    return Result::Accepted;
  }

  void reset() noexcept
  {
    initialized_ = false;
    last_ = 0U;
  }

  bool initialized() const noexcept
  {
    return initialized_;
  }

  uint16_t last() const noexcept
  {
    return last_;
  }

private:
  bool initialized_{false};
  uint16_t last_{0U};
};

class TxSequenceRegistry
{
public:
  explicit TxSequenceRegistry(uint16_t initial_sequence = 0U) noexcept
  {
    reset_all(initial_sequence);
  }

  uint16_t next(uint8_t message_type) noexcept
  {
    return sequences_[message_type].fetch_add(1U, std::memory_order_relaxed);
  }

  uint16_t peek_next(uint8_t message_type) const noexcept
  {
    return sequences_[message_type].load(std::memory_order_relaxed);
  }

  void reset(uint8_t message_type, uint16_t next_sequence = 0U) noexcept
  {
    sequences_[message_type].store(next_sequence, std::memory_order_relaxed);
  }

  void reset_all(uint16_t next_sequence = 0U) noexcept
  {
    for (auto &sequence : sequences_) {
      sequence.store(next_sequence, std::memory_order_relaxed);
    }
  }

private:
  std::array<std::atomic<uint16_t>, 256U> sequences_{};
};

class RxSequenceRegistry
{
public:
  SequenceTracker::Result accept(
    uint8_t message_type, uint16_t sequence) noexcept
  {
    return trackers_[message_type].accept(sequence);
  }

  void reset(uint8_t message_type) noexcept
  {
    trackers_[message_type].reset();
  }

  void reset_all() noexcept
  {
    for (auto &tracker : trackers_) {
      tracker.reset();
    }
  }

private:
  std::array<SequenceTracker, 256U> trackers_{};
};

constexpr uint32_t kProtocolUltrasonicStatusMask =
  (uint32_t{1} << 4U) |   // ULTRASONIC_LIMITED
  (uint32_t{1} << 5U) |   // ULTRASONIC_STOP
  (uint32_t{1} << 6U) |   // ULTRASONIC_FAULT
  (uint32_t{1} << 21U) |  // ULTRASONIC_STALE
  (uint32_t{1} << 22U);   // ULTRASONIC_CROSSTALK

constexpr uint8_t kProtocol43ForwardSensorMask = 0x03U;
constexpr uint8_t kProtocol43ReverseSensorMask = 0x0CU;
constexpr uint8_t kProtocol43AllSensorMask = 0x0FU;
constexpr uint8_t kProtocol5ForwardSensorMask = 0x03U;
constexpr uint8_t kProtocol5ReverseSensorMask = 0x0CU;
constexpr uint8_t kProtocol5RequiredValidSensorMask = 0x0FU;
constexpr uint8_t kProtocol5AllSensorMask = 0x0FU;
constexpr double kProtocol43MaintenanceMaxVx = 0.05;
constexpr double kProtocol43MaintenanceMaxWz = 0.10;

inline uint32_t startup_blocking_mask_for_profile(
  const ProtocolProfile &profile, uint32_t mask)
{
  // Protocol stage is not negotiated on the wire. An upgraded lower
  // controller can therefore report ultrasonic status while the host is
  // intentionally running a pre-ultrasonic profile for regression.
  return profile.requires_ultrasonic_readiness ?
         mask : mask & ~kProtocolUltrasonicStatusMask;
}

inline bool protocol43_should_close_session(
  const ProtocolProfile &profile, bool autonomous_mode,
  uint8_t stop_mask, uint8_t fault_mask)
{
  // Maintenance control may request a new, low-speed command away from an
  // obstacle. Autonomous control must close the host motion gate even when a
  // lower-controller BASE_STATE omits the redundant ultrasonic status bits.
  return profile.kind == ProtocolProfileKind::BasicProtocol43 &&
         autonomous_mode &&
         ((stop_mask | fault_mask) & kProtocol43AllSensorMask) != 0U;
}

inline bool ultrasonic_session_acceptable(
  const ProtocolProfile &profile, bool autonomous_mode,
  bool state_recent, bool all_channels_healthy, bool obstacle_active)
{
  if (!profile.requires_ultrasonic_readiness) {
    return true;
  }
  if (!state_recent) {
    return false;
  }
  if (profile.kind == ProtocolProfileKind::BasicProtocol43 && !autonomous_mode) {
    // A fresh, semantically valid frame is sufficient to establish a limited
    // maintenance session. Each outgoing direction is checked separately.
    return true;
  }
  return all_channels_healthy && !obstacle_active;
}

inline bool protocol43_maintenance_speed_limits_acceptable(
  const ProtocolProfile &profile, bool autonomous_mode,
  double max_vx, double max_wz)
{
  if (profile.kind != ProtocolProfileKind::BasicProtocol43 || autonomous_mode) {
    return true;
  }
  return max_vx <= kProtocol43MaintenanceMaxVx &&
         max_wz <= kProtocol43MaintenanceMaxWz;
}

inline bool protocol44_command_topic_acceptable(
  const ProtocolProfile &profile, const std::string &topic)
{
  if (profile.kind != ProtocolProfileKind::AdvancedProtocol44) {
    return true;
  }
  if (topic.empty() || topic.front() != '/') {
    return false;
  }
  constexpr std::array<const char *, 8U> kUpstreamOrLegacyTopics = {
    "/cmd_vel",
    "/cmd_vel_nav",
    "/cmd_vel_task",
    "/cmd_vel_teleop",
    "/cmd_vel_selected",
    "/cmd_vel_smoothed",
    "/cmd_vel_collision_safe",
    "/base/cmd_motion",
  };
  for (const char *blocked_topic : kUpstreamOrLegacyTopics) {
    if (topic == blocked_topic) {
      return false;
    }
  }
  return true;
}

inline uint8_t protocol43_command_sensor_mask(int16_t vx_mm_s, int16_t wz_mrad_s)
{
  if (wz_mrad_s != 0) {
    return kProtocol43AllSensorMask;
  }
  if (vx_mm_s > 0) {
    return kProtocol43ForwardSensorMask;
  }
  if (vx_mm_s < 0) {
    return kProtocol43ReverseSensorMask;
  }
  return 0U;
}

inline bool protocol43_command_blocked(
  const ProtocolProfile &profile, int16_t vx_mm_s, int16_t wz_mrad_s,
  uint8_t stop_mask, uint8_t fault_mask)
{
  if (profile.kind != ProtocolProfileKind::BasicProtocol43) {
    return false;
  }
  const uint8_t command_mask = protocol43_command_sensor_mask(vx_mm_s, wz_mrad_s);
  const uint8_t blocked_mask = static_cast<uint8_t>(
    (stop_mask | fault_mask) & kProtocol43AllSensorMask);
  return (command_mask & blocked_mask) != 0U;
}

inline uint8_t protocol5_command_sensor_mask(int16_t vx_mm_s, int16_t wz_mrad_s)
{
  // Locked P5 geometry: US0 front, US1 right-front, US2 right-rear, US3 rear.
  if (wz_mrad_s != 0) {
    return kProtocol5AllSensorMask;
  }
  if (vx_mm_s > 0) {
    return kProtocol5ForwardSensorMask;
  }
  return vx_mm_s < 0 ? kProtocol5ReverseSensorMask : 0U;
}

inline bool protocol5_ultrasonic_valid_mask_ready(uint8_t valid_mask)
{
  return (valid_mask & kProtocol5RequiredValidSensorMask) ==
         kProtocol5RequiredValidSensorMask;
}

inline bool protocol5_command_blocked(
  const ProtocolProfile &profile, int16_t vx_mm_s, int16_t wz_mrad_s,
  uint8_t stop_mask, uint8_t hard_stop_mask, uint8_t fault_mask)
{
  if (profile.kind != ProtocolProfileKind::AdvancedProtocol5) {
    return false;
  }
  const uint8_t command_mask = protocol5_command_sensor_mask(vx_mm_s, wz_mrad_s);
  const uint8_t blocked_mask = static_cast<uint8_t>(
    (stop_mask | hard_stop_mask | fault_mask) & kProtocol5AllSensorMask);
  return (command_mask & blocked_mask) != 0U;
}

inline double protocol5_ultrasonic_limit_scale(
  double vx, double wz, uint16_t forward_mm_s,
  uint16_t reverse_mm_s, uint16_t rotation_mrad_s)
{
  double scale = 1.0;
  if (vx != 0.0) {
    const double limit = static_cast<double>(vx > 0.0 ? forward_mm_s : reverse_mm_s);
    scale = std::min(scale, limit / (1000.0 * std::abs(vx)));
  }
  if (wz != 0.0) {
    scale = std::min(scale, static_cast<double>(rotation_mrad_s) /
      (1000.0 * std::abs(wz)));
  }
  return scale;
}

class Protocol43HostInterlock
{
public:
  bool update(uint8_t stop_mask, uint8_t fault_mask)
  {
    const uint8_t next_stop_mask = static_cast<uint8_t>(
      stop_mask & kProtocol43AllSensorMask);
    const uint8_t next_fault_mask = static_cast<uint8_t>(
      fault_mask & kProtocol43AllSensorMask);
    const uint8_t previous_blocked_mask = blocked_mask();
    stop_mask_ = next_stop_mask;
    fault_mask_ = next_fault_mask;
    return (blocked_mask() & static_cast<uint8_t>(~previous_blocked_mask)) != 0U;
  }

  uint8_t stop_mask() const noexcept
  {
    return stop_mask_;
  }

  uint8_t fault_mask() const noexcept
  {
    return fault_mask_;
  }

  uint8_t blocked_mask() const noexcept
  {
    return static_cast<uint8_t>(stop_mask_ | fault_mask_);
  }

  bool command_blocked(
    const ProtocolProfile &profile, int16_t vx_mm_s,
    int16_t wz_mrad_s) const
  {
    return protocol43_command_blocked(
      profile, vx_mm_s, wz_mrad_s, stop_mask_, fault_mask_);
  }

private:
  uint8_t stop_mask_{0U};
  uint8_t fault_mask_{0U};
};

inline ProtocolProfile protocol_profile_from_version(const std::string &version)
{
  if (version == "4.0") {
    return {
      ProtocolProfileKind::FullProtocol4, "4.0", false, true, true, false, false,
      50, 300, 100, 50.0, 100};
  }
  if (version == "4.1") {
    return {
      ProtocolProfileKind::BasicProtocol41, "4.1", true, false, false, true, false,
      100, 500, 100, 20.0, 300};
  }
  if (version == "4.2") {
    return {
      ProtocolProfileKind::BasicProtocol42, "4.2", true, false, false, false, true,
      100, 500, 100, 20.0, 300};
  }
  if (version == "4.3") {
    return {
      ProtocolProfileKind::BasicProtocol43, "4.3", true, true, false, false, true,
      100, 500, 100, 20.0, 300};
  }
  if (version == "4.4") {
    return {
      ProtocolProfileKind::AdvancedProtocol44, "4.4", true, true, true, false, true,
      50, 300, 100, 50.0, 100};
  }
  if (version == "5.0" || version == "6.0") {
    return {
      ProtocolProfileKind::AdvancedProtocol5, version == "6.0" ? "6.0" : "5.0", true, true, true, false, true,
      50, 300, 100, 50.0, 100};
  }
  throw std::invalid_argument(
          "unsupported protocol_version '" + version +
          "'; supported values are 4.0, 4.1, 4.2, 4.3, 4.4 and 5.0");
}

}  // namespace washbot
