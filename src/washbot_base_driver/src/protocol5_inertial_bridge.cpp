#include "washbot_base_driver/protocol5_inertial_bridge.hpp"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace washbot
{
namespace
{

constexpr double kMilliScale = 1.0 / 1000.0;
constexpr double kCentidegreeScale = 1.0 / 100.0;
constexpr int32_t kRollYawMinMrad = -3142;
constexpr int32_t kRollYawMaxMrad = 3142;
constexpr int32_t kPitchMinMrad = -1571;
constexpr int32_t kPitchMaxMrad = 1571;

std::optional<double> temperature_celsius(int16_t temperature_cdeg)
{
  if (temperature_cdeg == std::numeric_limits<int16_t>::min()) {
    return std::nullopt;
  }
  return static_cast<double>(temperature_cdeg) * kCentidegreeScale;
}

}  // namespace

Protocol5InertialBridge::Protocol5InertialBridge()
: Protocol5InertialBridge(Config{})
{
}

Protocol5InertialBridge::Protocol5InertialBridge(Config config)
: config_(config)
{
  if (config_.stale_threshold_ms <= 0 ||
      config_.mapping_stale_threshold_ms <= 0 ||
      config_.ros_clock_jump_tolerance_ms <= 0) {
    throw std::invalid_argument("invalid Protocol 5 inertial bridge configuration");
  }
}

void Protocol5InertialBridge::observe_clock_anchor(
  uint16_t boot_id, uint32_t stamp_ms, int64_t ros_time_ns,
  SteadyClock::time_point received_at)
{
  if (boot_id == 0U) {
    return;
  }
  const int64_t steady_time_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      received_at.time_since_epoch()).count();
  const int64_t candidate_ros_offset = ros_time_ns - steady_time_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  const bool boot_changed =
    clock_mapper_.anchored() && clock_mapper_.boot_id() != boot_id;
  const int64_t jump_tolerance_ns =
    static_cast<int64_t>(config_.ros_clock_jump_tolerance_ms) * 1000000LL;
  const bool ros_clock_anomaly = have_ros_steady_offset_ &&
    std::abs(candidate_ros_offset - ros_minus_steady_ns_) > jump_tolerance_ns;
  if (boot_changed || ros_clock_anomaly) {
    clock_mapper_.clear();
    clear_sample_state_locked(Protocol5SensorAvailability::Unavailable);
  }
  if (boot_changed) {
    ++boot_resets_;
  }
  if (ros_clock_anomaly) {
    ++clock_anomalies_;
    mapping_confirmation_required_ = true;
  } else if (mapping_confirmation_required_) {
    mapping_confirmation_required_ = false;
  }
  clock_mapper_.observe_anchor(boot_id, stamp_ms, steady_time_ns);
  ros_minus_steady_ns_ = candidate_ros_offset;
  have_ros_steady_offset_ = true;
  last_clock_anchor_time_ = received_at;
  have_clock_anchor_time_ = true;
}

void Protocol5InertialBridge::reset_for_transport()
{
  std::lock_guard<std::mutex> lock(mutex_);
  clock_mapper_.clear();
  have_clock_anchor_time_ = false;
  have_ros_steady_offset_ = false;
  mapping_confirmation_required_ = false;
  ++transport_resets_;
  clear_sample_state_locked(Protocol5SensorAvailability::Unavailable);
}

Protocol5InertialEvent Protocol5InertialBridge::on_imu(
  uint16_t sequence, const protocol5::ImuState &state,
  SteadyClock::time_point received_at)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol5InertialEvent event;
  ++imu_diagnostics_.received_frames;
  Protocol5ImuSample sample = convert_imu(
    clock_mapper_.boot_id(), sequence, state);
  update_last_frame(
    imu_diagnostics_, sequence, state.stamp_ms, state.status,
    static_cast<uint8_t>(state.calib_state), sample.calibrated,
    sample.saturated, sample.temperature_c);
  if (sample.saturated) {
    ++imu_diagnostics_.saturated_frames;
  }
  if (static_cast<uint8_t>(state.calib_state) > 3U) {
    ++imu_diagnostics_.invalid_frames;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Unavailable;
    return event;
  }
  if (sample.sensor_fault) {
    ++imu_diagnostics_.fault_frames;
    ++imu_diagnostics_.invalid_frames;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Fault;
    return event;
  }
  if (!sample.tilt_valid && !sample.yaw_valid &&
      !sample.angular_velocity_valid && !sample.acceleration_valid)
  {
    ++imu_diagnostics_.invalid_frames;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Unavailable;
    return event;
  }
  const auto mapping_stale_threshold =
    std::chrono::milliseconds(config_.mapping_stale_threshold_ms);
  if (!clock_mapper_.anchored() || !have_ros_steady_offset_ ||
      !have_clock_anchor_time_ || mapping_confirmation_required_ ||
      received_at < last_clock_anchor_time_ ||
      received_at - last_clock_anchor_time_ >= mapping_stale_threshold) {
    ++imu_diagnostics_.invalid_frames;
    ++imu_diagnostics_.time_mapping_failures;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Unavailable;
    return event;
  }
  if (have_last_imu_stamp_ &&
      !stamp_is_forward(state.stamp_ms, last_imu_stamp_))
  {
    ++imu_diagnostics_.invalid_frames;
    ++imu_diagnostics_.out_of_order_frames;
    return event;
  }
  const auto mapped_time = clock_mapper_.map(
    clock_mapper_.boot_id(), state.stamp_ms);
  if (!mapped_time.has_value()) {
    ++imu_diagnostics_.invalid_frames;
    ++imu_diagnostics_.time_mapping_failures;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Unavailable;
    return event;
  }

  const int64_t mapped_ros_time_ns =
    mapped_time.value() + ros_minus_steady_ns_;
  if (have_last_published_ros_time_ &&
      mapped_ros_time_ns <= last_published_ros_time_ns_) {
    ++imu_diagnostics_.invalid_frames;
    ++imu_diagnostics_.time_mapping_failures;
    imu_diagnostics_.availability = Protocol5SensorAvailability::Unavailable;
    return event;
  }
  sample.host_time_ns = mapped_ros_time_ns;
  have_last_published_ros_time_ = true;
  last_published_ros_time_ns_ = mapped_ros_time_ns;
  have_last_imu_stamp_ = true;
  last_imu_stamp_ = state.stamp_ms;
  have_last_valid_imu_time_ = true;
  last_valid_imu_time_ = received_at;
  imu_diagnostics_.availability = Protocol5SensorAvailability::Available;
  ++imu_diagnostics_.valid_frames;
  event.imu = sample;
  return event;
}

void Protocol5InertialBridge::tick(SteadyClock::time_point now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto stale_threshold =
    std::chrono::milliseconds(config_.stale_threshold_ms);
  if (imu_diagnostics_.availability == Protocol5SensorAvailability::Available &&
      have_last_valid_imu_time_ && now - last_valid_imu_time_ >= stale_threshold)
  {
    imu_diagnostics_.availability = Protocol5SensorAvailability::Stale;
    ++imu_diagnostics_.stale_events;
  }
}

Protocol5InertialSnapshot Protocol5InertialBridge::snapshot(
  SteadyClock::time_point now) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol5InertialSnapshot snapshot;
  const auto mapping_stale_threshold =
    std::chrono::milliseconds(config_.mapping_stale_threshold_ms);
  snapshot.clock_anchored = clock_mapper_.anchored() &&
    have_ros_steady_offset_ && !mapping_confirmation_required_ &&
    have_clock_anchor_time_ && now >= last_clock_anchor_time_ &&
    now - last_clock_anchor_time_ < mapping_stale_threshold;
  snapshot.boot_id = clock_mapper_.boot_id();
  snapshot.imu = imu_diagnostics_;
  snapshot.imu.last_valid_age_ms = valid_age_ms(
    have_last_valid_imu_time_, last_valid_imu_time_, now);
  snapshot.boot_resets = boot_resets_;
  snapshot.transport_resets = transport_resets_;
  snapshot.clock_anomalies = clock_anomalies_;
  return snapshot;
}

bool Protocol5InertialBridge::stamp_is_forward(
  uint32_t current, uint32_t previous) noexcept
{
  const uint32_t difference = current - previous;
  return difference != 0U && difference < (uint32_t{1} << 31U);
}

Protocol5ImuSample Protocol5InertialBridge::convert_imu(
  uint16_t boot_id, uint16_t sequence, const protocol5::ImuState &state)
{
  Protocol5ImuSample sample;
  sample.boot_id = boot_id;
  sample.sequence = sequence;
  sample.stamp_ms = state.stamp_ms;
  sample.roll_rad = static_cast<double>(state.roll) * kMilliScale;
  sample.pitch_rad = static_cast<double>(state.pitch) * kMilliScale;
  sample.yaw_rad = static_cast<double>(state.yaw) * kMilliScale;
  sample.angular_velocity_x_rad_s =
    static_cast<double>(state.gyro_x) * kMilliScale;
  sample.angular_velocity_y_rad_s =
    static_cast<double>(state.gyro_y) * kMilliScale;
  sample.angular_velocity_z_rad_s =
    static_cast<double>(state.gyro_z) * kMilliScale;
  sample.acceleration_x_m_s2 = static_cast<double>(state.accel_x) * kMilliScale;
  sample.acceleration_y_m_s2 = static_cast<double>(state.accel_y) * kMilliScale;
  sample.acceleration_z_m_s2 = static_cast<double>(state.accel_z) * kMilliScale;
  sample.temperature_c = temperature_celsius(state.temperature_cdeg);
  sample.status = state.status;
  sample.calib_state = state.calib_state;
  sample.acceleration_valid =
    (state.status & protocol5::kImuStatusAccelValid) != 0U;
  sample.angular_velocity_valid =
    (state.status & protocol5::kImuStatusGyroValid) != 0U;
  sample.tilt_valid =
    (state.status & protocol5::kImuStatusTiltValid) != 0U;
  sample.yaw_valid =
    (state.status & protocol5::kImuStatusYawValid) != 0U;
  sample.calibrated =
    state.calib_state == protocol5::ImuCalibrationState::Calibrated;
  sample.saturated =
    (state.status & protocol5::kImuStatusSaturated) != 0U;
  sample.sensor_fault =
    (state.status & protocol5::kImuStatusSensorFault) != 0U;
  if (static_cast<uint8_t>(state.calib_state) > static_cast<uint8_t>(protocol5::ImuCalibrationState::Calibrated) ||
      state.calib_state == protocol5::ImuCalibrationState::Calibrating) {
    sample.tilt_valid = false;
    sample.yaw_valid = false;
  }
  if (sample.tilt_valid &&
      (state.roll < kRollYawMinMrad || state.roll > kRollYawMaxMrad ||
       state.pitch < kPitchMinMrad || state.pitch > kPitchMaxMrad)) {
    sample.tilt_valid = false;
  }
  if (sample.yaw_valid &&
      (state.yaw < kRollYawMinMrad || state.yaw > kRollYawMaxMrad)) {
    sample.yaw_valid = false;
  }
  return sample;
}

void Protocol5InertialBridge::update_last_frame(
  Protocol5SensorDiagnostics &diagnostics,
  uint16_t sequence, uint32_t stamp_ms, uint8_t status,
  uint8_t calib_state, bool calibrated, bool saturated,
  const std::optional<double> &temperature_c)
{
  diagnostics.have_last_frame = true;
  diagnostics.last_sequence = sequence;
  diagnostics.last_stamp_ms = stamp_ms;
  diagnostics.last_status = status;
  diagnostics.last_calib_state = calib_state;
  diagnostics.last_calibrated = calibrated;
  diagnostics.last_saturated = saturated;
  diagnostics.last_temperature_available = temperature_c.has_value();
  diagnostics.last_temperature_c = temperature_c.value_or(0.0);
}

void Protocol5InertialBridge::clear_sample_state_locked(
  Protocol5SensorAvailability availability)
{
  have_last_imu_stamp_ = false;
  have_last_valid_imu_time_ = false;
  have_last_published_ros_time_ = false;
  last_published_ros_time_ns_ = 0;
  imu_diagnostics_.availability = availability;
}

int64_t Protocol5InertialBridge::valid_age_ms(
  bool have_valid_time, SteadyClock::time_point valid_time,
  SteadyClock::time_point now)
{
  if (!have_valid_time) {
    return -1;
  }
  return std::max<int64_t>(
    0,
    std::chrono::duration_cast<std::chrono::milliseconds>(
      now - valid_time).count());
}

}  // namespace washbot
