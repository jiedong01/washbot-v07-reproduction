#pragma once

#include "washbot_base_driver/lower_clock_mapper.hpp"
#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol5_runtime.hpp"

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

namespace washbot
{

struct Protocol5ImuSample
{
  uint16_t boot_id{0U};
  uint16_t sequence{0U};
  uint32_t stamp_ms{0U};
  int64_t host_time_ns{0};
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double yaw_rad{0.0};
  double angular_velocity_x_rad_s{0.0};
  double angular_velocity_y_rad_s{0.0};
  double angular_velocity_z_rad_s{0.0};
  double acceleration_x_m_s2{0.0};
  double acceleration_y_m_s2{0.0};
  double acceleration_z_m_s2{0.0};
  std::optional<double> temperature_c;
  uint8_t status{0U};
  protocol5::ImuCalibrationState calib_state{
    protocol5::ImuCalibrationState::Unknown};
  bool tilt_valid{false};
  bool yaw_valid{false};
  bool angular_velocity_valid{false};
  bool acceleration_valid{false};
  bool calibrated{false};
  bool saturated{false};
  bool sensor_fault{false};
};

struct Protocol5InertialEvent
{
  std::optional<Protocol5ImuSample> imu;
};

struct Protocol5SensorDiagnostics
{
  Protocol5SensorAvailability availability{
    Protocol5SensorAvailability::Unknown};
  uint64_t received_frames{0U};
  uint64_t valid_frames{0U};
  uint64_t invalid_frames{0U};
  uint64_t fault_frames{0U};
  uint64_t saturated_frames{0U};
  uint64_t stale_events{0U};
  uint64_t time_mapping_failures{0U};
  uint64_t out_of_order_frames{0U};
  bool have_last_frame{false};
  uint16_t last_sequence{0U};
  uint32_t last_stamp_ms{0U};
  uint8_t last_status{0U};
  uint8_t last_calib_state{0U};
  bool last_calibrated{false};
  bool last_saturated{false};
  bool last_temperature_available{false};
  double last_temperature_c{0.0};
  int64_t last_valid_age_ms{-1};
};

struct Protocol5InertialSnapshot
{
  bool clock_anchored{false};
  uint16_t boot_id{0U};
  Protocol5SensorDiagnostics imu;
  uint64_t boot_resets{0U};
  uint64_t transport_resets{0U};
  uint64_t clock_anomalies{0U};
};

class Protocol5InertialBridge
{
public:
  using SteadyClock = std::chrono::steady_clock;

  struct Config
  {
    int stale_threshold_ms{200};
    int mapping_stale_threshold_ms{300};
    int ros_clock_jump_tolerance_ms{100};
  };

  Protocol5InertialBridge();
  explicit Protocol5InertialBridge(Config config);

  void observe_clock_anchor(
    uint16_t boot_id, uint32_t stamp_ms, int64_t ros_time_ns,
    SteadyClock::time_point received_at);
  void reset_for_transport();

  Protocol5InertialEvent on_imu(
    uint16_t sequence, const protocol5::ImuState &state,
    SteadyClock::time_point received_at);

  void tick(SteadyClock::time_point now);
  Protocol5InertialSnapshot snapshot(SteadyClock::time_point now) const;

private:
  static bool stamp_is_forward(
    uint32_t current, uint32_t previous) noexcept;
  static Protocol5ImuSample convert_imu(
    uint16_t boot_id, uint16_t sequence, const protocol5::ImuState &state);
  static void update_last_frame(
    Protocol5SensorDiagnostics &diagnostics,
    uint16_t sequence, uint32_t stamp_ms, uint8_t status,
    uint8_t calib_state, bool calibrated, bool saturated,
    const std::optional<double> &temperature_c);
  static int64_t valid_age_ms(
    bool have_valid_time, SteadyClock::time_point valid_time,
    SteadyClock::time_point now);

  void clear_sample_state_locked(Protocol5SensorAvailability availability);

  Config config_;
  mutable std::mutex mutex_;
  LowerClockMapper clock_mapper_;
  Protocol5SensorDiagnostics imu_diagnostics_;
  bool have_clock_anchor_time_{false};
  SteadyClock::time_point last_clock_anchor_time_{};
  bool have_ros_steady_offset_{false};
  int64_t ros_minus_steady_ns_{0};
  bool mapping_confirmation_required_{false};
  bool have_last_published_ros_time_{false};
  int64_t last_published_ros_time_ns_{0};
  bool have_last_imu_stamp_{false};
  uint32_t last_imu_stamp_{0U};
  bool have_last_valid_imu_time_{false};
  SteadyClock::time_point last_valid_imu_time_{};
  uint64_t boot_resets_{0U};
  uint64_t transport_resets_{0U};
  uint64_t clock_anomalies_{0U};
};

}  // namespace washbot
