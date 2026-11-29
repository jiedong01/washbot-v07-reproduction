#pragma once

#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol5_inertial_bridge.hpp"
#include "washbot_base_driver/protocol_profile.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "washbot_msgs/msg/device_info.hpp"
#include "washbot_msgs/msg/system_state.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace washbot
{

inline constexpr char kDefaultDeviceInfoTopic[] = "/base/device_info";
inline constexpr char kDefaultSystemStateTopic[] = "/base/system_state";
inline constexpr char kDefaultModeCommandTopic[] = "/base/mode_command";
inline constexpr char kDefaultCameraCommandTopic[] = "/base/camera_command";
inline constexpr char kDefaultImuTopic[] = "/imu/data";
inline constexpr char kDefaultImuRawTopic[] = "/imu/data_raw";
inline constexpr char kDefaultImuFrame[] = "base_link";
inline constexpr int kDefaultImuStaleThresholdMs = 200;
inline constexpr std::size_t kImuCovarianceSize = 9U;

inline bool protocol5_interfaces_enabled(const ProtocolProfile &profile) noexcept
{
  return profile.kind == ProtocolProfileKind::AdvancedProtocol5;
}

inline std::vector<double> default_imu_covariance()
{
  // Unknown / unavailable until hardware calibration replaces these.
  std::vector<double> covariance(kImuCovarianceSize, 0.0);
  covariance[0] = -1.0;
  return covariance;
}

inline bool valid_imu_covariance(const std::vector<double> &covariance) noexcept
{
  return covariance.size() == kImuCovarianceSize &&
         std::all_of(
    covariance.begin(), covariance.end(),
    [](double value) {return std::isfinite(value);});
}

inline washbot_msgs::msg::DeviceInfo make_device_info_message(
  uint16_t frame_sequence, const protocol5::DeviceInfo &info)
{
  washbot_msgs::msg::DeviceInfo message;
  message.frame_seq = frame_sequence;
  message.protocol_profile_major = info.protocol_profile_major;
  message.protocol_profile_minor = info.protocol_profile_minor;
  message.firmware_major = info.firmware_major;
  message.firmware_minor = info.firmware_minor;
  message.firmware_patch = info.firmware_patch;
  message.hardware_revision = info.hardware_revision;
  message.capability_bits = info.capability_bits;
  message.build_id = info.build_id;
  return message;
}

inline washbot_msgs::msg::SystemState make_system_state_message(
  uint16_t frame_sequence, const protocol5::SystemState &state)
{
  washbot_msgs::msg::SystemState message;
  message.frame_seq = frame_sequence;
  message.boot_id = state.boot_id;
  message.session_id_echo = state.session_id_echo;
  message.stamp_ms = state.stamp_ms;
  message.mode = static_cast<uint8_t>(state.mode);
  message.state = static_cast<uint8_t>(state.state);
  message.camera_target = static_cast<uint8_t>(state.camera_target);
  message.camera_state = static_cast<uint8_t>(state.camera_state);
  message.fault_code = state.fault_code;
  return message;
}

inline void copy_covariance(
  const std::vector<double> &source, std::array<double, 9U> &destination)
{
  std::copy(source.begin(), source.end(), destination.begin());
}

inline void mark_covariance_unavailable(std::array<double, 9U> &covariance)
{
  covariance.fill(0.0);
  covariance[0] = -1.0;
}

inline double clamp_roll_rad(double roll) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  if (roll < -kPi) {
    return -kPi;
  }
  if (roll > kPi) {
    return kPi;
  }
  return roll;
}

inline double clamp_pitch_rad(double pitch) noexcept
{
  constexpr double kHalfPi = 1.57079632679489661923;
  if (pitch < -kHalfPi) {
    return -kHalfPi;
  }
  if (pitch > kHalfPi) {
    return kHalfPi;
  }
  return pitch;
}

inline double clamp_yaw_rad(double yaw) noexcept
{
  return clamp_roll_rad(yaw);
}

// Fixed-axis XYZ = intrinsic ZYX: q = Rz(yaw) * Ry(pitch) * Rx(roll)
inline void set_rpy_quaternion(
  double roll, double pitch, double yaw,
  geometry_msgs::msg::Quaternion &orientation)
{
  const double half_roll = clamp_roll_rad(roll) * 0.5;
  const double half_pitch = clamp_pitch_rad(pitch) * 0.5;
  const double half_yaw = clamp_yaw_rad(yaw) * 0.5;
  const double cr = std::cos(half_roll);
  const double sr = std::sin(half_roll);
  const double cp = std::cos(half_pitch);
  const double sp = std::sin(half_pitch);
  const double cy = std::cos(half_yaw);
  const double sy = std::sin(half_yaw);
  orientation.w = cr * cp * cy + sr * sp * sy;
  orientation.x = sr * cp * cy - cr * sp * sy;
  orientation.y = cr * sp * cy + sr * cp * sy;
  orientation.z = cr * cp * sy - sr * sp * cy;
}

inline void fill_protocol5_imu_rates(
  const Protocol5ImuSample &sample,
  const std::vector<double> &angular_velocity_covariance,
  const std::vector<double> &linear_acceleration_covariance,
  sensor_msgs::msg::Imu &message)
{
  if (sample.angular_velocity_valid) {
    message.angular_velocity.x = sample.angular_velocity_x_rad_s;
    message.angular_velocity.y = sample.angular_velocity_y_rad_s;
    message.angular_velocity.z = sample.angular_velocity_z_rad_s;
    copy_covariance(
      angular_velocity_covariance, message.angular_velocity_covariance);
  } else {
    mark_covariance_unavailable(message.angular_velocity_covariance);
  }
  if (sample.acceleration_valid) {
    message.linear_acceleration.x = sample.acceleration_x_m_s2;
    message.linear_acceleration.y = sample.acceleration_y_m_s2;
    message.linear_acceleration.z = sample.acceleration_z_m_s2;
    copy_covariance(
      linear_acceleration_covariance,
      message.linear_acceleration_covariance);
  } else {
    mark_covariance_unavailable(
      message.linear_acceleration_covariance);
  }
}

inline sensor_msgs::msg::Imu make_protocol5_imu_raw_message(
  const Protocol5ImuSample &sample,
  const builtin_interfaces::msg::Time &stamp, const std::string &frame_id,
  const std::vector<double> &angular_velocity_covariance,
  const std::vector<double> &linear_acceleration_covariance)
{
  sensor_msgs::msg::Imu message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  mark_covariance_unavailable(message.orientation_covariance);
  fill_protocol5_imu_rates(
    sample, angular_velocity_covariance, linear_acceleration_covariance,
    message);
  return message;
}

inline sensor_msgs::msg::Imu make_protocol5_imu_message(
  const Protocol5ImuSample &sample,
  const builtin_interfaces::msg::Time &stamp, const std::string &frame_id,
  const std::vector<double> &orientation_covariance,
  const std::vector<double> &angular_velocity_covariance,
  const std::vector<double> &linear_acceleration_covariance)
{
  sensor_msgs::msg::Imu message = make_protocol5_imu_raw_message(
    sample, stamp, frame_id, angular_velocity_covariance,
    linear_acceleration_covariance);
  if (sample.tilt_valid && sample.yaw_valid) {
    set_rpy_quaternion(
      sample.roll_rad, sample.pitch_rad, sample.yaw_rad, message.orientation);
    copy_covariance(
      orientation_covariance, message.orientation_covariance);
  } else {
    mark_covariance_unavailable(message.orientation_covariance);
  }
  return message;
}

class Protocol5CommandRequestStore
{
public:
  bool accept_mode(uint8_t value)
  {
    if (value > static_cast<uint8_t>(protocol5::RobotMode::AutoWork)) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_mode_ = static_cast<protocol5::RobotMode>(value);
    return true;
  }

  bool accept_camera_target(uint8_t value)
  {
    if (value != static_cast<uint8_t>(protocol5::CameraTarget::Level) &&
      value != static_cast<uint8_t>(protocol5::CameraTarget::Down))
    {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_camera_target_ = static_cast<protocol5::CameraTarget>(value);
    return true;
  }

  std::optional<protocol5::RobotMode> latest_mode() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_mode_;
  }

  std::optional<protocol5::CameraTarget> latest_camera_target() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_camera_target_;
  }

private:
  mutable std::mutex mutex_;
  std::optional<protocol5::RobotMode> latest_mode_;
  std::optional<protocol5::CameraTarget> latest_camera_target_;
};

}  // namespace washbot
