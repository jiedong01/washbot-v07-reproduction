#include "washbot_base_driver/protocol5_inertial_bridge.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>

namespace
{

using Clock = washbot::Protocol5InertialBridge::SteadyClock;

washbot::protocol5::ImuState valid_imu(uint32_t stamp_ms)
{
  washbot::protocol5::ImuState state;
  state.stamp_ms = stamp_ms;
  state.roll = 100;
  state.pitch = -50;
  state.yaw = 1571;
  state.gyro_x = -1000;
  state.gyro_y = 250;
  state.gyro_z = 2000;
  state.accel_x = -1000;
  state.accel_y = 250;
  state.accel_z = 9807;
  state.status =
    washbot::protocol5::kImuStatusAccelValid |
    washbot::protocol5::kImuStatusGyroValid |
    washbot::protocol5::kImuStatusTiltValid |
    washbot::protocol5::kImuStatusYawValid;
  state.calib_state = washbot::protocol5::ImuCalibrationState::Calibrated;
  state.temperature_cdeg = 2534;
  return state;
}

TEST(Protocol5InertialBridge, RequiresClockAnchorBeforePublishing)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  EXPECT_FALSE(bridge.on_imu(1U, valid_imu(100U), time).imu.has_value());
  const auto snapshot = bridge.snapshot(time);
  EXPECT_FALSE(snapshot.clock_anchored);
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Unavailable);
  EXPECT_EQ(snapshot.imu.time_mapping_failures, 1U);
}

TEST(Protocol5InertialBridge, ConvertsAllFieldsFromSingleImuState)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(7U, 1000U, 10000000000LL, time);
  const auto event = bridge.on_imu(10U, valid_imu(1010U), time);
  ASSERT_TRUE(event.imu.has_value());
  EXPECT_DOUBLE_EQ(event.imu->roll_rad, 0.1);
  EXPECT_DOUBLE_EQ(event.imu->pitch_rad, -0.05);
  EXPECT_DOUBLE_EQ(event.imu->yaw_rad, 1.571);
  EXPECT_DOUBLE_EQ(event.imu->angular_velocity_x_rad_s, -1.0);
  EXPECT_DOUBLE_EQ(event.imu->angular_velocity_y_rad_s, 0.25);
  EXPECT_DOUBLE_EQ(event.imu->angular_velocity_z_rad_s, 2.0);
  EXPECT_DOUBLE_EQ(event.imu->acceleration_x_m_s2, -1.0);
  EXPECT_DOUBLE_EQ(event.imu->acceleration_y_m_s2, 0.25);
  EXPECT_DOUBLE_EQ(event.imu->acceleration_z_m_s2, 9.807);
  EXPECT_TRUE(event.imu->tilt_valid);
  EXPECT_TRUE(event.imu->yaw_valid);
  EXPECT_TRUE(event.imu->angular_velocity_valid);
  EXPECT_TRUE(event.imu->acceleration_valid);
  EXPECT_TRUE(event.imu->calibrated);
  ASSERT_TRUE(event.imu->temperature_c.has_value());
  EXPECT_DOUBLE_EQ(event.imu->temperature_c.value(), 25.34);
  EXPECT_EQ(event.imu->host_time_ns, 10010000000LL);
}

TEST(Protocol5InertialBridge, PreservesIndependentFieldValidity)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 10U, 1000000000LL, time);

  auto gyro_only = valid_imu(11U);
  gyro_only.status = washbot::protocol5::kImuStatusGyroValid;
  const auto gyro_event = bridge.on_imu(1U, gyro_only, time);
  ASSERT_TRUE(gyro_event.imu.has_value());
  EXPECT_FALSE(gyro_event.imu->tilt_valid);
  EXPECT_FALSE(gyro_event.imu->yaw_valid);
  EXPECT_TRUE(gyro_event.imu->angular_velocity_valid);
  EXPECT_FALSE(gyro_event.imu->acceleration_valid);

  auto yaw_only = valid_imu(12U);
  yaw_only.status = washbot::protocol5::kImuStatusYawValid;
  const auto yaw_event = bridge.on_imu(2U, yaw_only, time);
  ASSERT_TRUE(yaw_event.imu.has_value());
  EXPECT_FALSE(yaw_event.imu->tilt_valid);
  EXPECT_TRUE(yaw_event.imu->yaw_valid);
  EXPECT_FALSE(yaw_event.imu->angular_velocity_valid);
  EXPECT_FALSE(yaw_event.imu->acceleration_valid);

  auto tilt_only = valid_imu(13U);
  tilt_only.status = washbot::protocol5::kImuStatusTiltValid;
  const auto tilt_event = bridge.on_imu(3U, tilt_only, time);
  ASSERT_TRUE(tilt_event.imu.has_value());
  EXPECT_TRUE(tilt_event.imu->tilt_valid);
  EXPECT_FALSE(tilt_event.imu->yaw_valid);

  auto unusable = valid_imu(14U);
  unusable.status = 0U;
  EXPECT_FALSE(bridge.on_imu(4U, unusable, time).imu.has_value());
  EXPECT_EQ(
    bridge.snapshot(time).imu.availability,
    washbot::Protocol5SensorAvailability::Unavailable);
}

TEST(Protocol5InertialBridge, PreservesFaultSaturationAndCalibrationSemantics)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  auto imu = valid_imu(101U);
  imu.status |= washbot::protocol5::kImuStatusSaturated;
  ASSERT_TRUE(bridge.on_imu(1U, imu, time).imu.has_value());
  auto snapshot = bridge.snapshot(time);
  EXPECT_EQ(snapshot.imu.saturated_frames, 1U);
  EXPECT_TRUE(snapshot.imu.last_calibrated);

  auto fault = valid_imu(102U);
  fault.status |= washbot::protocol5::kImuStatusSensorFault;
  EXPECT_FALSE(bridge.on_imu(2U, fault, time).imu.has_value());
  snapshot = bridge.snapshot(time);
  EXPECT_EQ(snapshot.imu.fault_frames, 1U);
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Fault);
}

TEST(Protocol5InertialBridge, HandlesUint32WrapAndRejectsBackwardSamples)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  constexpr uint32_t anchor = std::numeric_limits<uint32_t>::max() - 5U;
  bridge.observe_clock_anchor(5U, anchor, 1000000000LL, time);
  const auto wrapped = bridge.on_imu(1U, valid_imu(3U), time);
  ASSERT_TRUE(wrapped.imu.has_value());
  EXPECT_EQ(wrapped.imu->host_time_ns, 1009000000LL);
  EXPECT_FALSE(bridge.on_imu(
    2U, valid_imu(2U), time + std::chrono::milliseconds(10)).imu.has_value());
  EXPECT_EQ(bridge.snapshot(time).imu.out_of_order_frames, 1U);
}

TEST(Protocol5InertialBridge, BootChangeResetsSampleState)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  ASSERT_TRUE(bridge.on_imu(1U, valid_imu(101U), time).imu.has_value());
  bridge.observe_clock_anchor(
    2U, 1U, 2000000000LL, time + std::chrono::seconds(1));
  const auto snapshot = bridge.snapshot(time);
  EXPECT_EQ(snapshot.boot_resets, 1U);
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Unavailable);
  const auto event = bridge.on_imu(
    2U, valid_imu(2U), time + std::chrono::seconds(1));
  ASSERT_TRUE(event.imu.has_value());
  EXPECT_EQ(event.imu->boot_id, 2U);
}

TEST(Protocol5InertialBridge, StaleUsesLastUsableMeasurementOnly)
{
  washbot::Protocol5InertialBridge bridge;
  const auto start = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, start);
  ASSERT_TRUE(bridge.on_imu(1U, valid_imu(101U), start).imu.has_value());
  bridge.tick(start + std::chrono::milliseconds(200));
  EXPECT_EQ(
    bridge.snapshot(start + std::chrono::milliseconds(200)).imu.availability,
    washbot::Protocol5SensorAvailability::Stale);
  bridge.tick(start + std::chrono::milliseconds(201));
  auto snapshot = bridge.snapshot(start + std::chrono::milliseconds(201));
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Stale);
  EXPECT_EQ(snapshot.imu.stale_events, 1U);

  auto invalid = valid_imu(102U);
  invalid.status = 0U;
  EXPECT_FALSE(bridge.on_imu(
      2U, invalid, start + std::chrono::milliseconds(250)).imu.has_value());
  snapshot = bridge.snapshot(start + std::chrono::milliseconds(250));
  EXPECT_EQ(snapshot.imu.last_valid_age_ms, 250);
}

TEST(Protocol5InertialBridge, TransportResetDropsClockAndSampleState)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  ASSERT_TRUE(bridge.on_imu(1U, valid_imu(101U), time).imu.has_value());
  bridge.reset_for_transport();
  const auto snapshot = bridge.snapshot(time);
  EXPECT_FALSE(snapshot.clock_anchored);
  EXPECT_EQ(snapshot.transport_resets, 1U);
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Unavailable);
}

TEST(Protocol5InertialBridge, InvalidOrientationRangesPreserveRatesAndAccel)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  auto imu = valid_imu(101U);
  imu.roll = 3143;
  imu.pitch = 1572;
  imu.yaw = -3143;

  const auto event = bridge.on_imu(1U, imu, time);
  ASSERT_TRUE(event.imu.has_value());
  EXPECT_FALSE(event.imu->tilt_valid);
  EXPECT_FALSE(event.imu->yaw_valid);
  EXPECT_TRUE(event.imu->angular_velocity_valid);
  EXPECT_TRUE(event.imu->acceleration_valid);
}

TEST(Protocol5InertialBridge, CalibratingSuppressesOrientation)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  auto imu = valid_imu(101U);
  imu.calib_state = washbot::protocol5::ImuCalibrationState::Calibrating;
  const auto event = bridge.on_imu(1U, imu, time);
  ASSERT_TRUE(event.imu.has_value());
  EXPECT_FALSE(event.imu->tilt_valid);
  EXPECT_FALSE(event.imu->yaw_valid);
  EXPECT_TRUE(event.imu->angular_velocity_valid);
  EXPECT_TRUE(event.imu->acceleration_valid);
}

TEST(Protocol5InertialBridge, UnknownCalibrationStateIsUnavailable)
{
  washbot::Protocol5InertialBridge bridge;
  const auto time = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, time);
  auto imu = valid_imu(101U);
  imu.calib_state = static_cast<washbot::protocol5::ImuCalibrationState>(4U);
  EXPECT_FALSE(bridge.on_imu(1U, imu, time).imu.has_value());
  const auto snapshot = bridge.snapshot(time);
  EXPECT_EQ(snapshot.imu.last_calib_state, 4U);
  EXPECT_EQ(snapshot.imu.availability, washbot::Protocol5SensorAvailability::Unavailable);
}

TEST(Protocol5InertialBridge, StaleClockMappingSuppressesImu)
{
  washbot::Protocol5InertialBridge bridge;
  const auto start = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, start);

  EXPECT_FALSE(bridge.on_imu(
      1U, valid_imu(101U),
      start + std::chrono::milliseconds(300)).imu.has_value());
  const auto snapshot = bridge.snapshot(
    start + std::chrono::milliseconds(300));
  EXPECT_FALSE(snapshot.clock_anchored);
  EXPECT_EQ(
    snapshot.imu.availability,
    washbot::Protocol5SensorAvailability::Unavailable);
  EXPECT_EQ(snapshot.imu.time_mapping_failures, 1U);
}

TEST(Protocol5InertialBridge, RosClockJumpRequiresConfirmedNewMapping)
{
  washbot::Protocol5InertialBridge bridge;
  const auto start = Clock::time_point{};
  bridge.observe_clock_anchor(1U, 100U, 1000000000LL, start);
  ASSERT_TRUE(bridge.on_imu(1U, valid_imu(101U), start).imu.has_value());

  const auto changed = start + std::chrono::milliseconds(100);
  bridge.observe_clock_anchor(1U, 200U, 2000000000LL, changed);
  EXPECT_FALSE(bridge.on_imu(2U, valid_imu(201U), changed).imu.has_value());
  EXPECT_EQ(bridge.snapshot(changed).clock_anomalies, 1U);

  const auto confirmed = start + std::chrono::milliseconds(110);
  bridge.observe_clock_anchor(1U, 210U, 2010000000LL, confirmed);
  EXPECT_TRUE(bridge.on_imu(3U, valid_imu(211U), confirmed).imu.has_value());
}

}  // namespace
