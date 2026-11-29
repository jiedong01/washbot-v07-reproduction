#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/select.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "washbot_base_driver/lower_clock_mapper.hpp"
#include "washbot_base_driver/link_publish_order.hpp"
#include "washbot_base_driver/protocol4.hpp"
#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol5_bench_trace.hpp"
#include "washbot_base_driver/protocol5_source_freshness.hpp"
#include "washbot_base_driver/protocol5_command_echo_window.hpp"
#include "washbot_base_driver/protocol5_heading_gate.hpp"
#include "washbot_base_driver/protocol5_heading_pipeline.hpp"
#if defined(WASHBOT_ISOLATED_SIMULATOR)
#include "protocol5_isolated_fixture.hpp"
#endif
#include "washbot_base_driver/protocol5_heading_owner.hpp"
#include "washbot_base_driver/protocol6.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "washbot_base_driver/protocol5_hardware_profile.hpp"
#include "washbot_base_driver/protocol5_spray.hpp"
#include "washbot_msgs/msg/spray_command.hpp"
#include "washbot_msgs/msg/spray_state.hpp"
#include "washbot_base_driver/protocol5_inertial_bridge.hpp"
#include "washbot_base_driver/protocol5_mode_state.hpp"
#include "washbot_base_driver/protocol5_mode_causality.hpp"
#include "washbot_base_driver/protocol5_ros.hpp"
#include "washbot_base_driver/protocol5_runtime.hpp"
#include "washbot_base_driver/protocol42_odometry.hpp"
#include "washbot_base_driver/protocol44_control_mode.hpp"
#include "washbot_base_driver/protocol44_session.hpp"
#include "washbot_base_driver/maintenance_transaction.hpp"
#include "washbot_base_driver/protocol_profile.hpp"
#include "washbot_msgs/msg/absolute_heading_command.hpp"
#include "washbot_msgs/msg/absolute_heading_stop_receipt.hpp"
#include "washbot_msgs/msg/base_link_state.hpp"
#include "washbot_msgs/msg/base_maintenance_status.hpp"
#include "washbot_msgs/msg/base_state.hpp"
#include "washbot_msgs/msg/heading_state.hpp"
#include "washbot_msgs/msg/device_info.hpp"
#include "washbot_msgs/msg/system_state.hpp"
#include "washbot_msgs/msg/ultrasonic_state.hpp"
#include "washbot_msgs/srv/clear_base_fault.hpp"
#include "washbot_msgs/srv/get_base_parameter.hpp"
#include "washbot_msgs/srv/set_base_control_mode.hpp"
#include "washbot_msgs/srv/set_base_parameter.hpp"

using namespace std::chrono_literals;

namespace
{

using SteadyClock = std::chrono::steady_clock;
using washbot::protocol4::BaseState;
using washbot::protocol4::ControlMode;
using washbot::protocol4::Frame;
using washbot::protocol4::MessageType;
using washbot::protocol4::UltrasonicState;

class ScopeExit
{
public:
  explicit ScopeExit(std::function<void()> callback)
  : callback_(std::move(callback)) {}

  ~ScopeExit()
  {
    if (callback_) {
      callback_();
    }
  }

  ScopeExit(const ScopeExit &) = delete;
  ScopeExit &operator=(const ScopeExit &) = delete;

private:
  std::function<void()> callback_;
};

constexpr uint8_t kSafetyNormal = 0;
constexpr uint8_t kSafetySpeedLimited = 1;
constexpr uint8_t kSafetyObstacleStop = 2;
constexpr uint8_t kSafetyFaultStop = 4;
constexpr uint8_t kSafetyEstop = 5;
constexpr uint8_t kSafetyDisabled = 6;
constexpr uint16_t kInvalidUltrasonicDistance = 0xFFFFU;
constexpr uint8_t kAllUltrasonicSensors = 0x0FU;
constexpr uint32_t kReservedStatusMask = 0xFF800000U;
constexpr double kTwoPi = 6.28318530717958647692;

constexpr uint32_t bit(unsigned int index)
{
  return static_cast<uint32_t>(1U) << index;
}

constexpr uint32_t kStartupBlockingStatusMask =
  bit(1) |   // CMD_TIMEOUT
  bit(2) |   // COMM_HARD_TIMEOUT
  bit(3) |   // ESTOP_ACTIVE
  bit(6) |   // ULTRASONIC_FAULT
  bit(7) |   // LEFT_ENCODER_FAULT
  bit(8) |   // RIGHT_ENCODER_FAULT
  bit(9) |   // LEFT_DRIVER_FAULT
  bit(10) |  // RIGHT_DRIVER_FAULT
  bit(11) |  // OVERCURRENT
  bit(12) |  // UNDERVOLTAGE
  bit(13) |  // OVERTEMP
  bit(16) |  // ODOM_INVALID
  bit(20) |  // CONTROL_LOOP_OVERRUN
  bit(21) |  // ULTRASONIC_STALE
  bit(22);   // ULTRASONIC_CROSSTALK
constexpr uint32_t kStatusOdomInvalid = bit(16);
constexpr uint32_t kStatusUltrasonicLimited = bit(4);
constexpr uint32_t kStatusUltrasonicStop = bit(5);
constexpr uint32_t kStatusUltrasonicFault = bit(6);
constexpr uint32_t kStatusUltrasonicStale = bit(21);
constexpr uint32_t kStatusUltrasonicCrosstalk = bit(22);
constexpr uint32_t kBasicFaultStatusMask = washbot::kProtocol42BasicFaultMask;
constexpr uint32_t kP5BaseMotionBlockingStatusMask =
  (kStartupBlockingStatusMask | bit(23) | bit(26) | bit(27) | bit(28) | bit(29) | bit(30) | bit(31)) &
  ~(bit(2) | kStatusOdomInvalid | kStatusUltrasonicLimited |
  kStatusUltrasonicStop | kStatusUltrasonicFault |
  kStatusUltrasonicStale | kStatusUltrasonicCrosstalk);

bool protocol5_fault_code_known(uint16_t fault_code) noexcept
{
  switch (fault_code) {
    case 0x0000U:
    case 0x0101U:
    case 0x0102U:
    case 0x0201U:
    case 0x0202U:
    case 0x0203U:
    case 0x0204U:
    case 0x0205U:
    case 0x0301U:
    case 0x0302U:
    case 0x0401U:
    case 0x0501U:
    case 0x0502U:
    case 0x0503U:
    case 0x0601U:
    case 0x0602U:
    case 0x0701U:
    case 0x0702U:
      return true;
    default:
      return false;
  }
}

uint32_t protocol5_active_clear_fault_mask(uint32_t flags) noexcept
{
  return
    ((flags & bit(7)) ? (1U << 0U) : 0U) |
    ((flags & bit(8)) ? (1U << 1U) : 0U) |
    ((flags & bit(9)) ? (1U << 2U) : 0U) |
    ((flags & bit(10)) ? (1U << 3U) : 0U) |
    ((flags & bit(11)) ? (1U << 4U) : 0U) |
    ((flags & bit(12)) ? (1U << 5U) : 0U) |
    ((flags & bit(26)) ? (1U << 6U) : 0U) |
    ((flags & bit(13)) ? (1U << 7U) : 0U) |
    ((flags & bit(3)) ? (1U << 8U) : 0U) |
    ((flags & bit(28)) ? (1U << 9U) : 0U) |
    ((flags & bit(29)) ? (1U << 10U) : 0U);
}

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    SteadyClock::now().time_since_epoch()).count();
}

double seconds_since(int64_t timestamp_ns)
{
  if (timestamp_ns <= 0) {
    return std::numeric_limits<double>::infinity();
  }
  return static_cast<double>(steady_now_ns() - timestamp_ns) / 1.0e9;
}

void apply_protocol5_ultrasonic_limits(
  const UltrasonicState &state, double &velocity_x, double &velocity_z)
{
  const double scale = washbot::protocol5_ultrasonic_limit_scale(
    velocity_x, velocity_z, state.forward_limit_mm_s,
    state.reverse_limit_mm_s, state.rotation_limit_mrad_s);
  velocity_x *= scale;
  velocity_z *= scale;
}

bool baudrate_to_flag(int baudrate, speed_t &speed)
{
  switch (baudrate) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
#ifdef B460800
    case 460800: speed = B460800; return true;
#endif
#ifdef B921600
    case 921600: speed = B921600; return true;
#endif
#ifdef B1000000
    case 1000000: speed = B1000000; return true;
#endif
    default: return false;
  }
}

enum class IoResult
{
  Data,
  Timeout,
  Ignored,
  Error,
};

class SerialPort
{
public:
  ~SerialPort()
  {
    close_port();
  }

  bool open_port(const std::string &port, int baudrate)
  {
    close_port();
    speed_t speed {};
    if (!baudrate_to_flag(baudrate, speed)) {
      last_error_ = "unsupported baudrate: " + std::to_string(baudrate);
      return false;
    }

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      last_error_ = "open(" + port + ") failed: " + std::strerror(errno);
      return false;
    }

    termios tty {};
    if (tcgetattr(fd_, &tty) != 0) {
      last_error_ = "tcgetattr failed: " + std::string(std::strerror(errno));
      close_port();
      return false;
    }
    cfmakeraw(&tty);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    tty.c_cflag &= static_cast<tcflag_t>(~CSIZE);
    tty.c_cflag |= CS8;
    tty.c_cflag &= static_cast<tcflag_t>(~PARENB);
    tty.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
    tty.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      last_error_ = "tcsetattr failed: " + std::string(std::strerror(errno));
      close_port();
      return false;
    }
    tcflush(fd_, TCIOFLUSH);
    last_error_.clear();
    return true;
  }

  void close_port()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const noexcept
  {
    return fd_ >= 0;
  }

  const std::string &last_error() const noexcept
  {
    return last_error_;
  }

  bool write_all(const std::vector<uint8_t> &data, int timeout_ms)
  {
    if (fd_ < 0) {
      last_error_ = "serial port is closed";
      return false;
    }
    const auto deadline = SteadyClock::now() + std::chrono::milliseconds(timeout_ms);
    std::size_t sent = 0;
    while (sent < data.size()) {
      const auto remaining = deadline - SteadyClock::now();
      if (remaining <= SteadyClock::duration::zero()) {
        last_error_ = "serial write deadline exceeded";
        return false;
      }
      const auto remaining_us = std::chrono::duration_cast<std::chrono::microseconds>(remaining);
      timeval timeout {};
      timeout.tv_sec = static_cast<time_t>(remaining_us.count() / 1000000);
      timeout.tv_usec = static_cast<suseconds_t>(remaining_us.count() % 1000000);
      fd_set write_fds;
      FD_ZERO(&write_fds);
      FD_SET(fd_, &write_fds);
      const int selected = select(fd_ + 1, nullptr, &write_fds, nullptr, &timeout);
      if (selected < 0) {
        if (errno == EINTR) {
          continue;
        }
        last_error_ = "serial write select failed: " + std::string(std::strerror(errno));
        return false;
      }
      if (selected == 0) {
        continue;
      }
      const ssize_t written = ::write(fd_, data.data() + sent, data.size() - sent);
      if (written > 0) {
        sent += static_cast<std::size_t>(written);
        continue;
      }
      if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        continue;
      }
      last_error_ = "serial write failed: " + std::string(std::strerror(errno));
      return false;
    }
    return true;
  }

  IoResult read_some(std::vector<uint8_t> &data, int timeout_ms)
  {
    data.clear();
    if (fd_ < 0) {
      last_error_ = "serial port is closed";
      return IoResult::Error;
    }
    timeval timeout {};
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(fd_, &read_fds);
    const int selected = select(fd_ + 1, &read_fds, nullptr, nullptr, &timeout);
    if (selected < 0) {
      if (errno == EINTR) {
        return IoResult::Timeout;
      }
      last_error_ = "serial read select failed: " + std::string(std::strerror(errno));
      return IoResult::Error;
    }
    if (selected == 0) {
      return IoResult::Timeout;
    }
    std::array<uint8_t, 256> buffer {};
    const ssize_t count = ::read(fd_, buffer.data(), buffer.size());
    if (count > 0) {
      data.assign(buffer.begin(), buffer.begin() + count);
      return IoResult::Data;
    }
    if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return IoResult::Timeout;
    }
    last_error_ = "serial read failed: " + std::string(std::strerror(errno));
    return IoResult::Error;
  }

private:
  int fd_{-1};
  std::string last_error_;
};

class UdpPort
{
public:
  ~UdpPort()
  {
    close_port();
  }

  bool open_port(
    const std::string &local_ip, int local_port, const std::string &remote_ip,
    int remote_port, bool verify_ip, bool verify_port)
  {
    close_port();
    if (remote_port <= 0 || remote_port > 65535 ||
        local_port <= 0 || local_port > 65535)
    {
      last_error_ = "UDP port must be in [1, 65535]";
      return false;
    }
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      last_error_ = "socket failed: " + std::string(std::strerror(errno));
      return false;
    }
    const int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = fcntl(fd_, F_GETFL, 0);
    if (flags >= 0) {
      fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    }

    sockaddr_in local_addr {};
    local_addr.sin_family = AF_INET;
    if (local_ip == "0.0.0.0") {
      local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, local_ip.c_str(), &local_addr.sin_addr) != 1) {
      last_error_ = "invalid local IPv4 address: " + local_ip;
      close_port();
      return false;
    }
    local_addr.sin_port = htons(static_cast<uint16_t>(local_port));
    if (::bind(fd_, reinterpret_cast<sockaddr *>(&local_addr), sizeof(local_addr)) < 0) {
      last_error_ = "bind failed: " + std::string(std::strerror(errno));
      close_port();
      return false;
    }

    remote_addr_ = {};
    remote_addr_.sin_family = AF_INET;
    remote_addr_.sin_port = htons(static_cast<uint16_t>(remote_port));
    if (::inet_pton(AF_INET, remote_ip.c_str(), &remote_addr_.sin_addr) != 1) {
      last_error_ = "invalid remote IPv4 address: " + remote_ip;
      close_port();
      return false;
    }
    verify_ip_ = verify_ip;
    verify_port_ = verify_port;
    last_error_.clear();
    return true;
  }

  void close_port()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const noexcept
  {
    return fd_ >= 0;
  }

  const std::string &last_error() const noexcept
  {
    return last_error_;
  }

  bool write_frame(const std::vector<uint8_t> &data)
  {
    if (fd_ < 0) {
      last_error_ = "UDP socket is closed";
      return false;
    }
    const ssize_t written = ::sendto(
      fd_, data.data(), data.size(), 0,
      reinterpret_cast<const sockaddr *>(&remote_addr_), sizeof(remote_addr_));
    if (written != static_cast<ssize_t>(data.size())) {
      last_error_ = "sendto failed: " + std::string(std::strerror(errno));
      return false;
    }
    return true;
  }

  IoResult read_packet(std::vector<uint8_t> &packet, int timeout_ms)
  {
    packet.clear();
    if (fd_ < 0) {
      last_error_ = "UDP socket is closed";
      return IoResult::Error;
    }
    timeval timeout {};
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(fd_, &read_fds);
    const int selected = select(fd_ + 1, &read_fds, nullptr, nullptr, &timeout);
    if (selected < 0) {
      if (errno == EINTR) {
        return IoResult::Timeout;
      }
      last_error_ = "UDP select failed: " + std::string(std::strerror(errno));
      return IoResult::Error;
    }
    if (selected == 0) {
      return IoResult::Timeout;
    }

    std::array<uint8_t, 2048> buffer {};
    sockaddr_in source {};
    socklen_t source_size = sizeof(source);
    const ssize_t count = ::recvfrom(
      fd_, buffer.data(), buffer.size(), 0,
      reinterpret_cast<sockaddr *>(&source), &source_size);
    if (count < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        return IoResult::Timeout;
      }
      last_error_ = "recvfrom failed: " + std::string(std::strerror(errno));
      return IoResult::Error;
    }
    if (!washbot::udp_peer_matches(
        remote_addr_.sin_addr.s_addr, remote_addr_.sin_port,
        source.sin_addr.s_addr, source.sin_port,
        verify_ip_, verify_port_))
    {
      return IoResult::Ignored;
    }
    packet.assign(buffer.begin(), buffer.begin() + count);
    return IoResult::Data;
  }

private:
  int fd_{-1};
  sockaddr_in remote_addr_ {};
  bool verify_ip_{true};
  bool verify_port_{false};
  std::string last_error_;
};

class RosLowerClockMapper
{
public:
  void reset(uint16_t boot_id, uint32_t stamp_ms, const rclcpp::Time &arrival)
  {
    mapper_.reset(boot_id, stamp_ms, arrival.nanoseconds());
    clock_type_ = arrival.get_clock_type();
  }

  rclcpp::Time map(
    uint16_t boot_id, uint32_t stamp_ms, const rclcpp::Time &arrival)
  {
    if (!mapper_.anchored() || boot_id != mapper_.boot_id()) {
      reset(boot_id, stamp_ms, arrival);
    }
    return rclcpp::Time(
      mapper_.map(boot_id, stamp_ms).value(), clock_type_);
  }

  rclcpp::Time map_without_boot(uint32_t stamp_ms, const rclcpp::Time &arrival)
  {
    if (!mapper_.anchored()) {
      return arrival;
    }
    return rclcpp::Time(
      mapper_.map_without_boot(stamp_ms).value(), clock_type_);
  }

private:
  washbot::LowerClockMapper mapper_;
  rcl_clock_type_t clock_type_{RCL_SYSTEM_TIME};
};

double approach(double current, double target, double maximum_change)
{
  if (target > current) {
    return std::min(target, current + maximum_change);
  }
  return std::max(target, current - maximum_change);
}

int16_t to_scaled_i16(double value, double scale)
{
  const double scaled = std::round(value * scale);
  return static_cast<int16_t>(std::clamp(scaled, -32768.0, 32767.0));
}

uint16_t generate_session_id()
{
  std::random_device random;
  const uint64_t time_value = static_cast<uint64_t>(steady_now_ns());
  const uint32_t mixed = random() ^ static_cast<uint32_t>(time_value) ^
    static_cast<uint32_t>(time_value >> 32U) ^ static_cast<uint32_t>(::getpid());
  const uint16_t result = static_cast<uint16_t>(mixed & 0xFFFFU);
  return result == 0U ? 1U : result;
}

diagnostic_msgs::msg::KeyValue key_value(
  const std::string &key, const std::string &value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  return item;
}

std::string hexadecimal(uint32_t value)
{
  std::ostringstream stream;
  stream << "0x" << std::hex << std::uppercase << value;
  return stream.str();
}

std::string hex_bytes(const std::vector<uint8_t> &bytes)
{
  std::ostringstream stream;
  stream << std::hex << std::uppercase << std::setfill('0');
  for (std::size_t index = 0; index < bytes.size(); ++index) {
    if (index != 0U) {
      stream << ' ';
    }
    stream << std::setw(2) << static_cast<unsigned int>(bytes[index]);
  }
  return stream.str();
}

uint8_t availability_message_value(
  washbot::Protocol5SensorAvailability availability)
{
  using Availability = washbot::Protocol5SensorAvailability;
  using Message = washbot_msgs::msg::BaseLinkState;
  switch (availability) {
    case Availability::Available:
      return Message::AVAILABILITY_AVAILABLE;
    case Availability::Stale:
      return Message::AVAILABILITY_STALE;
    case Availability::Fault:
      return Message::AVAILABILITY_FAULT;
    case Availability::Unavailable:
      return Message::AVAILABILITY_UNAVAILABLE;
    case Availability::Unknown:
      return Message::AVAILABILITY_UNKNOWN;
  }
  return Message::AVAILABILITY_UNKNOWN;
}

const char *availability_name(
  washbot::Protocol5SensorAvailability availability) noexcept
{
  using Availability = washbot::Protocol5SensorAvailability;
  switch (availability) {
    case Availability::Unknown:
      return "unknown";
    case Availability::Available:
      return "available";
    case Availability::Stale:
      return "stale";
    case Availability::Fault:
      return "fault";
    case Availability::Unavailable:
      return "unavailable";
  }
  return "unknown";
}

class BaseDriverNode : public rclcpp::Node
{
public:
  BaseDriverNode()
  : Node("base_driver_node")
  {
    declare_and_validate_parameters();
#if defined(WASHBOT_ISOLATED_SIMULATOR)
    if (profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol5 || p6_ ||
        !washbot::protocol5::isolated_test::allowed(
          this->get_namespace(), transport_, local_ip_, local_port_, mcu_ip_, mcu_port_,
          verify_mcu_ip_, verify_mcu_port_))
    {
      throw std::invalid_argument("isolated simulator requires loopback UDP, isolated DDS and test namespace");
    }
    RCLCPP_WARN(this->get_logger(), "ISOLATED SIMULATOR: synthetic safety evidence only");
#endif
    odometry_validator_ =
      std::make_unique<washbot::Protocol42OdometryValidator>(
      odometry_validator_config_);

    const int configured_session = this->get_parameter("session_id").as_int();
    session_id_ = configured_session == 0 ?
      generate_session_id() : static_cast<uint16_t>(configured_session);
    if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44) {
      washbot::Protocol44SessionConfig session_config;
      session_config.healthy_base_frames_required = startup_healthy_frames_;
      session_config.healthy_ultrasonic_frames_required = ultrasonic_valid_frames_;
      session_config.stopped_frames_required = stopped_confirm_frames_;
      session_config.stopped_linear_threshold_mm_s = static_cast<int16_t>(
        std::lround(stopped_linear_threshold_ * 1000.0));
      session_config.stopped_angular_threshold_mrad_s = static_cast<int16_t>(
        std::lround(stopped_angular_threshold_ * 1000.0));
      protocol44_session_ =
        std::make_unique<washbot::Protocol44SessionController>(
        session_config, session_id_.load());
      protocol44_control_mode_ =
        std::make_unique<washbot::Protocol44ControlModeController>();
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5)
    {
      washbot::Protocol5RuntimeConfig runtime_config;
      runtime_config.ultrasonic_motion_gate = manual_ultrasonic_gate_;
      runtime_config.healthy_base_frames_required = startup_healthy_frames_;
      runtime_config.stopped_frames_required = stopped_confirm_frames_;
      runtime_config.stopped_linear_threshold_mm_s = static_cast<int16_t>(
        std::lround(stopped_linear_threshold_ * 1000.0));
      runtime_config.stopped_angular_threshold_mrad_s = static_cast<int16_t>(
        std::lround(stopped_angular_threshold_ * 1000.0));
      protocol5_runtime_ =
        std::make_unique<washbot::Protocol5RuntimeController>(
        runtime_config, session_id_.load());
      washbot::Protocol5ModeStateConfig mode_state_config;
      mode_state_config.resend_interval =
        std::chrono::milliseconds(mode_command_resend_ms_);
      protocol5_mode_state_ =
        std::make_unique<washbot::Protocol5ModeState>(mode_state_config);
      washbot::Protocol5InertialBridge::Config inertial_config;
      inertial_config.stale_threshold_ms = imu_stale_threshold_ms_;
      protocol5_inertial_bridge_ =
        std::make_unique<washbot::Protocol5InertialBridge>(inertial_config);
    }
    if (p6_) {
      p6_status_pub_ = create_publisher<std_msgs::msg::String>("/base/p6_status",10);
      p6_heading_pub_=create_publisher<washbot_msgs::msg::HeadingState>("/base/p6_heading_state",10);
      p6_zero_srv_ = create_service<std_srvs::srv::Trigger>("/base/p6_set_home_zero",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(p6_mutex_);
          const auto runtime=protocol5_runtime_->snapshot();
          if(p6_zero_valid_ || p6_zero_pending_) {
            response->success=true;response->message="HOME zero already bound/requested; unchanged epoch";return;
          }
          if(p6_home_bound_) {
            response->success=false;response->message="HOME zero lost: restart session and authorize a new round";return;
          }
          if(!protocol5_device_info_admitted() || !runtime.communication_ready ||
             p6_stopped_frames_<3 || seconds_since(p6_echo_ns_)>.2) {
            response->success=false;response->message="P6 identity/fresh stopped feedback required";return;
          }
          p6_epoch_=uint32_t(steady_now_ns() & 0xFFFFFFFFU);if(!p6_epoch_)p6_epoch_=1;
          p6_zero_valid_=false;p6_zero_pending_=true;p6_home_bound_=true;
          response->success=true;response->message="Zero requested; wait matching boot/session/epoch echo";
        });
    }
    tx_sequences_.reset_all(static_cast<uint16_t>(
      this->get_parameter("initial_tx_seq").as_int()));
    washbot::MaintenanceManagerConfig maintenance_config;
    maintenance_config.response_timeout =
      std::chrono::milliseconds(maintenance_response_timeout_ms_);
    maintenance_config.retry_backoff =
      std::chrono::milliseconds(maintenance_retry_backoff_ms_);
    maintenance_config.max_attempts =
      static_cast<uint8_t>(maintenance_max_attempts_);
    maintenance_config.initial_transaction_id =
      static_cast<uint16_t>(maintenance_initial_transaction_id_);
    maintenance_config.protocol5 =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5;
    maintenance_config.protocol5_session_id = session_id_.load();
    maintenance_manager_ =
      std::make_unique<washbot::MaintenanceTransactionManager>(maintenance_config);

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 20);
    base_state_pub_ =
      this->create_publisher<washbot_msgs::msg::BaseState>(base_state_topic_, 20);
    safety_state_pub_ =
      this->create_publisher<std_msgs::msg::UInt8>(safety_state_topic_, 20);
    ultrasonic_state_pub_ =
      this->create_publisher<washbot_msgs::msg::UltrasonicState>(
      ultrasonic_state_topic_, 20);
    diagnostics_pub_ =
      this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic_, 10);
    maintenance_status_pub_ =
      this->create_publisher<washbot_msgs::msg::BaseMaintenanceStatus>(
      maintenance_status_topic_, 10);
    base_link_state_pub_ =
      this->create_publisher<washbot_msgs::msg::BaseLinkState>(
      base_link_state_topic_, 10);
    if (washbot::protocol5_interfaces_enabled(profile_)) {
      washbot::protocol5::SprayConfig spray_config;
      spray_config.enabled = declare_parameter<bool>("spray_enabled", false);
      if (hardware_profile_ == "motion_only" && spray_config.enabled) {
        throw std::invalid_argument("motion_only does not support spray_enabled");
      }
      spray_config.height_min = declare_parameter<int>("spray_height_min_mm", -1);
      spray_config.height_max = declare_parameter<int>("spray_height_max_mm", -1);
      spray_config.pitch_min = declare_parameter<int>("spray_pitch_min_mrad", -1);
      spray_config.pitch_max = declare_parameter<int>("spray_pitch_max_mrad", -1);
      spray_config.stopped_linear = declare_parameter<int>("spray_stopped_linear_mm_s", -1);
      spray_config.stopped_angular = declare_parameter<int>("spray_stopped_angular_mrad_s", -1);
      spray_config.stopped_samples = declare_parameter<int>("spray_stopped_samples", -1);
      spray_config_ = spray_config;
      if (hardware_profile_ != "motion_only") {
        spray_controller_ = std::make_unique<washbot::protocol5::SprayController>(spray_config);
        spray_state_pub_ = create_publisher<washbot_msgs::msg::SprayState>("/spray/state", 20);
        spray_command_sub_ = create_subscription<washbot_msgs::msg::SprayCommand>(
          "/spray/cmd", rclcpp::QoS(1),
          [this](washbot_msgs::msg::SprayCommand::SharedPtr message) {
            spray_command_callback(*message);
          });
      }
      device_info_pub_ =
        this->create_publisher<washbot_msgs::msg::DeviceInfo>(device_info_topic_, 20);
      system_state_pub_ =
        this->create_publisher<washbot_msgs::msg::SystemState>(system_state_topic_, 20);
      imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS());
      imu_raw_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
        imu_raw_topic_, rclcpp::SensorDataQoS());
      mode_command_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        mode_command_topic_, 20,
        std::bind(&BaseDriverNode::mode_command_callback, this, std::placeholders::_1));
      camera_command_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        camera_command_topic_, 20,
        std::bind(&BaseDriverNode::camera_command_callback, this, std::placeholders::_1));
      communication_rearm_ack_sub_ =
        this->create_subscription<std_msgs::msg::UInt64>(
        communication_rearm_ack_topic_, 10,
        std::bind(
          &BaseDriverNode::communication_rearm_ack_callback,
          this, std::placeholders::_1));
    }
    for (std::size_t index = 0; index < range_pubs_.size(); ++index) {
      range_pubs_[index] = this->create_publisher<sensor_msgs::msg::Range>(
        washbot::protocol4::kUltrasonicTopicNames[index], 10);
    }
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic_, 20,
      std::bind(&BaseDriverNode::cmd_callback, this, std::placeholders::_1));
    if (protocol5_runtime_ && !p6_) {
      heading_stop_receipt_pub_ =
        this->create_publisher<washbot_msgs::msg::AbsoluteHeadingStopReceipt>(
          "/base/heading_stop_receipt", 20);
      heading_command_sub_ =
        this->create_subscription<washbot_msgs::msg::AbsoluteHeadingCommand>(
          "/base/heading_command", 20,
          std::bind(&BaseDriverNode::heading_command_callback, this,
            std::placeholders::_1, std::placeholders::_2));
    }

    maintenance_callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    set_parameter_service_ = this->create_service<
      washbot_msgs::srv::SetBaseParameter>(
      set_parameter_service_name_,
      std::bind(
        &BaseDriverNode::set_parameter_callback, this,
        std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, maintenance_callback_group_);
    get_parameter_service_ = this->create_service<
      washbot_msgs::srv::GetBaseParameter>(
      get_parameter_service_name_,
      std::bind(
        &BaseDriverNode::get_parameter_callback, this,
        std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, maintenance_callback_group_);
    clear_fault_service_ = this->create_service<
      washbot_msgs::srv::ClearBaseFault>(
      clear_fault_service_name_,
      std::bind(
        &BaseDriverNode::clear_fault_callback, this,
        std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, maintenance_callback_group_);
    control_mode_callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    set_control_mode_service_ = this->create_service<
      washbot_msgs::srv::SetBaseControlMode>(
      set_control_mode_service_name_,
      std::bind(
        &BaseDriverNode::set_control_mode_callback, this,
        std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, control_mode_callback_group_);

    const auto send_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / command_send_rate_hz_));
    send_timer_ = this->create_wall_timer(
      send_period, std::bind(&BaseDriverNode::send_timer_callback, this));
    diagnostics_timer_ = this->create_wall_timer(
      1s, std::bind(&BaseDriverNode::diagnostics_timer_callback, this));

    last_send_time_ = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(transport_mutex_);
      next_reconnect_time_ = SteadyClock::now();
      ensure_transport_open_locked();
    }
    if (protocol5_runtime_ && protocol5_mode_state_) {
      synchronize_protocol5_mode_state(protocol5_runtime_->snapshot());
    }

    running_.store(true);
    read_thread_ = std::thread(&BaseDriverNode::read_loop, this);

    RCLCPP_INFO(
      this->get_logger(),
      "Selected chassis protocol: %s; transport=%s session_id=%u send=%.1fHz valid_ms=%d",
      profile_.version, transport_.c_str(),
      static_cast<unsigned int>(session_id_.load()),
      command_send_rate_hz_, valid_ms_);
  }

  ~BaseDriverNode() override
  {
    try {
      send_control_frame(ControlMode::QuickStop, 0.0, 0.0, true);
    } catch (const std::exception &error) {
      RCLCPP_ERROR(this->get_logger(), "Unable to send shutdown QUICK_STOP: %s", error.what());
    }
    running_.store(false);
    if (read_thread_.joinable()) {
      read_thread_.join();
    }
    std::lock_guard<std::mutex> lock(transport_mutex_);
    serial_.close_port();
    udp_.close_port();
    transport_connected_.store(false);
  }

private:
  static constexpr bool heading_safety_evidence_available() noexcept
  {
#if defined(WASHBOT_ISOLATED_SIMULATOR)
    return true;  // Numerical evidence belongs only to the isolated synthetic fixture.
#else
    // Current fixed firmware does not certify ultrasonic measurement freshness,
    // bounded late replies or a measured combined-motion braking envelope.
    return false;
#endif
  }

  void declare_and_validate_parameters()
  {
    protocol_version_ =
      this->declare_parameter<std::string>("protocol_version", "4.2");
    profile_ = washbot::protocol_profile_from_version(protocol_version_);
    p6_ = protocol_version_ == "6.0";
    transport_ = this->declare_parameter<std::string>(
      "transport", profile_.requires_udp ? "udp" : "serial");
    serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    local_ip_ = this->declare_parameter<std::string>(
      "local_ip", profile_.requires_udp ? "192.168.10.2" : "0.0.0.0");
    mcu_ip_ = this->declare_parameter<std::string>("mcu_ip", "192.168.10.5");
    mcu_port_ = this->declare_parameter<int>("mcu_port", 20001);
    local_port_ = this->declare_parameter<int>("local_port", 20001);
    verify_udp_peer_ = this->declare_parameter<bool>("verify_udp_peer", false);
    verify_mcu_ip_ = this->declare_parameter<bool>(
      "verify_mcu_ip",
      profile_.kind == washbot::ProtocolProfileKind::BasicProtocol42 ||
      profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 ||
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 ||
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5);
    verify_mcu_port_ = this->declare_parameter<bool>(
      "verify_mcu_port",
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5);
    if (verify_udp_peer_) {
      verify_mcu_ip_ = true;
      verify_mcu_port_ = true;
      RCLCPP_WARN(
        this->get_logger(),
        "verify_udp_peer is deprecated; it enables both verify_mcu_ip and "
        "verify_mcu_port. Configure the two checks independently.");
    }
    if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
      transport_ == "udp")
    {
      verify_mcu_ip_ = true;
      verify_mcu_port_ = true;
    }

    cmd_topic_ = this->declare_parameter<std::string>("cmd_topic", "/cmd_vel");
    protocol44_base_acceptance_authorized_ = this->declare_parameter<bool>(
      "protocol44_base_acceptance_authorized", false);
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/wheel/odom");
    base_state_topic_ =
      this->declare_parameter<std::string>("base_state_topic", "/base/state");
    safety_state_topic_ =
      this->declare_parameter<std::string>("safety_state_topic", "/base/safety_state");
    ultrasonic_state_topic_ = this->declare_parameter<std::string>(
      "ultrasonic_state_topic", "/base/ultrasonic_state");
    diagnostics_topic_ =
      this->declare_parameter<std::string>("diagnostics_topic", "/diagnostics");
    maintenance_status_topic_ = this->declare_parameter<std::string>(
      "maintenance_status_topic", "/base/maintenance_status");
    base_link_state_topic_ = this->declare_parameter<std::string>(
      "base_link_state_topic", "/base/link_state");
    if (washbot::protocol5_interfaces_enabled(profile_)) {
      device_info_topic_ = this->declare_parameter<std::string>(
        "device_info_topic", washbot::kDefaultDeviceInfoTopic);
      system_state_topic_ = this->declare_parameter<std::string>(
        "system_state_topic", washbot::kDefaultSystemStateTopic);
      mode_command_topic_ = this->declare_parameter<std::string>(
        "mode_command_topic", washbot::kDefaultModeCommandTopic);
      camera_command_topic_ = this->declare_parameter<std::string>(
        "camera_command_topic", washbot::kDefaultCameraCommandTopic);
      communication_rearm_ack_topic_ =
        this->declare_parameter<std::string>(
        "communication_rearm_ack_topic",
        "/base/communication_rearm_ack");
      imu_topic_ = this->declare_parameter<std::string>(
        "imu_topic", washbot::kDefaultImuTopic);
      imu_raw_topic_ = this->declare_parameter<std::string>(
        "imu_raw_topic", washbot::kDefaultImuRawTopic);
      imu_frame_ = this->declare_parameter<std::string>(
        "imu_frame", washbot::kDefaultImuFrame);
      imu_orientation_covariance_ = this->declare_parameter<std::vector<double>>(
        "imu_orientation_covariance", washbot::default_imu_covariance());
      imu_angular_velocity_covariance_ = this->declare_parameter<std::vector<double>>(
        "imu_angular_velocity_covariance", washbot::default_imu_covariance());
      imu_linear_acceleration_covariance_ = this->declare_parameter<std::vector<double>>(
        "imu_linear_acceleration_covariance", washbot::default_imu_covariance());
      imu_stale_threshold_ms_ = this->declare_parameter<int>(
        "imu_stale_threshold_ms", washbot::kDefaultImuStaleThresholdMs);
      device_info_timeout_ms_ = this->declare_parameter<int>(
        "device_info_timeout_ms", 3000);
      hardware_profile_ = this->declare_parameter<std::string>(
        "hardware_profile", "full_product");
      const int64_t required_capability_mask = this->declare_parameter<int64_t>(
        "device_info_required_capability_mask",
        static_cast<int64_t>(washbot::protocol5::hardware_profile_mask(hardware_profile_)));
      device_info_required_firmware_major_ = this->declare_parameter<int>(
        "device_info_required_firmware_major", 0);
      device_info_required_firmware_minor_ = this->declare_parameter<int>(
        "device_info_required_firmware_minor", 0);
      device_info_required_firmware_patch_ = this->declare_parameter<int>(
        "device_info_required_firmware_patch", 1);
      const int64_t required_hardware_revision = this->declare_parameter<int64_t>(
        "device_info_required_hardware_revision", 0);
      device_info_required_capability_mask_ =
        washbot::protocol5::validate_hardware_profile(hardware_profile_, required_capability_mask);
      // P5 5.0 devices may use the same wire slot for different semantics.
      // Only explicit absolute-heading capability admits the new P5 motion path.
      if (!p6_) {
        device_info_required_capability_mask_ |=
          washbot::protocol5::kCapabilityAbsoluteHeading;
      }
      RCLCPP_WARN(
        this->get_logger(), "P5 hardware_profile=%s required_capabilities=0x%02X%s",
        hardware_profile_.c_str(), device_info_required_capability_mask_,
        hardware_profile_ == "motion_only" ?
        " DEVELOPMENT: Camera/Spray/AUTO_WORK unavailable" : "");
      if (device_info_required_firmware_major_ < 0 ||
        device_info_required_firmware_major_ > 255 ||
        device_info_required_firmware_minor_ < 0 ||
        device_info_required_firmware_minor_ > 255 ||
        device_info_required_firmware_patch_ < 0 ||
        device_info_required_firmware_patch_ > 255)
      {
        throw std::invalid_argument(
                "Protocol 5 required firmware fields must fit uint8");
      }
      if (required_hardware_revision < 0 ||
        required_hardware_revision > static_cast<int64_t>(std::numeric_limits<uint16_t>::max()))
      {
        throw std::invalid_argument(
                "Protocol 5 required hardware revision must fit uint16");
      }
      device_info_required_hardware_revision_ =
        static_cast<uint16_t>(required_hardware_revision);
      system_state_timeout_ms_ = this->declare_parameter<int>(
        "system_state_timeout_ms", 300);
      if (system_state_timeout_ms_ != 300) {
        throw std::invalid_argument(
                "Protocol 5 SYSTEM_STATE timeout must be exactly 300 ms");
      }
      mode_command_resend_ms_ = this->declare_parameter<int>(
        "mode_command_resend_ms", 1000);
    }
    set_parameter_service_name_ = this->declare_parameter<std::string>(
      "set_parameter_service", "/base/set_parameter");
    get_parameter_service_name_ = this->declare_parameter<std::string>(
      "get_parameter_service", "/base/get_parameter");
    clear_fault_service_name_ = this->declare_parameter<std::string>(
      "clear_fault_service", "/base/clear_fault");
    set_control_mode_service_name_ = this->declare_parameter<std::string>(
      "set_control_mode_service", "/base/set_control_mode");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = this->declare_parameter<bool>("publish_tf", false);

    const double configured_command_send_rate_hz =
      this->declare_parameter<double>("command_send_rate", 0.0);
    const double legacy_send_rate_hz = this->declare_parameter<double>(
      "send_rate_hz", 0.0);
    if (configured_command_send_rate_hz != 0.0) {
      command_send_rate_hz_ = configured_command_send_rate_hz;
    } else if (legacy_send_rate_hz != 0.0) {
      command_send_rate_hz_ = legacy_send_rate_hz;
      RCLCPP_WARN(
        this->get_logger(), "send_rate_hz is deprecated; use command_send_rate instead");
    } else {
      command_send_rate_hz_ = profile_.default_command_send_rate_hz;
    }
    const int configured_cmd_timeout_ms =
      this->declare_parameter<int>("cmd_timeout_ms", 0);
    cmd_timeout_ms_ = configured_cmd_timeout_ms == 0 ?
      profile_.default_command_timeout_ms : configured_cmd_timeout_ms;
    const int configured_valid_ms = this->declare_parameter<int>("valid_ms", 0);
    valid_ms_ = configured_valid_ms == 0 ?
      profile_.default_valid_ms : configured_valid_ms;
    state_timeout_ms_ = this->declare_parameter<int>(
      "state_timeout_ms", profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 ? 200 : 500);
    startup_healthy_frames_ = this->declare_parameter<int>("startup_healthy_frames", 3);
    stopped_linear_threshold_ =
      this->declare_parameter<double>("stopped_linear_threshold", 0.02);
    stopped_angular_threshold_ =
      this->declare_parameter<double>("stopped_angular_threshold", 0.03);
    stopped_confirm_frames_ =
      this->declare_parameter<int>("stopped_confirm_frames", 3);
    odometry_validator_config_.valid_frames_required =
      this->declare_parameter<int>("odom_valid_frames", 3);
    odometry_validator_config_.max_position_step_mm =
      this->declare_parameter<int>("odom_max_position_step_mm", 250);
    odometry_validator_config_.max_yaw_step_mrad =
      this->declare_parameter<int>("odom_max_yaw_step_mrad", 500);
    odometry_validator_config_.max_tick_step =
      this->declare_parameter<int64_t>("odom_max_tick_step", 1000000);
    odometry_validator_config_.tick_reset_min_abs =
      this->declare_parameter<int64_t>("odom_tick_reset_min_abs", 1000);
    odometry_validator_config_.tick_reset_zero_window =
      this->declare_parameter<int64_t>("odom_tick_reset_zero_window", 10);
    fault_latch_timeout_s_ =
      this->declare_parameter<double>("fault_latch_timeout_s", 60.0);
    odom_pose_covariance_xy_ =
      this->declare_parameter<double>("odom_pose_covariance_xy", 0.05);
    odom_pose_covariance_yaw_ =
      this->declare_parameter<double>("odom_pose_covariance_yaw", 0.10);
    odom_twist_covariance_linear_ =
      this->declare_parameter<double>("odom_twist_covariance_linear", 0.05);
    odom_twist_covariance_angular_ =
      this->declare_parameter<double>("odom_twist_covariance_angular", 0.10);

    max_vx_ = this->declare_parameter<double>("max_vx", 1.0);
    max_wz_ = this->declare_parameter<double>("max_wz", 0.6);
    max_linear_accel_ = this->declare_parameter<double>("max_linear_accel", 0.8);
    max_angular_accel_ = this->declare_parameter<double>("max_angular_accel", 1.5);
    linear_y_warn_threshold_ =
      this->declare_parameter<double>("linear_y_warn_threshold", 0.001);
    autonomous_mode_ = this->declare_parameter<bool>("autonomous_mode", true);
    manual_ultrasonic_gate_ = this->declare_parameter<bool>("manual_ultrasonic_gate", true);
    if (!manual_ultrasonic_gate_) {
      if (profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol5 ||
          autonomous_mode_ || hardware_profile_ != "motion_only") {
        throw std::invalid_argument(
          "manual_ultrasonic_gate=false requires Protocol 5 manual motion_only");
      }
      RCLCPP_WARN(this->get_logger(),
        "Manual commissioning: host ultrasonic motion gate disabled; other motion gates retained");
    }
    active_brake_on_stop_ =
      this->declare_parameter<bool>("active_brake_on_stop", true);
    debug_raw_frames_ =
      this->declare_parameter<bool>("debug_raw_frames", false);
    maintenance_response_timeout_ms_ = this->declare_parameter<int>(
      "maintenance_response_timeout_ms",
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 ? 200 : 250);
    maintenance_retry_backoff_ms_ = this->declare_parameter<int>(
      "maintenance_retry_backoff_ms", 50);
    maintenance_max_attempts_ = this->declare_parameter<int>(
      "maintenance_max_attempts",
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 ? 6 : 3);
    maintenance_initial_transaction_id_ = this->declare_parameter<int>(
      "maintenance_initial_transaction_id", 1);
    maintenance_state_confirm_timeout_ms_ = this->declare_parameter<int>(
      "maintenance_state_confirm_timeout_ms", 1000);
    maintenance_persist_reboot_timeout_ms_ = this->declare_parameter<int>(
      "maintenance_persist_reboot_timeout_ms", 30000);
    maintenance_rearm_timeout_ms_ = this->declare_parameter<int>(
      "maintenance_rearm_timeout_ms", 5000);

    this->declare_parameter<int>("session_id", 0);
    this->declare_parameter<int>("initial_tx_seq", 0);
    ultrasonic_frames_ = this->declare_parameter<std::vector<std::string>>(
      "ultrasonic_frames",
      std::vector<std::string>(
        washbot::protocol4::kUltrasonicFrameNames.begin(),
        washbot::protocol4::kUltrasonicFrameNames.end()));
    ultrasonic_field_of_view_ =
      this->declare_parameter<double>("ultrasonic_field_of_view", 0.52);
    ultrasonic_min_range_ =
      this->declare_parameter<double>("ultrasonic_min_range", 0.02);
    ultrasonic_max_range_ =
      this->declare_parameter<double>("ultrasonic_max_range", 2.0);
    ultrasonic_timeout_ms_ =
      this->declare_parameter<int>(
        "ultrasonic_timeout_ms",
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 ? 200 : 300);
    ultrasonic_valid_frames_ =
      this->declare_parameter<int>("ultrasonic_valid_frames", 3);

    if (transport_ != "serial" && transport_ != "udp") {
      throw std::invalid_argument("transport must be serial or udp");
    }
    if (washbot::protocol5_interfaces_enabled(profile_)) {
      const bool invalid_topic =
        device_info_topic_.empty() || device_info_topic_.front() != '/' ||
        system_state_topic_.empty() || system_state_topic_.front() != '/' ||
        mode_command_topic_.empty() || mode_command_topic_.front() != '/' ||
        camera_command_topic_.empty() || camera_command_topic_.front() != '/' ||
        communication_rearm_ack_topic_.empty() ||
        communication_rearm_ack_topic_.front() != '/' ||
        imu_topic_.empty() || imu_topic_.front() != '/' ||
        imu_raw_topic_.empty() || imu_raw_topic_.front() != '/';
      if (invalid_topic || imu_frame_.empty()) {
        throw std::invalid_argument(
                "Protocol 5 topic names must be absolute and frame IDs must be non-empty");
      }
      if (!washbot::valid_imu_covariance(imu_orientation_covariance_) ||
        !washbot::valid_imu_covariance(imu_angular_velocity_covariance_) ||
        !washbot::valid_imu_covariance(imu_linear_acceleration_covariance_))
      {
        throw std::invalid_argument(
                "Protocol 5 IMU covariance parameters must contain 9 finite doubles");
      }
      if (imu_stale_threshold_ms_ <= 0) {
        throw std::invalid_argument(
                "Protocol 5 IMU stale threshold must be positive");
      }
      if (device_info_timeout_ms_ <= 0 || system_state_timeout_ms_ <= 0 ||
        mode_command_resend_ms_ <= 0)
      {
        throw std::invalid_argument(
                "Protocol 5 identity, system and command timing must be positive");
      }
    }
    if (profile_.requires_udp && transport_ != "udp") {
      throw std::invalid_argument(
              "protocol_version " + protocol_version_ + " requires transport=udp");
    }
    if (!washbot::protocol44_command_topic_acceptable(profile_, cmd_topic_)) {
      throw std::invalid_argument(
              "Protocol 4.4 cmd_topic must be an absolute final or isolated "
              "bench topic, not a legacy or upstream velocity topic");
    }
    const bool uses_protocol44_final_topic =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
      cmd_topic_ == "/cmd_vel_final";
    if (uses_protocol44_final_topic && !protocol44_base_acceptance_authorized_) {
      throw std::invalid_argument(
              "Protocol 4.4 /cmd_vel_final subscription requires explicit "
              "base-acceptance authorization");
    }
    if (protocol44_base_acceptance_authorized_ && !uses_protocol44_final_topic) {
      throw std::invalid_argument(
              "base-acceptance authorization is valid only for Protocol 4.4 "
              "/cmd_vel_final");
    }
    speed_t unused {};
    if (!baudrate_to_flag(baudrate_, unused)) {
      throw std::invalid_argument("unsupported serial baudrate");
    }
    if (command_send_rate_hz_ <= 0.0 || command_send_rate_hz_ > 200.0) {
      throw std::invalid_argument("command_send_rate must be in (0, 200]");
    }
    if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
        std::abs(command_send_rate_hz_ - 50.0) > 1.0e-9) {
      throw std::invalid_argument("Protocol 5 command_send_rate must be 50 Hz");
    }
    if (cmd_timeout_ms_ <= 0 || valid_ms_ < profile_.valid_ms_min ||
        valid_ms_ > profile_.valid_ms_max ||
        state_timeout_ms_ <= 0)
    {
      throw std::invalid_argument("invalid command/state timeout parameters");
    }
    if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
        (state_timeout_ms_ > 200 || ultrasonic_timeout_ms_ > 200 ||
         imu_stale_threshold_ms_ > 200 || device_info_timeout_ms_ > 3000)) {
      throw std::invalid_argument(
        "Protocol 5 stale thresholds exceed approved safety limits");
    }
    if (startup_healthy_frames_ <= 0 || stopped_confirm_frames_ <= 0) {
      throw std::invalid_argument("frame count parameters must be positive");
    }
    if (odometry_validator_config_.valid_frames_required <= 0 ||
        odometry_validator_config_.max_position_step_mm <= 0 ||
        odometry_validator_config_.max_yaw_step_mrad <= 0 ||
        odometry_validator_config_.max_tick_step <= 0 ||
        odometry_validator_config_.tick_reset_min_abs <= 0 ||
        odometry_validator_config_.tick_reset_zero_window < 0 ||
        fault_latch_timeout_s_ <= 0.0 ||
        odom_pose_covariance_xy_ <= 0.0 ||
        odom_pose_covariance_yaw_ <= 0.0 ||
        odom_twist_covariance_linear_ <= 0.0 ||
        odom_twist_covariance_angular_ <= 0.0)
    {
      throw std::invalid_argument("invalid odometry validation/covariance parameters");
    }
    if (!std::isfinite(max_vx_) || !std::isfinite(max_wz_) ||
        !std::isfinite(max_linear_accel_) || !std::isfinite(max_angular_accel_) ||
        !std::isfinite(linear_y_warn_threshold_) ||
        max_vx_ <= 0.0 || max_vx_ > 32.0 || max_wz_ <= 0.0 || max_wz_ > 32.0 ||
        max_linear_accel_ <= 0.0 || max_angular_accel_ <= 0.0 ||
        linear_y_warn_threshold_ < 0.0)
    {
      throw std::invalid_argument(
              "velocity, acceleration, and linear.y warning limits are invalid");
    }
    if (!washbot::protocol43_maintenance_speed_limits_acceptable(
        profile_, autonomous_mode_, max_vx_, max_wz_))
    {
      throw std::invalid_argument(
              "Protocol 4.3 maintenance mode requires max_vx <= 0.05 and max_wz <= 0.10");
    }
    if (ultrasonic_frames_.size() != 4U || ultrasonic_min_range_ < 0.0 ||
        ultrasonic_max_range_ <= ultrasonic_min_range_ || ultrasonic_field_of_view_ <= 0.0 ||
        ultrasonic_timeout_ms_ <= 0 || ultrasonic_valid_frames_ <= 0)
    {
      throw std::invalid_argument("invalid ultrasonic metadata parameters");
    }
    const int session = this->get_parameter("session_id").as_int();
    const int initial_sequence = this->get_parameter("initial_tx_seq").as_int();
    if (session < 0 || session > 65535 || initial_sequence < 0 || initial_sequence > 65535) {
      throw std::invalid_argument("session_id and initial_tx_seq must fit uint16");
    }
    if (maintenance_response_timeout_ms_ <= 0 ||
        maintenance_retry_backoff_ms_ < 0 ||
        maintenance_max_attempts_ <= 0 || maintenance_max_attempts_ > 255 ||
        maintenance_initial_transaction_id_ <= 0 ||
        maintenance_initial_transaction_id_ > 65535 ||
        maintenance_state_confirm_timeout_ms_ <= 0 ||
        maintenance_persist_reboot_timeout_ms_ <= 0 ||
        maintenance_rearm_timeout_ms_ <= 0)
    {
      throw std::invalid_argument("invalid Protocol 4.4 maintenance parameters");
    }
  }

  void heading_command_callback(
    const washbot_msgs::msg::AbsoluteHeadingCommand::SharedPtr message,
    const rclcpp::MessageInfo &info)
  {
    if (!protocol5_runtime_ || p6_) {
      return;
    }
    if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1'000'000'000U) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejected P5 STOP request with invalid timestamp");
      return;
    }
    // Maintenance operations and sends serialize before taking the identity
    // and clock snapshot; lock wait must not extend an input's validity.
    std::lock_guard<std::mutex> maintenance_lock(maintenance_gate_mutex_);
    const auto before = protocol5_runtime_->snapshot();
    const auto &gid = info.get_rmw_message_info().publisher_gid;
    washbot::protocol5::HeadingGateRequest request;
    request.mode = message->mode;
    request.reference = message->reference;
    request.vx_mps = message->linear_velocity_mps;
    request.heading_rad = message->target_heading_rad;
    request.boot_id = message->boot_id;
    request.session_id = message->session_id;
    request.generation = message->command_generation;
    request.sequence = message->sequence;
    request.stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
    request.valid_ms = message->valid_ms;
    request.publisher_id.assign(
      reinterpret_cast<const char *>(gid.data), sizeof(gid.data));
    washbot::protocol5::HeadingGateContext context;
    context.boot_id = before.have_boot_id ? before.boot_id : 0U;
    context.session_id = before.session_id;
    context.generation = before.command_generation;
    context.now_ns = this->now().nanoseconds();
    context.max_speed_mps = max_vx_;
    context.motion_ready = protocol5_heading_motion_ready(before);
    std::lock_guard<std::mutex> heading_lock(heading_pipeline_mutex_);
    const auto &previous_owner = heading_pipeline_.owner_id();
    if (!previous_owner.empty() && previous_owner != request.publisher_id && request.mode == 0U) {
      washbot::protocol5::HeadingOwnerReleaseEvidence evidence;
      evidence.last_owner_input_ns = heading_owner_last_input_ns_;
      evidence.now_ns = steady_now_ns();
      washbot::protocol5::HeadingGate candidate_gate;
      evidence.candidate_stop_valid = candidate_gate.admit(request, context) ==
        washbot::protocol5::HeadingReject::None;
      evidence.current_identity_matches = before.have_boot_id &&
        request.boot_id == before.boot_id && request.session_id == before.session_id &&
        request.generation == before.command_generation;
      {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        evidence.fresh_stopped_feedback = have_base_state_ &&
          latest_base_state_.boot_id == before.boot_id &&
          latest_base_state_.session_id_echo == before.session_id &&
          seconds_since(last_base_state_ns_) * 1000.0 < state_timeout_ms_ &&
          latest_base_state_.control_mode == static_cast<uint8_t>(ControlMode::Stop) &&
          stopped_frame_count_ >= stopped_confirm_frames_;
      }
      if (evidence.last_owner_input_ns > 0 && evidence.now_ns >= evidence.last_owner_input_ns &&
          evidence.now_ns - evidence.last_owner_input_ns > washbot::protocol5::kHeadingOwnerQuietNs)
      {
        try {
          evidence.previous_owner_present = false;
          for (const auto &endpoint : this->get_publishers_info_by_topic(
              heading_command_sub_->get_topic_name()))
          {
            const auto &gid_bytes = endpoint.endpoint_gid();
            const std::string publisher(reinterpret_cast<const char *>(gid_bytes.data()),
                                        gid_bytes.size());
            if (publisher == previous_owner) {
              evidence.previous_owner_present = true;
              break;
            }
          }
        } catch (const std::exception &error) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Cannot verify previous heading owner: %s", error.what());
        }
      }
      if (washbot::protocol5::can_release_heading_owner(evidence)) {
        heading_pipeline_.reset();
      }
    }
    const auto accepted = heading_pipeline_.admit(request, context, steady_now_ns(), cmd_timeout_ms_);
    heading_pipeline_inhibited_.store(
      heading_pipeline_.blocked_reason() != washbot::protocol5::HeadingReject::None);
    if (accepted != washbot::protocol5::HeadingReject::None) {
      if (accepted == washbot::protocol5::HeadingReject::Publisher) {
        send_protocol5_heading_frame(ControlMode::Stop, 0.0, 0.0, true,
          static_cast<uint16_t>(valid_ms_));
      }
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejected P5 heading request: reason=%d", static_cast<int>(accepted));
      return;
    }
    heading_owner_last_input_ns_ = steady_now_ns();
    if (request.mode != washbot_msgs::msg::AbsoluteHeadingCommand::MODE_STOP) {
      return;
    }
    uint16_t wire_sequence = 0U;
    uint16_t wire_session = 0U;
    const auto request_fresh = [this, request, context]() {
        const int64_t now_ns = this->now().nanoseconds();
        return now_ns >= context.now_ns &&
               (now_ns < request.stamp_ns ||
               now_ns - request.stamp_ns < static_cast<int64_t>(request.valid_ms) * 1'000'000LL);
      };
    if (!send_protocol5_heading_frame(
        ControlMode::Stop, 0.0, 0.0, true,
        static_cast<uint16_t>(valid_ms_), &wire_sequence, &wire_session, request_fresh))
    {
      return;
    }
    const int64_t completed_ns = this->now().nanoseconds();
    const auto after = protocol5_runtime_->snapshot();
    if (completed_ns < context.now_ns ||
        (completed_ns >= request.stamp_ns &&
        completed_ns - request.stamp_ns >= static_cast<int64_t>(request.valid_ms) * 1'000'000LL))
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "P5 STOP was sent but its request expired before receipt could be issued");
      return;
    }
    if (!after.have_boot_id || after.boot_id != before.boot_id ||
        wire_session != before.session_id || after.session_id != before.session_id ||
        after.command_generation != before.command_generation)
    {
      return;
    }
    // A validated, successfully sent STOP is a fresh P5 input, not a legacy
    // Twist. The runtime atomically rechecks identity and all existing inhibits.
    if (protocol5_device_info_admitted() && protocol5_mode_allows_motion_locked() &&
        protocol5_runtime_->on_fresh_heading_stop(
          before.boot_id, before.session_id, before.command_generation))
    {
      publish_base_link_state(__func__);
    }
    washbot_msgs::msg::AbsoluteHeadingStopReceipt receipt;
    static_assert(RMW_GID_STORAGE_SIZE == 24, "Unexpected RMW publisher GID size");
    receipt.header.stamp = this->now();
    receipt.boot_id = before.boot_id;
    receipt.session_id = before.session_id;
    receipt.command_generation = before.command_generation;
    receipt.command_sequence = request.sequence;
    receipt.wire_sequence = wire_sequence;
    std::copy(std::begin(gid.data), std::end(gid.data), receipt.publisher_gid.begin());
    heading_stop_receipt_pub_->publish(receipt);
  }

  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    if (protocol5_runtime_ && !p6_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected legacy Twist: Protocol 5 requires an absolute-heading command");
      return;
    }
    if (!std::isfinite(message->linear.x) || !std::isfinite(message->linear.y) ||
        !std::isfinite(message->linear.z) || !std::isfinite(message->angular.x) ||
        !std::isfinite(message->angular.y) || !std::isfinite(message->angular.z))
    {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel containing NaN or infinity");
      return;
    }
    if (maintenance_operation_active_.load()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel while a maintenance operation is active");
      return;
    }
    std::unique_lock<std::mutex> maintenance_gate_lock(maintenance_gate_mutex_);
    if (maintenance_operation_active_.load()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel while a maintenance operation is active");
      return;
    }
    if (protocol44_session_ && !protocol44_session_->ready()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel while Protocol 4.4 session is not READY; "
        "a new command is required after rearm completes");
      return;
    }
    if (protocol5_runtime_ && !protocol5_device_info_admitted()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel because Protocol 5 DEVICE_INFO admission is closed");
      std::lock_guard<std::mutex> command_lock(command_mutex_);
      invalidate_motion_command_locked(true);
      return;
    }
    if (protocol5_runtime_) {
      const auto runtime = protocol5_runtime_->snapshot();
      if (!runtime.communication_ready ||
          runtime.communication_rearm_required)
      {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Rejected /cmd_vel while Protocol 5 runtime is inhibited: %s",
          runtime.reason.c_str());
        return;
      }
    }
    if (protocol44_control_mode_ &&
        !protocol44_control_mode_->velocity_unlocked())
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel while an explicit STOP/QUICK_STOP/DISABLE "
        "override is latched; request VELOCITY unlock first");
      return;
    }
    if(p6_ && p6_control_override_.load()>=0) {invalidate_motion_command(true);return;}
    if (std::abs(message->linear.y) > linear_y_warn_threshold_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Ignoring linear.y=%.4f: protocol4 differential base cannot move laterally",
        message->linear.y);
    }

    double next_target_vx = std::clamp(message->linear.x, -max_vx_, max_vx_);
    double next_target_wz = std::clamp(message->angular.z, -max_wz_, max_wz_);
    bool ultrasonic_direction_blocked = false;
    uint8_t ultrasonic_stop_mask = 0U;
    uint8_t ultrasonic_hard_stop_mask = 0U;
    uint8_t ultrasonic_fault_mask = 0U;
    UltrasonicState ultrasonic_snapshot;
    bool have_ultrasonic_snapshot = false;
    {
      // Keep lock admission and command caching atomic with stop/fault updates.
      // Every other nested state/command path uses this same lock order.
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      std::lock_guard<std::mutex> command_lock(command_mutex_);
      ultrasonic_stop_mask = host_ultrasonic_interlock_.stop_mask();
      ultrasonic_fault_mask = host_ultrasonic_interlock_.fault_mask();
      ultrasonic_direction_blocked = washbot::protocol43_command_blocked(
        profile_, to_scaled_i16(next_target_vx, 1000.0),
        to_scaled_i16(next_target_wz, 1000.0),
        ultrasonic_stop_mask, ultrasonic_fault_mask);
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
        have_ultrasonic_snapshot = have_ultrasonic_state_;
        ultrasonic_snapshot = latest_ultrasonic_state_;
        if (have_ultrasonic_snapshot) {
          ultrasonic_stop_mask = ultrasonic_snapshot.stop_mask;
          ultrasonic_hard_stop_mask = ultrasonic_snapshot.hard_stop_mask;
          ultrasonic_fault_mask = ultrasonic_snapshot.fault_mask;
          ultrasonic_direction_blocked = manual_ultrasonic_gate_ && washbot::protocol5_command_blocked(
            profile_, to_scaled_i16(next_target_vx, 1000.0),
            to_scaled_i16(next_target_wz, 1000.0), ultrasonic_stop_mask,
            ultrasonic_hard_stop_mask, ultrasonic_fault_mask);
        }
      }
      if (ultrasonic_direction_blocked) {
        invalidate_motion_command_locked(true);
        ++host_ultrasonic_blocked_commands_;
      } else {
        if (protocol5_runtime_ && !protocol5_runtime_->on_fresh_twist()) {
          const auto rejected = protocol5_runtime_->snapshot();
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Rejected /cmd_vel by Protocol 5 admission: inhibit=0x%08X "
            "communication_ready=%d rearm_required=%d reason=%s",
            static_cast<unsigned int>(rejected.motion_inhibit_reasons),
            rejected.communication_ready, rejected.communication_rearm_required,
            rejected.reason.c_str());
          return;
        }
        if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
            have_ultrasonic_snapshot && manual_ultrasonic_gate_) {
          apply_protocol5_ultrasonic_limits(
            ultrasonic_snapshot, next_target_vx, next_target_wz);
        }
        target_vx_ = next_target_vx;
        target_wz_ = next_target_wz;
        last_command_time_ = SteadyClock::now();
        have_command_ = true;
        stop_latched_ = false;
      }
    }
    if (ultrasonic_direction_blocked) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Rejected /cmd_vel by ultrasonic Host Interlock: "
        "stop_mask=0x%02X hard_stop_mask=0x%02X fault_mask=0x%02X",
        static_cast<unsigned int>(ultrasonic_stop_mask),
        static_cast<unsigned int>(ultrasonic_hard_stop_mask),
        static_cast<unsigned int>(ultrasonic_fault_mask));
    } else if (protocol5_runtime_) {
      publish_base_link_state(__func__);
    }
  }

  void mode_command_callback(const std_msgs::msg::UInt8::SharedPtr message)
  {
    if (!protocol5_mode_state_ || !protocol5_runtime_) {
      return;
    }
    if (!protocol5_device_info_admitted()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected Protocol 5 RobotMode value %u: DEVICE_INFO admission is closed",
        static_cast<unsigned int>(message->data));
      return;
    }
    const auto requested_mode =
      static_cast<washbot::protocol5::RobotMode>(message->data);
    if (!washbot::protocol5::hardware_profile_allows_mode(hardware_profile_, requested_mode)) {
      RCLCPP_WARN(this->get_logger(), "Rejected AUTO_WORK in motion_only development profile");
      return;
    }
    const auto before = protocol5_mode_state_->snapshot();
    if (!before.mode.has_actual_mode) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected Protocol 5 RobotMode value %u before SYSTEM_STATE mode baseline",
        static_cast<unsigned int>(message->data));
      return;
    }
    if (before.mode.has_request && !before.mode.echo_matches &&
        before.mode.requested_mode != requested_mode)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected overlapping Protocol 5 RobotMode value %u while %u is pending",
        static_cast<unsigned int>(message->data),
        static_cast<unsigned int>(before.mode.requested_mode));
      return;
    }
    const bool changes_actual_mode = before.mode.has_actual_mode &&
      before.mode.actual_mode != requested_mode;
    if (!protocol5_mode_state_->on_mode_request(
        requested_mode, SteadyClock::now()))
    {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected invalid or overlapping Protocol 5 RobotMode value %u",
        static_cast<unsigned int>(message->data));
      return;
    }
    const auto after = protocol5_mode_state_->snapshot();
    if (changes_actual_mode &&
        after.mode.request_generation != before.mode.request_generation)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "Protocol 5 RobotMode request %u -> %u; stopping old session before rebuild",
        static_cast<unsigned int>(before.mode.actual_mode),
        static_cast<unsigned int>(requested_mode));
      apply_protocol5_transition(protocol5_runtime_->on_mode_change());
    }
  }

  void spray_command_callback(const washbot_msgs::msg::SprayCommand &message)
  {
    if (hardware_profile_ == "motion_only") {
      RCLCPP_WARN(this->get_logger(), "Rejected Spray command in motion_only development profile");
      return;
    }
    update_spray(false);
    {
      std::lock_guard<std::mutex> lock(spray_mutex_);
      spray_controller_->request({0, message.height_mm, message.pitch_axis_mrad,
        message.water_on, message.foam_on}, SteadyClock::now());
    }
    update_spray(false);
  }

  void update_spray(bool send)
  {
    if (hardware_profile_ == "motion_only") return;
    if (!spray_controller_ || !protocol5_runtime_) return;
    const bool admitted = protocol5_device_info_admitted();
    const auto runtime = protocol5_runtime_->snapshot();
    const auto mode = protocol5_mode_state_->snapshot();
    washbot::protocol5::SprayGate gate;
    gate.session = runtime.session_id;
    gate.boot = runtime.boot_id;
    gate.ready = admitted && runtime.communication_ready && !maintenance_operation_active_.load();
    gate.task_allowed = !runtime.motion_inhibited && !runtime.communication_rearm_required &&
      mode.mode.acknowledged && mode.mode.echo_matches &&
      mode.mode.command_session_id == runtime.session_id;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      gate.capability = have_device_info_ &&
        (latest_device_info_.capability_bits & washbot::protocol5::kCapabilitySprayActuator) != 0;
      gate.mode = static_cast<uint8_t>(latest_system_state_.mode);
      gate.state = static_cast<uint8_t>(latest_system_state_.state);
      gate.fault = latest_system_state_.fault_code;
      gate.ready = gate.ready && have_base_state_ && have_system_state_ &&
        seconds_since(last_base_state_ns_) < 0.2 && seconds_since(last_system_state_ns_) < 0.3 &&
        latest_base_state_.session_id_echo == runtime.session_id &&
        latest_system_state_.session_id_echo == runtime.session_id &&
        latest_base_state_.boot_id == runtime.boot_id &&
        latest_system_state_.boot_id == runtime.boot_id;
      gate.inhibited = (latest_base_state_.status_flags &
        (kP5BaseMotionBlockingStatusMask | bit(2) | bit(28))) != 0 ||
        (latest_base_state_.safety_state != kSafetyNormal &&
        latest_base_state_.safety_state != kSafetySpeedLimited);
      if (!gate.ready || gate.session != spray_stopped_session_ ||
        gate.boot != spray_stopped_boot_) {
        spray_stopped_count_ = 0;
        spray_base_generation_ = base_state_generation_;
      }
      spray_stopped_session_ = gate.session;
      spray_stopped_boot_ = gate.boot;
      if (spray_base_generation_ != base_state_generation_) {
        spray_base_generation_ = base_state_generation_;
        if (gate.ready && std::abs(static_cast<int>(latest_base_state_.vx_actual_mm_s)) <=
          spray_config_.stopped_linear &&
          std::abs(static_cast<int>(latest_base_state_.wz_actual_mrad_s)) <= spray_config_.stopped_angular)
          spray_stopped_count_ = std::min(spray_stopped_count_ + 1, 1000000);
        else spray_stopped_count_ = 0;
      }
      gate.stopped = gate.ready && spray_config_.stopped_samples > 0 &&
        spray_stopped_count_ >= spray_config_.stopped_samples;
    }
    bool exit_required = false;
    bool failed = false;
    {
      std::lock_guard<std::mutex> lock(spray_mutex_);
      spray_controller_->update_gate(gate, SteadyClock::now());
      if (send) {
        const auto frame = spray_controller_->tick(SteadyClock::now());
        if (!frame.empty()) {
          failed = !write_frame(frame);
          if (failed) spray_controller_->revoke("send_failed");
          else ++tx_frames_;
        }
      }
      exit_required = spray_controller_->take_exit_request();
    }
    if (exit_required || failed) {
      apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
    }
  }

  void handle_spray_state(const Frame &frame)
  {
    if (!spray_controller_) return;
    washbot::protocol5::SprayState state;
    const auto error = washbot::protocol5::decode_spray_state(frame, state);
    if (error != washbot::protocol5::SprayDecodeError::None) {
      ++invalid_payload_frames_;
      if (error == washbot::protocol5::SprayDecodeError::InvalidLength) {
        ++udp_length_errors_;
        record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::Length);
      } else {
        record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      }
      return;
    }
    update_spray(false);
    const auto stamp = this->now();
    bool accepted = false;
    {
      std::lock_guard<std::mutex> lock(spray_mutex_);
      accepted = spray_controller_->observe(frame.seq, state, SteadyClock::now());
    }
    if (!accepted) return;
    washbot_msgs::msg::SprayState message;
    message.header.stamp = stamp;
    message.height_mm = state.height_mm;
    message.pitch_axis_mrad = state.pitch_axis_mrad;
    message.water_on = state.water_on;
    message.foam_on = state.foam_on;
    message.status = state.status & 3U;
    spray_state_pub_->publish(message);
  }

  void camera_command_callback(const std_msgs::msg::UInt8::SharedPtr message)
  {
    if (hardware_profile_ == "motion_only") {
      RCLCPP_WARN(this->get_logger(), "Rejected Camera command in motion_only development profile");
      return;
    }
    if (!protocol5_mode_state_) {
      return;
    }
    if (!protocol5_device_info_admitted()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected Protocol 5 CAMERA_COMMAND=%u: DEVICE_INFO admission is closed",
        static_cast<unsigned int>(message->data));
      return;
    }
    if (!protocol5_device_info_has_capability(
        washbot::protocol5::kCapabilityCameraServo)) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected Protocol 5 CAMERA_COMMAND=%u: CAMERA_SERVO capability is missing",
        static_cast<unsigned int>(message->data));
      return;
    }
    if (!protocol5_mode_state_->on_camera_request(
        static_cast<washbot::protocol5::CameraTarget>(message->data),
        SteadyClock::now()))
    {
      RCLCPP_WARN(
        this->get_logger(), "Rejected invalid Protocol 5 CameraTarget value %u",
        static_cast<unsigned int>(message->data));
    }
  }

  void communication_rearm_ack_callback(
    const std_msgs::msg::UInt64::SharedPtr message)
  {
    if (!protocol5_runtime_) {
      return;
    }
    if (!protocol5_runtime_->on_communication_rearm(message->data)) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected stale or unsafe Protocol 5 communication rearm generation %llu",
        static_cast<unsigned long long>(message->data));
      return;
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Accepted Protocol 5 communication rearm generation %llu; "
      "waiting for a fresh Twist",
      static_cast<unsigned long long>(message->data));
    publish_base_link_state(__func__);
  }

  bool protocol5_mode_allows_motion_locked()
  {
    if (!protocol5_runtime_) {
      return true;
    }
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (!have_system_state_ || !have_base_state_) {
      return false;
    }
    if (seconds_since(last_system_state_ns_) * 1000.0 >=
        static_cast<double>(system_state_timeout_ms_) ||
        seconds_since(last_base_state_ns_) * 1000.0 >=
        static_cast<double>(state_timeout_ms_)) {
      return false;
    }
    if ((latest_base_state_.status_flags & kP5BaseMotionBlockingStatusMask) != 0U ||
        (latest_base_state_.safety_state != kSafetyNormal &&
        latest_base_state_.safety_state != kSafetySpeedLimited) ||
        latest_base_state_.control_mode > 3U) {
      return false;
    }
    if (!latest_odometry_decision_.publish_odometry) {
      return false;
    }
    // Manual chassis motion must remain available when only the IMU feature is
    // degraded. Protocol 5 assigns IMU fault/stale handling to localization;
    // retain the stricter IMU gate for autonomous modes only.
    if (autonomous_mode_ && protocol5_inertial_bridge_) {
      const auto inertial = protocol5_inertial_bridge_->snapshot(SteadyClock::now());
      if (inertial.imu.availability !=
          washbot::Protocol5SensorAvailability::Available ||
          inertial.imu.last_valid_age_ms < 0 ||
          inertial.imu.last_calib_state > static_cast<uint8_t>(washbot::protocol5::ImuCalibrationState::Calibrated) ||
          inertial.imu.last_valid_age_ms >= imu_stale_threshold_ms_) {
        return false;
      }
    }
    const auto state = latest_system_state_;
    if (!protocol5_fault_code_known(state.fault_code)) {
      return false;
    }
    if (state.state != washbot::protocol5::TaskState::Running) {
      return false;
    }
    if (protocol5_mode_state_) {
      const auto mode_snapshot = protocol5_mode_state_->snapshot();
      if (!mode_snapshot.mode.has_request ||
          !mode_snapshot.mode.echo_matches ||
          !mode_snapshot.mode.acknowledged ||
          mode_snapshot.mode.command_session_id !=
          protocol5_runtime_->snapshot().session_id) {
        return false;
      }
      if (!p6_ && !protocol5_mode_causality_.confirmed(
          state.boot_id, state.session_id_echo, mode_snapshot.mode.request_generation))
      {
        return false;
      }
    }
    if (!washbot::protocol5::hardware_profile_allows_mode(hardware_profile_, state.mode)) {
      return false;
    }
    switch (state.mode) {
      case washbot::protocol5::RobotMode::ManualMapping:
        return !autonomous_mode_;
      case washbot::protocol5::RobotMode::ManualNavigation:
      case washbot::protocol5::RobotMode::AutoNavigation:
      case washbot::protocol5::RobotMode::AutoWork:
        return autonomous_mode_;
      case washbot::protocol5::RobotMode::AutoMapping:
        return p6_ && autonomous_mode_; // P6 requires ACK plus RUNNING, never NOT_IMPLEMENTED.
      case washbot::protocol5::RobotMode::Idle:
        return false;
    }
    return false;
  }

  bool protocol5_heading_motion_ready(const washbot::Protocol5RuntimeSnapshot &runtime)
  {
    if (!heading_safety_evidence_available() || !transport_connected_.load() ||
        !protocol5_device_info_admitted_.load() || !runtime.have_boot_id ||
        !runtime.communication_ready || runtime.motion_inhibited ||
        runtime.communication_rearm_required || runtime.fresh_twist_required ||
        maintenance_operation_active_.load())
    {
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_device_info_ || last_device_info_ns_ <= 0 ||
          seconds_since(last_device_info_ns_) * 1000.0 >= device_info_timeout_ms_)
      {
        return false;
      }
    }
    return protocol5_mode_allows_motion_locked();
  }

  std::pair<washbot::protocol5::HeadingSafetyInput, washbot::protocol5::HeadingEnvelopeInput>
  protocol5_heading_safety_inputs(const washbot::Protocol5RuntimeSnapshot &runtime)
  {
    washbot::protocol5::HeadingSafetyInput safety;
    washbot::protocol5::HeadingEnvelopeInput envelope;
    safety.ultrasonic_gate_enabled = manual_ultrasonic_gate_;
    safety.mcu_rate_bound_known = heading_safety_evidence_available();
    if (protocol5_inertial_bridge_) {
      const auto inertial = protocol5_inertial_bridge_->snapshot(SteadyClock::now());
      safety.imu_fresh = inertial.boot_id == runtime.boot_id &&
        inertial.imu.availability == washbot::Protocol5SensorAvailability::Available &&
        inertial.imu.last_valid_age_ms >= 0 &&
        inertial.imu.last_valid_age_ms < imu_stale_threshold_ms_;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool base_fresh = have_base_state_ && last_base_state_ns_ > 0 &&
        seconds_since(last_base_state_ns_) * 1000.0 < state_timeout_ms_ &&
        latest_base_state_.boot_id == runtime.boot_id &&
        latest_base_state_.session_id_echo == runtime.session_id &&
        latest_odometry_decision_.publish_odometry;
      safety.ultrasonic_fresh = have_ultrasonic_state_ && last_ultrasonic_state_ns_ > 0 &&
        seconds_since(last_ultrasonic_state_ns_) * 1000.0 < ultrasonic_timeout_ms_ &&
        runtime.ultrasonic_availability == washbot::Protocol5SensorAvailability::Available;
      const auto &ultra = latest_ultrasonic_state_;
      safety.valid_mask = ultra.valid_mask;
      safety.stop_mask = ultra.stop_mask;
      safety.hard_stop_mask = ultra.hard_stop_mask;
      safety.fault_mask = ultra.fault_mask;
      safety.forward_limit_mm_s = ultra.forward_limit_mm_s;
      safety.reverse_limit_mm_s = ultra.reverse_limit_mm_s;
      safety.rotation_limit_mrad_s = ultra.rotation_limit_mrad_s;
      envelope.feedback_available = base_fresh && safety.ultrasonic_fresh;
      envelope.valid_mask = ultra.valid_mask;
      std::copy(std::begin(ultra.distance_mm), std::end(ultra.distance_mm),
                envelope.distance_mm.begin());
      envelope.applied_vx_m_s = latest_base_state_.vx_applied_mm_s / 1000.0;
      envelope.actual_vx_m_s = latest_base_state_.vx_actual_mm_s / 1000.0;
      envelope.applied_wz_rad_s = latest_base_state_.wz_applied_mrad_s / 1000.0;
      envelope.actual_wz_rad_s = latest_base_state_.wz_actual_mrad_s / 1000.0;
    }
#if defined(WASHBOT_ISOLATED_SIMULATOR)
    // Synthetic fixture, not measurements or claims about the real robot.
    envelope.parameters_available = true;
    envelope.sensor_radius_m = 0.2;
    envelope.control_delay_s = 0.3;
    envelope.brake_deceleration_m_s2 = 0.4;
    envelope.stop_margin_m = 0.1;
    envelope.mcu_max_turn_rad_s = 0.75;
#endif
    return {safety, envelope};
  }

  void send_timer_callback()
  {
    update_state_timeout();
    const auto now = SteadyClock::now();
    update_protocol5_admission();
    update_spray(true);
    std::lock_guard<std::mutex> maintenance_gate_lock(maintenance_gate_mutex_);
    double delta_seconds = std::chrono::duration<double>(now - last_send_time_).count();
    last_send_time_ = now;
    delta_seconds = std::clamp(delta_seconds, 0.0, 0.1);

    bool actual_stopped = false;
    uint8_t ultrasonic_stop_mask = 0U;
    uint8_t ultrasonic_hard_stop_mask = 0U;
    uint8_t ultrasonic_fault_mask = 0U;
    UltrasonicState ultrasonic_snapshot;
    bool have_ultrasonic_snapshot = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      actual_stopped = stopped_frame_count_ >= stopped_confirm_frames_;
      ultrasonic_stop_mask = host_ultrasonic_interlock_.stop_mask();
      ultrasonic_fault_mask = host_ultrasonic_interlock_.fault_mask();
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
        have_ultrasonic_snapshot = have_ultrasonic_state_;
        ultrasonic_snapshot = latest_ultrasonic_state_;
        if (have_ultrasonic_snapshot) {
          ultrasonic_stop_mask = ultrasonic_snapshot.stop_mask;
          ultrasonic_hard_stop_mask = ultrasonic_snapshot.hard_stop_mask;
          ultrasonic_fault_mask = ultrasonic_snapshot.fault_mask;
        }
      }
    }

    ControlMode mode = ControlMode::Stop;
    double velocity_x = 0.0;
    double velocity_z = 0.0;
    const auto protocol5_runtime = protocol5_runtime_ ?
      protocol5_runtime_->snapshot() :
      washbot::Protocol5RuntimeSnapshot{};
    const bool protocol5_motion_eligible = !protocol5_runtime_ ||
      (protocol5_device_info_admitted_.load() &&
      protocol5_runtime.communication_ready &&
      !protocol5_runtime.motion_inhibited &&
      !protocol5_runtime.communication_rearm_required &&
      protocol5_mode_allows_motion_locked());
    if(p6_) p6_motion_eligible_.store(protocol5_motion_eligible);
    if (!protocol5_runtime_ || p6_) {
      std::lock_guard<std::mutex> lock(command_mutex_);
      const bool ready = session_ready_.load();
      const bool fresh = have_command_ &&
        now - last_command_time_ <= std::chrono::milliseconds(cmd_timeout_ms_);
      if(p6_) p6_command_fresh_.store(fresh);

      double effective_target_vx = target_vx_;
      double effective_target_wz = target_wz_;
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
          have_ultrasonic_snapshot && manual_ultrasonic_gate_) {
        apply_protocol5_ultrasonic_limits(
          ultrasonic_snapshot, effective_target_vx, effective_target_wz);
      }
      const int16_t target_vx_mm_s = to_scaled_i16(effective_target_vx, 1000.0);
      const int16_t target_wz_mrad_s = to_scaled_i16(effective_target_wz, 1000.0);
      const bool ultrasonic_direction_blocked =
        washbot::protocol43_command_blocked(
        profile_, target_vx_mm_s, target_wz_mrad_s,
        ultrasonic_stop_mask, ultrasonic_fault_mask) ||
        (manual_ultrasonic_gate_ && washbot::protocol5_command_blocked(
          profile_, target_vx_mm_s, target_wz_mrad_s,
          ultrasonic_stop_mask, ultrasonic_hard_stop_mask, ultrasonic_fault_mask));

      if (ready && fresh && !ultrasonic_direction_blocked &&
          protocol5_motion_eligible)
      {
        const bool zero_command = std::abs(effective_target_vx) < 1.0e-6 &&
          std::abs(effective_target_wz) < 1.0e-6;
        if (zero_command) {
          mode = ControlMode::Stop;
          limited_vx_ = 0.0;
          limited_wz_ = 0.0;
        } else {
          mode = ControlMode::Velocity;
          limited_vx_ = approach(
            limited_vx_, effective_target_vx, max_linear_accel_ * delta_seconds);
          limited_wz_ = approach(
            limited_wz_, effective_target_wz, max_angular_accel_ * delta_seconds);
          velocity_x = limited_vx_;
          velocity_z = limited_wz_;
        }
        stop_latched_ = false;
      } else {
        if (have_command_ && !fresh) {
          stop_latched_ = true;
        }
        if (ultrasonic_direction_blocked) {
          // A rejected direction is consumed. It must not resume after the
          // obstacle or channel fault clears without a new legal command.
          invalidate_motion_command_locked(true);
        }
        limited_vx_ = 0.0;
        limited_wz_ = 0.0;
        mode = stop_latched_ && !actual_stopped ?
          ControlMode::QuickStop : ControlMode::Stop;
      }
    }
    if (protocol44_control_mode_) {
      const auto explicit_mode = protocol44_control_mode_->mode_for_send(
        session_ready_.load(), actual_stopped);
      if (explicit_mode.has_value()) {
        mode = explicit_mode.value();
        velocity_x = 0.0;
        velocity_z = 0.0;
      }
    }
    if (maintenance_operation_active_.load()) {
      mode = ControlMode::Stop;
      velocity_x = 0.0;
      velocity_z = 0.0;
    }
    if(p6_ && p6_control_override_.load()>=0) {
      mode=static_cast<ControlMode>(p6_control_override_.load());velocity_x=0.;velocity_z=0.;
    }
    if (protocol5_runtime_ && !p6_) {
      std::lock_guard<std::mutex> heading_lock(heading_pipeline_mutex_);
      auto runtime = protocol5_runtime_->snapshot();
      washbot::protocol5::HeadingGateContext context;
      context.boot_id = runtime.have_boot_id ? runtime.boot_id : 0U;
      context.session_id = runtime.session_id;
      context.generation = runtime.command_generation;
      context.now_ns = this->now().nanoseconds();
      context.max_speed_mps = max_vx_;
      context.motion_ready = protocol5_heading_motion_ready(runtime);
      auto inputs = protocol5_heading_safety_inputs(runtime);
      const auto output = heading_pipeline_.tick(
        context, inputs.first, inputs.second, steady_now_ns(), static_cast<uint16_t>(valid_ms_));
      heading_pipeline_inhibited_.store(
        heading_pipeline_.blocked_reason() != washbot::protocol5::HeadingReject::None);
      if (heading_pipeline_inhibited_.load()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "P5 heading pipeline stopped: reject=%d safety=%d envelope=%d",
          static_cast<int>(heading_pipeline_.blocked_reason()),
          static_cast<int>(output.safety), static_cast<int>(output.envelope));
      }
      if (output.hold_last_wire) {
        // Do not renew or extend the MCU lease while the upstream command has
        // insufficient lifetime. Live safety was rechecked by tick().
        send_protocol5_commands(now);
        return;
      }
      if (output.active) {
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          limited_vx_ = washbot::protocol5::clamp_ramped_velocity(
            approach(limited_vx_, output.vx_mps, max_linear_accel_ * delta_seconds), output.vx_mps);
          velocity_x = limited_vx_;
        }
        bool guard_waiting = false;
        const auto guard = [this, context, output, &guard_waiting]() mutable {
            const auto current = protocol5_runtime_->snapshot();
            auto fresh_context = context;
            fresh_context.now_ns = this->now().nanoseconds();
            fresh_context.motion_ready = current.have_boot_id && current.boot_id == context.boot_id &&
              current.session_id == context.session_id && current.command_generation == context.generation &&
              protocol5_heading_motion_ready(current);
            auto fresh_inputs = protocol5_heading_safety_inputs(current);
            const auto checked = heading_pipeline_.tick(
              fresh_context, fresh_inputs.first, fresh_inputs.second, steady_now_ns(),
              static_cast<uint16_t>(valid_ms_));
            const bool same = checked.expires_steady_ns == output.expires_steady_ns &&
              checked.heading_rad == output.heading_rad && checked.vx_mps == output.vx_mps;
            guard_waiting = same && checked.hold_last_wire;
            return same && checked.active;
          };
        int64_t send_started_ns = 0;
        const bool sent = send_protocol5_heading_frame(
          ControlMode::Velocity, velocity_x, output.heading_rad, false,
          output.valid_ms, nullptr, nullptr, guard, &send_started_ns);
        if (!sent && guard_waiting) {
          // The guard crossed into the bounded hold before I/O; no frame was sent.
          send_protocol5_commands(now);
          return;
        }
        if (!sent || !heading_pipeline_.note_wire_sent(
            send_started_ns, output.valid_ms, output.expires_steady_ns,
            static_cast<double>(to_scaled_i16(velocity_x, 1000.0)) / 1000.0))
        {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "P5 heading send guard, lease accounting or transport failed; sending STOP");
          heading_pipeline_.abort();
          heading_pipeline_inhibited_.store(true);
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            limited_vx_ = 0.0;
          }
          send_protocol5_heading_frame(ControlMode::Stop, 0.0, 0.0, true,
            static_cast<uint16_t>(valid_ms_));
        }
        send_protocol5_commands(now);
        return;
      }
      std::lock_guard<std::mutex> lock(command_mutex_);
      limited_vx_ = 0.0;
      limited_wz_ = 0.0;
    }
    if (protocol5_runtime_ && !p6_ &&
        washbot::protocol5_mode_rebuild_requires_stop(protocol5_runtime_->snapshot()))
    {
      mode = ControlMode::Stop;
      velocity_x = 0.0;
      velocity_z = 0.0;
    }
    send_control_frame(mode, velocity_x, velocity_z, mode != ControlMode::Velocity);
    send_protocol5_commands(now);
  }

  void send_control_frame(
    ControlMode mode, double velocity_x, double velocity_z, bool braking)
  {
    if (protocol5_runtime_ && !protocol5_device_info_admitted()) {
      if (mode != ControlMode::Stop) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Protocol 5 DEVICE_INFO admission closed; replacing control mode %u with STOP",
          static_cast<unsigned int>(mode));
      }
      mode = ControlMode::Stop;
      velocity_x = 0.0;
      velocity_z = 0.0;
      braking = true;
    }
    if (mode != ControlMode::Velocity) {
      velocity_x = 0.0;
      velocity_z = 0.0;
    }
    if (p6_) {
      send_protocol6_motion(mode,velocity_x,velocity_z);
      return; // P6 NEVER reaches legacy vx+wz encoder, including STOP.
    }
    if (protocol5_runtime_) {
      // Until a validated heading request supplies the separate send path,
      // no legacy velocity can be interpreted as an absolute target.
      if (mode == ControlMode::Velocity) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Rejected legacy P5 velocity frame; forcing STOP");
        mode = ControlMode::Stop;
      }
      send_protocol5_heading_frame(mode, 0.0, 0.0, braking,
        static_cast<uint16_t>(valid_ms_));
      return;
    }
    washbot::protocol4::CmdVel command;
    command.session_id = session_id_.load();
    command.vx_mm_s = to_scaled_i16(velocity_x, 1000.0);
    command.wz_mrad_s = to_scaled_i16(velocity_z, 1000.0);
    command.valid_ms = static_cast<uint16_t>(valid_ms_);
    command.mode = mode;
    command.flags = washbot::protocol4::kFlagCommandValid;
    if (autonomous_mode_) {
      command.flags |= washbot::protocol4::kFlagAutonomousMode;
    }
    if (braking && active_brake_on_stop_) {
      command.flags |= washbot::protocol4::kFlagActiveBrakeRequest;
    }

    const uint16_t sequence = tx_sequences_.next(
      static_cast<uint8_t>(MessageType::CmdVel));
    last_tx_seq_.store(sequence);
    const std::vector<uint8_t> frame =
      washbot::protocol4::encode_cmd_vel(
      sequence, command,
      static_cast<uint16_t>(profile_.valid_ms_min),
      static_cast<uint16_t>(profile_.valid_ms_max));
    if (debug_raw_frames_) {
      const uint16_t frame_crc = static_cast<uint16_t>(frame[frame.size() - 2U]) |
        static_cast<uint16_t>(static_cast<uint16_t>(frame[frame.size() - 1U]) << 8U);
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "Protocol TX CMD_VEL type=0x01 seq=%u session_id=%u vx=%dmm/s "
        "wz=%dmrad/s valid_ms=%u mode=%u flags=0x%02X CRC=0x%04X frame=%s",
        static_cast<unsigned int>(sequence),
        static_cast<unsigned int>(command.session_id),
        static_cast<int>(command.vx_mm_s),
        static_cast<int>(command.wz_mrad_s),
        static_cast<unsigned int>(command.valid_ms),
        static_cast<unsigned int>(command.mode),
        static_cast<unsigned int>(command.flags),
        static_cast<unsigned int>(frame_crc),
        hex_bytes(frame).c_str());
    }
    if (write_frame(frame)) {
      ++tx_frames_;
      if (protocol44_control_mode_) {
        protocol44_control_mode_->on_cmd_sent(mode, sequence);
      }
      if (protocol44_session_) {
        apply_protocol44_transition(protocol44_session_->on_cmd_sent(
            command.session_id, sequence, mode));
      } else if (protocol5_runtime_) {
        apply_protocol5_transition(protocol5_runtime_->on_cmd_sent(
            command.session_id, sequence, mode));
      }
    } else {
      ++tx_failures_;
      if (protocol44_session_) {
        apply_protocol44_transition(protocol44_session_->on_timeout(
            washbot::Protocol44TimeoutSource::Transport));
      } else if (protocol5_runtime_) {
        apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
      } else {
        session_ready_.store(false);
        invalidate_motion_command(true);
      }
    }
  }

  bool send_protocol5_heading_frame(
    ControlMode mode, double vx_mps, double heading_rad, bool braking,
    uint16_t validity_ms, uint16_t *sent_sequence = nullptr,
    uint16_t *sent_session = nullptr, const std::function<bool()> &send_guard = {},
    int64_t *sent_started_ns = nullptr)
  {
    washbot::protocol5::HeadingCommand command;
    command.session_id = session_id_.load();
    command.vx_mm_s = to_scaled_i16(vx_mps, 1000.0);
    command.heading_mrad = to_scaled_i16(heading_rad, 1000.0);
    command.valid_ms = validity_ms;
    command.mode = mode;
    command.flags = washbot::protocol4::kFlagCommandValid;
    if (autonomous_mode_) {
      command.flags |= washbot::protocol4::kFlagAutonomousMode;
    }
    if (braking && active_brake_on_stop_) {
      command.flags |= washbot::protocol4::kFlagActiveBrakeRequest;
    }
    const uint16_t sequence = tx_sequences_.next(
      static_cast<uint8_t>(MessageType::CmdVel));
    last_tx_seq_.store(sequence);
    const auto frame = washbot::protocol5::encode_heading_command(sequence, command);
    if (debug_raw_frames_) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "P5 TX CMD_VEL seq=%u session=%u vx=%dmm/s heading=%dmrad validity=%ums mode=%u",
        static_cast<unsigned int>(sequence),
        static_cast<unsigned int>(command.session_id),
        static_cast<int>(command.vx_mm_s), static_cast<int>(command.heading_mrad),
        static_cast<unsigned int>(command.valid_ms),
        static_cast<unsigned int>(command.mode));
    }
    // Record the instant before I/O: the MCU cannot accept this command
    // before that point, even if a response races with write_frame returning.
    const int64_t send_started_ns = steady_now_ns();
    bool guard_rejected = false;
    if (write_frame(frame, send_guard, &guard_rejected)) {
      ++tx_frames_;
      if (!protocol5_command_echo_window_.record_sent(
          command.session_id, sequence, send_started_ns, mode == ControlMode::Stop)) {
        apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
        return false;
      }
      apply_protocol5_transition(protocol5_runtime_->on_cmd_sent(
          command.session_id, sequence, mode));
      if (sent_sequence != nullptr) {
        *sent_sequence = sequence;
      }
      if (sent_session != nullptr) {
        *sent_session = command.session_id;
      }
      if (sent_started_ns != nullptr) {
        *sent_started_ns = send_started_ns;
      }
      return true;
    }
    if (!guard_rejected) {
      ++tx_failures_;
      apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
    }
    return false;
  }

  void send_protocol5_commands(SteadyClock::time_point now)
  {
    if (!protocol5_mode_state_ || !protocol5_runtime_) {
      return;
    }
    if (!protocol5_device_info_admitted()) {
      return;
    }
    const auto actions = protocol5_mode_state_->on_tick(now);
    for (auto action : actions) {
      std::vector<uint8_t> frame;
      uint16_t sequence = 0U;
      if (action.kind == washbot::Protocol5CommandKind::Mode) {
        sequence = action.request_sequence;
        if (sequence == 0U) {
          sequence = tx_sequences_.next(
            static_cast<uint8_t>(MessageType::ModeCommand));
          if (sequence == 0U) {
            sequence = tx_sequences_.next(
              static_cast<uint8_t>(MessageType::ModeCommand));
          }
          action.request_sequence = sequence;
        }
        washbot::protocol5::ModeCommand command;
        command.session_id = action.session_id;
        command.mode = action.mode;
        frame = washbot::protocol5::encode_mode_command(sequence, command);
      } else {
        sequence = action.request_sequence;
        if (sequence == 0U) {
          sequence = tx_sequences_.next(
            static_cast<uint8_t>(MessageType::CameraCommand));
          if (sequence == 0U) {
            sequence = tx_sequences_.next(
              static_cast<uint8_t>(MessageType::CameraCommand));
          }
          action.request_sequence = sequence;
        }
        washbot::protocol5::CameraCommand command;
        command.session_id = action.session_id;
        command.target = action.camera_target;
        frame = washbot::protocol5::encode_camera_command(sequence, command);
      }

      const bool sent = write_frame(frame);
      protocol5_mode_state_->on_send_result(action, sent, now);
      if (sent) {
        ++tx_frames_;
        if (action.kind == washbot::Protocol5CommandKind::Mode) {
          ++mode_command_tx_frames_;
        } else {
          ++camera_command_tx_frames_;
        }
        if (debug_raw_frames_) {
          RCLCPP_INFO(
            this->get_logger(),
            "Protocol 5 TX %s seq=%u session_id=%u value=%u frame=%s",
            action.kind == washbot::Protocol5CommandKind::Mode ?
            "MODE_COMMAND" : "CAMERA_COMMAND",
            static_cast<unsigned int>(sequence),
            static_cast<unsigned int>(action.session_id),
            static_cast<unsigned int>(
              action.kind == washbot::Protocol5CommandKind::Mode ?
              static_cast<uint8_t>(action.mode) :
              static_cast<uint8_t>(action.camera_target)),
            hex_bytes(frame).c_str());
        }
        continue;
      }

      ++tx_failures_;
      apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
      break;
    }
  }

  void apply_protocol44_transition(
    const washbot::Protocol44SessionTransition &transition)
  {
    if (!protocol44_session_) {
      return;
    }
    const auto snapshot = protocol44_session_->snapshot();
    session_id_.store(snapshot.session_id);
    session_ready_.store(
      snapshot.state == washbot::Protocol44SessionState::Ready);
    if (transition.invalidate_command && protocol44_control_mode_) {
      protocol44_control_mode_->on_session_invalidated();
    }
    if (transition.boot_changed) {
      boot_generation_.fetch_add(1U);
    }
    if (transition.invalidate_command) {
      invalidate_motion_command(true);
    }
    if (transition.cancel_maintenance && maintenance_manager_) {
      maintenance_manager_->cancel(transition.reason);
    }
    if (transition.invalidate_command || transition.cancel_maintenance ||
        transition.boot_changed)
    {
      context_condition_.notify_all();
    }
    if (transition.state_changed) {
      RCLCPP_INFO(
        this->get_logger(), "Protocol 4.4 session %s -> %s: %s",
        washbot::protocol44_session_state_name(transition.previous),
        washbot::protocol44_session_state_name(transition.current),
        transition.reason.c_str());
    }
    if (transition.state_changed || transition.invalidate_command ||
        transition.boot_changed)
    {
      publish_base_link_state(__func__);
    }
  }

  void reset_protocol5_sequence_type(MessageType message_type)
  {
    const auto type = static_cast<uint8_t>(message_type);
    std::lock_guard<std::mutex> lock(protocol5_sequence_mutex_);
    for (auto it = protocol5_rx_sequences_.begin(); it != protocol5_rx_sequences_.end();) {
      if (static_cast<uint8_t>(it->first & 0xFFU) == type) {
        protocol5_last_payloads_.erase(it->first);
        it = protocol5_rx_sequences_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void reset_protocol5_sequences()
  {
    std::lock_guard<std::mutex> lock(protocol5_sequence_mutex_);
    protocol5_rx_sequences_.clear();
    protocol5_last_payloads_.clear();
  }

  void apply_protocol5_transition(
    const washbot::Protocol5RuntimeTransition &transition)
  {
    if (!protocol5_runtime_) {
      return;
    }
    const auto snapshot = protocol5_runtime_->snapshot();
    if (spray_controller_ && (transition.session_changed || transition.boot_changed ||
      transition.cancel_maintenance || transition.invalidate_command)) {
      std::lock_guard<std::mutex> lock(spray_mutex_);
      spray_controller_->revoke("runtime_context_invalidated");
    }
    session_id_.store(snapshot.session_id);
    if (maintenance_manager_) {
      maintenance_manager_->set_protocol5_session(snapshot.session_id);
    }
    session_ready_.store(snapshot.communication_ready);
    synchronize_protocol5_mode_state(snapshot);
    if (protocol5_inertial_bridge_ &&
      (transition.state_changed &&
      transition.current == washbot::Protocol5CommunicationState::LinkLost))
    {
      protocol5_inertial_bridge_->reset_for_transport();
      synchronize_protocol5_inertial_availability(
        protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
    }
    if (transition.boot_changed) {
      boot_generation_.fetch_add(1U);
    }
    if (transition.invalidate_command) {
      invalidate_motion_command(true);
    }
    if (transition.cancel_maintenance && maintenance_manager_) {
      maintenance_manager_->cancel(transition.reason);
    }
    if (transition.invalidate_command || transition.cancel_maintenance ||
        transition.boot_changed)
    {
      context_condition_.notify_all();
    }
    if (transition.state_changed) {
      RCLCPP_INFO(
        this->get_logger(), "Protocol 5 communication %s -> %s: %s",
        washbot::protocol5_communication_state_name(transition.previous),
        washbot::protocol5_communication_state_name(transition.current),
        transition.reason.c_str());
    }
    if (transition.state_changed || transition.invalidate_command ||
        transition.boot_changed)
    {
      publish_base_link_state(__func__);
    }
  }

  void synchronize_protocol5_mode_state(
    const washbot::Protocol5RuntimeSnapshot &snapshot)
  {
    if (!protocol5_mode_state_) {
      return;
    }
    protocol5_mode_state_->on_transport_available(
      transport_connected_.load());
    protocol5_mode_state_->on_session(
      snapshot.session_id,
      snapshot.have_boot_id ? snapshot.boot_id : 0U,
      snapshot.communication_ready,
      SteadyClock::now());
  }

  void synchronize_protocol5_inertial_availability(
    const washbot::Protocol5InertialSnapshot &inertial)
  {
    if (!protocol5_runtime_) {
      return;
    }
    const auto runtime = protocol5_runtime_->snapshot();
    bool changed = false;
    if (runtime.imu_availability != inertial.imu.availability) {
      protocol5_runtime_->on_imu_availability(inertial.imu.availability);
      changed = true;
    }
    if (changed && base_link_state_pub_) {
      publish_base_link_state(__func__);
    }
  }

  void record_protocol5_discard(
    washbot::Protocol5DiscardedFrameReason reason)
  {
    if (protocol5_runtime_) {
      protocol5_runtime_->on_frame_discarded(reason);
    }
  }

  bool protocol5_device_info_admitted()
  {
    if (!protocol5_runtime_) {
      return true;
    }
    int64_t last_valid_ns = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_valid_ns = last_device_info_ns_;
    }
    if (!protocol5_device_info_admitted_.load()) {
      return false;
    }
    const int64_t timeout_ns =
      static_cast<int64_t>(device_info_timeout_ms_) * 1000000LL;
    if (last_valid_ns <= 0 || steady_now_ns() - last_valid_ns >= timeout_ns) {
      protocol5_revoke_device_info("DEVICE_INFO timeout", true);
      return false;
    }
    return true;
  }

  bool protocol5_device_info_has_capability(uint32_t capability_mask)
  {
    if (!protocol5_device_info_admitted()) {
      return false;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    return (latest_device_info_.capability_bits & capability_mask) ==
           capability_mask;
  }

  void protocol5_revoke_device_info(
    const std::string &reason, bool preserve_mode_request = false)
  {
    if (!protocol5_runtime_) {
      return;
    }
    const bool was_admitted = protocol5_device_info_admitted_.exchange(false);
    bool had_timestamp = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      had_timestamp = have_device_info_ || last_device_info_ns_ > 0;
      have_device_info_ = false;
      last_device_info_ns_ = 0;
    }
    invalidate_motion_command(true);
    if (protocol5_mode_state_) {
      protocol5_mode_state_->on_communication_lost();
      protocol5_mode_state_->clear_requests_for_admission(
        preserve_mode_request);
    }
    if (was_admitted || had_timestamp) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Protocol 5 DEVICE_INFO admission revoked: %s; only STOP is permitted",
        reason.c_str());
      send_control_frame(ControlMode::Stop, 0.0, 0.0, true);
    } else {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Protocol 5 DEVICE_INFO not admitted: %s; only STOP is permitted",
        reason.c_str());
    }
  }

  void update_protocol5_admission()
  {
    if (protocol5_runtime_) {
      (void)protocol5_device_info_admitted();
    }
  }

  bool ensure_transport_open_locked()
  {
    if ((transport_ == "serial" && serial_.is_open()) ||
        (transport_ == "udp" && udp_.is_open()))
    {
      transport_connected_.store(true);
      return true;
    }
    if (SteadyClock::now() < next_reconnect_time_) {
      return false;
    }

    bool opened = false;
    if (transport_ == "serial") {
      opened = serial_.open_port(serial_port_, baudrate_);
      last_transport_error_ = serial_.last_error();
    } else {
      opened = udp_.open_port(
        local_ip_, local_port_, mcu_ip_, mcu_port_,
        verify_mcu_ip_ ||
        (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5),
        verify_mcu_port_ ||
        (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5));
      last_transport_error_ = udp_.last_error();
    }
    if (opened) {
      transport_connected_.store(true);
      reconnect_delay_ = 500ms;
      ++reconnect_successes_;
      RCLCPP_INFO(this->get_logger(), "Opened %s transport", transport_.c_str());
      return true;
    }

    transport_connected_.store(false);
    ++reconnect_attempts_;
    next_reconnect_time_ = SteadyClock::now() + reconnect_delay_;
    reconnect_delay_ = std::min(reconnect_delay_ * 2, std::chrono::milliseconds(5000));
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Unable to open %s transport: %s", transport_.c_str(),
      last_transport_error_.c_str());
    return false;
  }

  void mark_transport_error_locked(const std::string &message)
  {
    last_transport_error_ = message;
    serial_.close_port();
    udp_.close_port();
    transport_connected_.store(false);
    next_reconnect_time_ = SteadyClock::now() + reconnect_delay_;
    reconnect_delay_ = std::min(reconnect_delay_ * 2, std::chrono::milliseconds(5000));
  }

  bool write_frame(
    const std::vector<uint8_t> &frame, const std::function<bool()> &send_guard = {},
    bool *guard_rejected = nullptr)
  {
    std::lock_guard<std::mutex> lock(transport_mutex_);
    const auto allowed = [&]() {
        if (send_guard && !send_guard()) {
          if (guard_rejected != nullptr) {
            *guard_rejected = true;
          }
          return false;
        }
        return true;
      };
    if (!allowed() || !ensure_transport_open_locked() || !allowed()) {
      return false;
    }
    bool success = false;
    if (transport_ == "serial") {
      success = serial_.write_all(frame, 20);
      if (!success) {
        mark_transport_error_locked(serial_.last_error());
      }
    } else {
      success = udp_.write_frame(frame);
      if (!success) {
        mark_transport_error_locked(udp_.last_error());
      }
    }
    return success;
  }

  IoResult read_transport(std::vector<uint8_t> &data, bool &datagram)
  {
    std::lock_guard<std::mutex> lock(transport_mutex_);
    data.clear();
    datagram = transport_ == "udp";
    if (!ensure_transport_open_locked()) {
      return IoResult::Timeout;
    }
    IoResult result = IoResult::Timeout;
    if (transport_ == "serial") {
      result = serial_.read_some(data, 2);
      if (result == IoResult::Error) {
        mark_transport_error_locked(serial_.last_error());
      }
    } else {
      result = udp_.read_packet(data, 2);
      if (result == IoResult::Error) {
        mark_transport_error_locked(udp_.last_error());
      }
    }
    return result;
  }

  void read_loop()
  {
    while (running_.load()) {
      std::vector<uint8_t> data;
      bool datagram = false;
      const IoResult result = read_transport(data, datagram);
      if (result == IoResult::Ignored) {
        ++unexpected_udp_sources_;
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Discarded UDP datagram from unexpected MCU source; expected %s:%d",
          mcu_ip_.c_str(), mcu_port_);
        std::this_thread::sleep_for(1ms);
        continue;
      }
      if (result != IoResult::Data) {
        // Give the 50 Hz writer a fair chance to acquire transport_mutex_.
        // Without this yield a continuously empty nonblocking port can starve TX.
        std::this_thread::sleep_for(1ms);
        continue;
      }

      if (debug_raw_frames_) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 500,
          "Protocol RX %s (%zu bytes): %s",
          datagram ? "UDP datagram" : "serial bytes", data.size(),
          hex_bytes(data).c_str());
      }

      if (datagram) {
        if (protocol5_runtime_ && !p6_) {
          using washbot::protocol5::BenchTraceResult;
          const auto trace = washbot::protocol5::classify_bench_trace(data);
          if (trace != BenchTraceResult::NotTrace) {
            if (trace == BenchTraceResult::Valid) {
              ++bench_trace_frames_;
            } else {
              ++invalid_datagrams_;
              if (trace == BenchTraceResult::InvalidCrc) {
                ++udp_crc_errors_;
                record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::Crc);
              } else if (trace == BenchTraceResult::InvalidLength) {
                ++udp_length_errors_;
                record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::Length);
              } else if (trace == BenchTraceResult::UnsupportedVersion) {
                ++udp_version_errors_;
              } else {
                ++invalid_payload_frames_;
                record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
              }
            }
            // A private bench trace cannot refresh link/sensor freshness or
            // provide command acknowledgement and motion permission.
            continue;
          }
        }
        Frame frame;
        const auto error = p6_ ? washbot::protocol4::decode_envelope(data, frame) : washbot::protocol5_interfaces_enabled(profile_) ?
          washbot::protocol5::decode_datagram(data, frame) :
          washbot::protocol4::decode_datagram(data, frame);
        if (error != washbot::protocol4::DecodeError::None) {
          ++invalid_datagrams_;
          if (error == washbot::protocol4::DecodeError::CrcMismatch) {
            ++udp_crc_errors_;
            record_protocol5_discard(
              washbot::Protocol5DiscardedFrameReason::Crc);
          } else if (error == washbot::protocol4::DecodeError::UnsupportedVersion) {
            ++udp_version_errors_;
          } else if (
            error == washbot::protocol4::DecodeError::TooShort ||
            error == washbot::protocol4::DecodeError::PayloadTooLarge ||
            error == washbot::protocol4::DecodeError::LengthMismatch)
          {
            ++udp_length_errors_;
            record_protocol5_discard(
              washbot::Protocol5DiscardedFrameReason::Length);
          } else {
            record_protocol5_discard(
              washbot::Protocol5DiscardedFrameReason::UnknownType);
          }
          continue;
        }
        last_valid_protocol_rx_ns_.store(steady_now_ns());
        handle_frame(frame);
        continue;
      }

      std::vector<Frame> frames;
      {
        std::lock_guard<std::mutex> lock(parser_mutex_);
        stream_parser_.append(data);
        Frame frame;
        while (stream_parser_.next(frame)) {
          frames.push_back(std::move(frame));
        }
      }
      for (const auto &frame : frames) {
        last_valid_protocol_rx_ns_.store(steady_now_ns());
        handle_frame(frame);
      }
    }
  }

  void handle_frame(const Frame &frame)
  {
    if (p6_ && static_cast<uint8_t>(frame.type)==washbot::protocol6::kHeadingState) {
      handle_protocol6_heading(frame);return;
    }
    if (static_cast<uint8_t>(frame.type) == 0x15U) {
      handle_spray_state(frame);
      return;
    }
    switch (frame.type) {
      case MessageType::BaseState:
        handle_base_state(frame);
        return;
      case MessageType::UltrasonicState:
        handle_ultrasonic_state(frame);
        return;
      case MessageType::DeviceInfo:
        handle_device_info(frame);
        return;
      case MessageType::SystemState:
        handle_system_state(frame);
        return;
      case MessageType::ImuState:
        handle_imu_state(frame);
        return;
      case MessageType::ParamReport:
      case MessageType::Ack:
      case MessageType::Nack:
      {
        if ((profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol44 &&
          profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol5) ||
            !maintenance_manager_)
        {
          ++undefined_response_frames_;
          return;
        }
        bool codec_valid = false;
        uint8_t response_request_type = 0U;
        uint16_t response_context_id = 0U;
        uint16_t response_request_seq = 0U;
        bool response_accepted = false;
        if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
          if (frame.type == MessageType::ParamReport) {
            washbot::protocol5::ParamReport report;
            codec_valid =
              washbot::protocol5::decode_param_report(frame, report) ==
              washbot::protocol5::PayloadDecodeError::None;
          } else {
            washbot::protocol5::TransactionResponse response;
            codec_valid =
              washbot::protocol5::decode_transaction_response(frame, response) ==
              washbot::protocol5::PayloadDecodeError::None;
            if (codec_valid) {
              response_request_type = response.request_type;
              response_context_id = response.context_id;
              response_request_seq = response.request_seq;
              response_accepted =
                response.result_code == washbot::protocol5::ResultCode::Accepted;
            }
          }
        } else if (frame.type == MessageType::ParamReport) {
          washbot::protocol4::ParamReport report;
          codec_valid = washbot::protocol4::decode_param_report(frame, report);
        } else {
          washbot::protocol4::MaintenanceResponse response;
          codec_valid = washbot::protocol4::decode_maintenance_response(frame, response);
        }
        if (!codec_valid) {
          ++invalid_payload_frames_;
          record_protocol5_discard(
            washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
          return;
        }
        if (!accept_sequence(frame.type, frame.seq, &frame.payload)) {
          ++unexpected_maintenance_responses_;
          return;
        }
        if (spray_controller_ && response_request_type == 0x15U &&
          frame.type != MessageType::ParamReport) {
          washbot::protocol5::TransactionResponse response;
          washbot::protocol5::decode_transaction_response(frame, response);
          update_spray(false);
          {
            std::lock_guard<std::mutex> lock(spray_mutex_);
            spray_controller_->response(response, frame.type == MessageType::Ack, SteadyClock::now());
          }
          update_spray(false);
          return;
        }
        if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
            frame.type != MessageType::ParamReport &&
            (response_request_type == static_cast<uint8_t>(MessageType::ModeCommand) ||
             response_request_type == static_cast<uint8_t>(MessageType::CameraCommand))) {
          if (!protocol5_mode_state_ ||
              !protocol5_mode_state_->on_ack(
                response_request_type, response_request_seq, response_context_id,
                response_accepted)) {
            ++unexpected_maintenance_responses_;
          } else {
            ++maintenance_response_frames_;
            if (!p6_ && response_request_type == static_cast<uint8_t>(MessageType::ModeCommand)) {
              const auto runtime = protocol5_runtime_->snapshot();
              const auto mode = protocol5_mode_state_->snapshot().mode;
              if (runtime.have_boot_id && mode.command_session_id == runtime.session_id) {
                if (response_accepted && mode.acknowledged) {
                  protocol5_mode_causality_.acknowledge(runtime.boot_id, runtime.session_id,
                    mode.request_generation, steady_now_ns());
                } else {
                  protocol5_mode_causality_.invalidate(runtime.boot_id, runtime.session_id,
                    mode.request_generation);
                }
              }
            }
          }
        } else if (!maintenance_manager_ || !maintenance_manager_->handle_response(frame)) {
          ++unexpected_maintenance_responses_;
        } else {
          ++maintenance_response_frames_;
        }
        publish_maintenance_status();
        return;
      }
      default:
        ++unknown_type_frames_;
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::UnknownType);
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Ignoring unexpected protocol4 message type 0x%02X",
          static_cast<unsigned int>(frame.type));
    }
  }


  void handle_protocol6_heading(const Frame &frame) {
    if(frame.payload.size()!=28) return;
    using namespace washbot::protocol4::wire;const auto *p=frame.payload.data();
    const uint16_t boot=read_u16(p),session=read_u16(p+2);
    const uint32_t epoch=read_u32(p+4),stamp=read_u32(p+8);
    std::lock_guard<std::mutex> lock(p6_mutex_);
    const uint16_t delta=uint16_t(frame.seq-p6_rx_seq_);
    if(p6_have_echo_ && boot==p6_boot_ && (!delta || delta>=0x8000)) return;
    if(p6_have_echo_ && boot==p6_boot_ && int32_t(stamp-p6_stamp_)<=0) {
      p6_zero_valid_=false;p6_zero_pending_=false;p6_epoch_=0;return;
    }
    if(!boot || session!=session_id_.load() || p[24]>1 || p[25]>1 || read_u16(p+26)!=0 ||
       std::abs(int64_t(read_i32(p+12)))>100000000 || std::abs(int64_t(read_i32(p+16)))>100000000) return;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      if(!have_base_state_ || latest_base_state_.boot_id!=boot ||
         latest_base_state_.session_id_echo!=session || seconds_since(last_base_state_ns_)>.2 ||
         std::abs(int64_t(int32_t(stamp-latest_base_state_.stamp_ms)))>50) {
        p6_zero_valid_=false;p6_zero_pending_=false;p6_epoch_=0;p6_stopped_frames_=0;return;
      }
    }
    if(boot!=p6_boot_) {p6_zero_valid_=false;p6_zero_pending_=false;p6_stopped_frames_=0;}
    p6_boot_=boot;p6_rx_seq_=frame.seq;p6_stamp_=stamp;p6_have_echo_=true;
    p6_local_=double(read_i32(p+16))/1000.;p6_tracking_=p[24];
    p6_echo_ns_=steady_now_ns();
    if(p6_epoch_ && epoch==p6_epoch_ && p[25] && protocol5_device_info_admitted()) {
      p6_zero_valid_=true;p6_zero_pending_=false;
    } else if(p6_zero_valid_) {p6_zero_valid_=false;p6_epoch_=0;}
    {std::lock_guard<std::mutex> state_lock(state_mutex_);
      p6_stopped_frames_=have_base_state_ && !p6_tracking_ && latest_base_state_.control_mode!=1 &&
        std::abs(int(latest_base_state_.vx_actual_mm_s))<=10 &&
        std::abs(int(latest_base_state_.wz_actual_mrad_s))<=15 ? std::min(p6_stopped_frames_+1,65535) : 0;}
    washbot_msgs::msg::HeadingState state;
    state.header.stamp=lower_clock_.map(boot,stamp,this->now());state.header.frame_id=base_frame_;
    state.frame_seq=frame.seq;state.boot_id=boot;state.session_id_echo=session;state.epoch_echo=epoch;state.stamp_ms=stamp;
    state.target_heading_mrad=read_i32(p+12);state.actual_heading_mrad=read_i32(p+16);
    state.cmd_seq_echo=read_u16(p+20);state.cmd_age_ms=read_u16(p+22);
    state.tracking_active=p6_tracking_;state.mcu_zero_valid=p[25];state.host_zero_valid=p6_zero_valid_;
    state.identity_admitted=protocol5_device_info_admitted();state.stopped_frames=p6_stopped_frames_;
    p6_heading_pub_->publish(state);
  }

  void send_protocol6_motion(ControlMode mode,double v,double w) {
    std::lock_guard<std::mutex> lock(p6_mutex_);
    const bool fresh=p6_have_echo_ && seconds_since(p6_echo_ns_)<=.2;
    if(!fresh || !transport_connected_.load() || !protocol5_device_info_admitted()) {
      p6_zero_valid_=false;p6_zero_pending_=false;p6_epoch_=0;
    }
    if(p6_zero_pending_ && fresh && p6_stopped_frames_>=3) {
      write_frame(washbot::protocol6::reference(tx_sequences_.next(0x61),session_id_.load(),p6_boot_,p6_epoch_));
    }
    if(!p6_zero_valid_ && mode==ControlMode::Velocity) mode=ControlMode::QuickStop;
    auto command=washbot::protocol6::from_twist(session_id_.load(),p6_boot_,p6_epoch_,p6_local_,v,w,
      max_vx_,max_wz_,static_cast<uint8_t>(mode),valid_ms_);
    command.flags=autonomous_mode_ ? 7 : 5;
    const uint16_t seq=tx_sequences_.next(0x62);last_tx_seq_.store(seq);
    if(write_frame(washbot::protocol6::encode(seq,command))) {
      ++tx_frames_;
      // Preserve the shared runtime's actual STOP/command echo ownership.
      apply_protocol5_transition(protocol5_runtime_->on_cmd_sent(session_id_.load(),seq,
        static_cast<ControlMode>(command.mode)));
    } else {++tx_failures_;p6_zero_valid_=false;p6_epoch_=0;apply_protocol5_transition(protocol5_runtime_->on_transport_lost());}
    std_msgs::msg::String status;
    status.data="{\"profile\":6,\"peer_profile\":"+std::to_string(p6_peer_profile_.load())+
      ",\"block_reason\":\""+(protocol5_device_info_admitted()?std::string(""):std::string("P6_identity_or_capabilities_missing"))+"\",\"identity_admitted\":"+std::string(protocol5_device_info_admitted()?"true":"false")+
      ",\"fresh\":"+(fresh?"true":"false")+",\"zero_valid\":"+(p6_zero_valid_?"true":"false")+
      ",\"epoch\":"+std::to_string(p6_epoch_)+",\"boot\":"+std::to_string(p6_boot_)+
      ",\"session\":"+std::to_string(session_id_.load())+",\"local_yaw\":"+std::to_string(p6_local_)+
      ",\"tracking\":"+(p6_tracking_?"true":"false")+",\"stopped_frames\":"+std::to_string(p6_stopped_frames_)+
      ",\"explicit_override\":"+std::to_string(p6_control_override_.load())+
      ",\"sent_mode\":"+std::to_string(command.mode)+",\"safe_v\":"+std::to_string(v)+",\"safe_w\":"+std::to_string(w)+
      ",\"session_ready\":"+(session_ready_.load()?"true":"false")+
      ",\"command_fresh\":"+(p6_command_fresh_.load()?"true":"false")+
      ",\"motion_eligible\":"+(p6_motion_eligible_.load()?"true":"false")+
      ",\"motion_inhibited\":"+(protocol5_runtime_->snapshot().motion_inhibited?"true":"false")+"}";
    p6_status_pub_->publish(status);
  }

  void handle_device_info(const Frame &frame)
  {
    if (!washbot::protocol5_interfaces_enabled(profile_) || !device_info_pub_) {
      ++unknown_type_frames_;
      return;
    }
    washbot::protocol5::DeviceInfo info;
    Frame identity_frame=frame;
    if(p6_) {
      p6_peer_profile_.store(frame.payload.empty()?0:frame.payload[0]);
      if(frame.payload.size()!=15 || frame.payload[0]!=6 || frame.payload[1]!=0 ||
         (washbot::protocol4::wire::read_u32(frame.payload.data()+7) & washbot::protocol6::kCapabilities)!=washbot::protocol6::kCapabilities) {
        protocol5_revoke_device_info("P6 required: peer profile/capabilities mismatch (P5 rejected)");
        std::lock_guard<std::mutex> lock(p6_mutex_);p6_zero_valid_=false;p6_zero_pending_=false;p6_epoch_=0;return;
      }
      // Internal shared P5 sensor/runtime API; public p6_status retains wire identity.
      identity_frame.payload[0]=5;
    }
    const auto decode_error = washbot::protocol5::decode_device_info(identity_frame, info);
    if (decode_error != washbot::protocol5::PayloadDecodeError::None)
    {
      ++invalid_payload_frames_;
      if (decode_error == washbot::protocol5::PayloadDecodeError::InvalidLength) {
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::Length);
      } else {
        protocol5_revoke_device_info("DEVICE_INFO profile mismatch");
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      }
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Discarded invalid Protocol 5 DEVICE_INFO payload: %s",
        washbot::protocol5::payload_decode_error_name(decode_error));
      return;
    }
    if (!protocol5_device_info_admitted_.load()) {
      reset_protocol5_sequence_type(MessageType::DeviceInfo);
    }
    uint16_t device_boot_context = 0U;
    if (protocol5_runtime_) {
      const auto runtime = protocol5_runtime_->snapshot();
      device_boot_context = runtime.have_boot_id ? runtime.boot_id : 0U;
    }
    if (!accept_sequence(
        MessageType::DeviceInfo, frame.seq, &frame.payload, 0U,
        device_boot_context)) {
      return;
    }
    const bool identity_valid =
      info.firmware_major == device_info_required_firmware_major_ &&
      info.firmware_minor == device_info_required_firmware_minor_ &&
      info.firmware_patch == device_info_required_firmware_patch_ &&
      (info.capability_bits & device_info_required_capability_mask_) ==
      device_info_required_capability_mask_ &&
      (device_info_required_hardware_revision_ == 0U ||
      info.hardware_revision == device_info_required_hardware_revision_);
    if (!identity_valid) {
      protocol5_revoke_device_info("DEVICE_INFO identity/version/capability mismatch");
    } else {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_device_info_ = info;
        have_device_info_ = true;
        last_device_info_ns_ = steady_now_ns();
      }
      protocol5_device_info_admitted_.store(true);
      if (protocol5_runtime_) {
        synchronize_protocol5_mode_state(protocol5_runtime_->snapshot());
      }
    }
    auto public_info=info;if(p6_)public_info.protocol_profile_major=6;
    device_info_pub_->publish(washbot::make_device_info_message(frame.seq, public_info));
    ++device_info_frames_;
  }

  void handle_system_state(const Frame &frame)
  {
    if (!washbot::protocol5_interfaces_enabled(profile_) || !system_state_pub_) {
      ++unknown_type_frames_;
      return;
    }
    washbot::protocol5::SystemState state;
    if (washbot::protocol5::decode_system_state(frame, state) !=
      washbot::protocol5::PayloadDecodeError::None)
    {
      ++invalid_payload_frames_;
      record_protocol5_discard(
        washbot::Protocol5DiscardedFrameReason::UnknownEnum);
      return;
    }
    const auto arrival = this->now();
    const auto steady_arrival = SteadyClock::now();
    bool protocol5_boot_changed = false;
    bool protocol5_stamp_rollback = false;
    if (protocol5_runtime_) {
      const auto runtime = protocol5_runtime_->snapshot();
      if (runtime.have_boot_id && runtime.boot_id != state.boot_id) {
        protocol5_boot_changed = true;
        rx_sequences_.reset_all();
        reset_protocol5_sequences();
      }
    }
    if (!accept_sequence(
        MessageType::SystemState, frame.seq, &frame.payload,
        state.session_id_echo, state.boot_id)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (protocol5_boot_changed) {
        have_system_stamp_ = false;
      }
      if (have_system_stamp_) {
        const uint32_t delta = state.stamp_ms - system_stamp_ms_;
        protocol5_stamp_rollback = delta >= (uint32_t{1} << 31U);
      }
      if (protocol5_stamp_rollback) {
        have_system_stamp_ = false;
      } else {
        have_system_stamp_ = true;
        system_stamp_ms_ = state.stamp_ms;
        latest_system_state_ = state;
        have_system_state_ = true;
        last_system_state_ns_ = steady_now_ns();
      }
    }
    if (protocol5_stamp_rollback) {
      reset_protocol5_sequences();
      if (protocol5_runtime_) {
        apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
        protocol5_revoke_device_info("SYSTEM_STATE stamp rollback");
      }
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Protocol 5 SYSTEM_STATE stamp rolled back; rebuilding control session");
      return;
    }
    if (protocol5_runtime_) {
      apply_protocol5_transition(
        protocol5_runtime_->on_reliable_session_state(
          state.boot_id, state.session_id_echo));
    }
    if (protocol5_boot_changed) {
      protocol5_revoke_device_info("MCU boot_id changed");
    }
    if (protocol5_mode_state_ && protocol5_runtime_) {
      const auto observation = protocol5_mode_state_->on_system_state(
        frame.seq, state, SteadyClock::now());
      if (observation.actual_mode_changed) {
        RCLCPP_INFO(
          this->get_logger(),
          "Protocol 5 actual RobotMode changed %u -> %u; old Twist invalidated",
          static_cast<unsigned int>(observation.previous_mode),
          static_cast<unsigned int>(observation.current_mode));
      }
      const auto mode_snapshot = protocol5_mode_state_->snapshot();
      if (!p6_) {
        const auto &mode = mode_snapshot.mode;
        protocol5_mode_causality_.observe_system(
          state.boot_id, state.session_id_echo, mode.request_generation, state.stamp_ms,
          observation.accepted_for_current_context && mode.acknowledged && mode.echo_matches &&
          mode.command_session_id == state.session_id_echo &&
          state.state == washbot::protocol5::TaskState::Running);
      }
      // UDP may deliver the first matching SYSTEM_STATE before its MODE ACK.
      // Recheck the current confirmed state after ACK arrives; the runtime
      // completes only a pending transition, so this remains idempotent.
      if (observation.accepted_for_current_context &&
          mode_snapshot.mode.echo_matches &&
          mode_snapshot.mode.acknowledged &&
          (p6_ || protocol5_mode_causality_.confirmed(
            state.boot_id, state.session_id_echo, mode_snapshot.mode.request_generation)) &&
          protocol5_runtime_->on_mode_transition_complete(
            observation.mode_motion_authorized))
      {
        RCLCPP_INFO(
          this->get_logger(),
          "Protocol 5 RobotMode %u confirmed RUNNING in the rebuilt session",
          static_cast<unsigned int>(observation.current_mode));
        publish_base_link_state(__func__);
      }
    }
    if (protocol5_inertial_bridge_) {
      protocol5_inertial_bridge_->observe_clock_anchor(
        state.boot_id, state.stamp_ms, arrival.nanoseconds(), steady_arrival);
      synchronize_protocol5_inertial_availability(
        protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
    }
    system_state_pub_->publish(washbot::make_system_state_message(frame.seq, state));
    ++system_state_frames_;
  }

  // Compare a sensor's MCU timestamp with a recent, echo-bound BASE_STATE.
  // The causal echo age plus any timestamp lag bounds packet age without
  // synchronized clocks. It does not certify the physical measurement age.
  bool protocol5_sensor_source_admitted(uint32_t stamp_ms, int timeout_ms)
  {
    if (!protocol5_runtime_ || p6_) {
      return true;
    }
    if (timeout_ms <= 0) {
      return false;
    }
    const auto runtime = protocol5_runtime_->snapshot();
    const int64_t now_ns = steady_now_ns();
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!have_base_state_ || !runtime.have_boot_id ||
        latest_base_state_.boot_id != runtime.boot_id ||
        latest_base_state_.session_id_echo != runtime.session_id ||
        last_base_state_ns_ <= 0 || now_ns < last_base_state_ns_ ||
        now_ns - last_base_state_ns_ >= static_cast<int64_t>(state_timeout_ms_) * 1'000'000LL)
    {
      return false;
    }
    const auto comparison = washbot::protocol5::compare_source_stamps(
      stamp_ms, latest_base_state_.stamp_ms, timeout_ms, state_timeout_ms_);
    if (comparison != washbot::protocol5::SourceFreshness::Coherent) {
      return false;
    }
    const auto echo_age = protocol5_command_echo_window_.age_ns(
      runtime.session_id, latest_base_state_.cmd_seq_echo, now_ns);
    if (!echo_age.has_value()) {
      return false;
    }
    const uint32_t behind_ms = latest_base_state_.stamp_ms - stamp_ms;
    constexpr uint32_t kHalfCycle = uint32_t{1} << 31U;
    const int64_t lag_ns = behind_ms < kHalfCycle ?
      static_cast<int64_t>(behind_ms) * 1'000'000LL : 0;
    return *echo_age + lag_ns < static_cast<int64_t>(timeout_ms) * 1'000'000LL;
  }

  void handle_imu_state(const Frame &frame)
  {
    if (!protocol5_inertial_bridge_ || !imu_pub_ || !imu_raw_pub_) {
      ++unknown_type_frames_;
      return;
    }
    if (frame.payload.size() == washbot::protocol5::kImuStatePayloadSize &&
        (frame.payload[40] & 0xC0U) != 0U) {
      ++imu_reserved_status_frames_;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Protocol 5 IMU_STATE contains future reserved status bits; "
        "known status bits remain usable");
    }
    washbot::protocol5::ImuState state;
    if (washbot::protocol5::decode_imu_state(frame, state) !=
      washbot::protocol5::PayloadDecodeError::None)
    {
      ++invalid_payload_frames_;
      record_protocol5_discard(
        washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      return;
    }
    if (protocol5_runtime_) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_system_state_ ||
          seconds_since(last_system_state_ns_) * 1000.0 >=
          static_cast<double>(system_state_timeout_ms_)) {
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
        return;
      }
    }
    if (!protocol5_sensor_source_admitted(state.stamp_ms, imu_stale_threshold_ms_)) {
      ++protocol5_imu_source_rejected_;
      record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      protocol5_inertial_bridge_->reset_for_transport();
      synchronize_protocol5_inertial_availability(
        protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Rejected P5 IMU_STATE with untrusted source age");
      return;
    }
    uint16_t imu_session_context = 0U;
    uint16_t imu_boot_context = 0U;
    if (protocol5_runtime_) {
      const auto runtime = protocol5_runtime_->snapshot();
      imu_session_context = runtime.session_id;
      imu_boot_context = runtime.have_boot_id ? runtime.boot_id : 0U;
    }
    if (!accept_sequence(
        MessageType::ImuState, frame.seq, &frame.payload,
        imu_session_context, imu_boot_context)) {
      return;
    }

    const auto inertial_before = protocol5_inertial_bridge_->snapshot(SteadyClock::now());
    if (inertial_before.imu.have_last_frame) {
      const uint32_t delta = state.stamp_ms - inertial_before.imu.last_stamp_ms;
      if (delta >= (uint32_t{1} << 31U)) {
        protocol5_inertial_bridge_->reset_for_transport();
        reset_protocol5_sequences();
        if (protocol5_runtime_) {
          apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
          protocol5_revoke_device_info("IMU stamp rollback");
        }
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Protocol 5 IMU stamp rolled back; rebuilding control session");
        return;
      }
    }

    const auto event = protocol5_inertial_bridge_->on_imu(
      frame.seq, state, SteadyClock::now());
    synchronize_protocol5_inertial_availability(
      protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
    if (!event.imu.has_value()) {
      return;
    }

    const builtin_interfaces::msg::Time stamp = rclcpp::Time(
      event.imu->host_time_ns,
      this->get_clock()->get_clock_type());
    const auto raw_message = washbot::make_protocol5_imu_raw_message(
        event.imu.value(), stamp, imu_frame_,
        imu_angular_velocity_covariance_,
        imu_linear_acceleration_covariance_);
    const auto message = washbot::make_protocol5_imu_message(
        event.imu.value(), stamp, imu_frame_,
        imu_orientation_covariance_, imu_angular_velocity_covariance_,
        imu_linear_acceleration_covariance_);
    imu_raw_pub_->publish(raw_message);
    imu_pub_->publish(message);
    ++imu_raw_published_;
    ++imu_combined_published_;
  }

  bool accept_sequence(
    MessageType message_type, uint16_t sequence,
    const std::vector<uint8_t> *payload = nullptr,
    uint16_t session_context = 0U, uint16_t boot_context = 0U)
  {
    const auto type = static_cast<uint8_t>(message_type);
    if (protocol5_runtime_) {
      if (boot_context == 0U) {
        const auto runtime = protocol5_runtime_->snapshot();
        boot_context = runtime.have_boot_id ? runtime.boot_id : 0U;
        if (session_context == 0U) {
          session_context = runtime.session_id;
        }
      }
      const uint64_t key = static_cast<uint64_t>(type) |
        (static_cast<uint64_t>(session_context) << 8U) |
        (static_cast<uint64_t>(boot_context) << 24U);
      std::lock_guard<std::mutex> lock(protocol5_sequence_mutex_);
      auto &tracker = protocol5_rx_sequences_[key];
      const auto result = tracker.accept(sequence);
      if (result == washbot::SequenceTracker::Result::Duplicate) {
        if (payload != nullptr) {
          const auto it = protocol5_last_payloads_.find(key);
          if (it != protocol5_last_payloads_.end() && it->second != *payload) {
            ++seq_conflict_rx_frames_;
          }
        }
        ++duplicate_rx_frames_;
        return false;
      }
      if (result == washbot::SequenceTracker::Result::Old) {
        ++old_rx_frames_;
        return false;
      }
      if (payload != nullptr) {
        protocol5_last_payloads_[key] = *payload;
      }
      return true;
    }
    const auto result = rx_sequences_.accept(type, sequence);
    if (result == washbot::SequenceTracker::Result::Duplicate) {
      ++duplicate_rx_frames_;
      return false;
    }
    if (result == washbot::SequenceTracker::Result::Old) {
      ++old_rx_frames_;
      return false;
    }
    return true;
  }

  // A recent arrival cannot make an old MCU sample fresh. Compare the two
  // independently arriving streams in the same boot before accepting BASE.
  // Bind its accepted command echo to a recent host send as an additional
  // causal upper bound on telemetry age, including uniform stream delay.
  bool protocol5_base_source_admitted(const BaseState &state, int64_t now_ns)
  {
    if (!protocol5_runtime_ || p6_) {
      return true;
    }
    bool rejected = false;
    bool previously_had_base = false;
    const char *reason = "source_reference_unavailable";
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool system_recent = have_system_state_ && have_system_stamp_ &&
        last_system_state_ns_ > 0 && now_ns >= last_system_state_ns_ &&
        now_ns - last_system_state_ns_ <
        static_cast<int64_t>(system_state_timeout_ms_) * 1'000'000LL;
      if (!system_recent || latest_system_state_.boot_id != state.boot_id) {
        rejected = true;
        ++protocol5_base_reference_unavailable_;
      } else {
        using washbot::protocol5::SourceFreshness;
        const auto comparison = washbot::protocol5::compare_source_stamps(
          state.stamp_ms, latest_system_state_.stamp_ms,
          state_timeout_ms_, system_state_timeout_ms_);
        if (comparison != SourceFreshness::Coherent) {
          rejected = true;
          if (comparison == SourceFreshness::BaseBehind) {
            reason = "BASE_STATE_source_behind_SYSTEM_STATE";
            ++protocol5_base_source_behind_;
          } else if (comparison == SourceFreshness::SystemBehind) {
            reason = "SYSTEM_STATE_source_behind_BASE_STATE";
            ++protocol5_system_source_behind_;
          } else {
            reason = "ambiguous_source_timestamps";
            ++protocol5_base_reference_unavailable_;
          }
        }
      }
      if (!rejected &&
          (state.session_id_echo != session_id_.load() ||
          !protocol5_command_echo_window_.is_fresh(
            state.session_id_echo, state.cmd_seq_echo, now_ns, state_timeout_ms_)))
      {
        rejected = true;
        reason = "BASE_STATE_command_echo_unverified_or_expired";
        ++protocol5_base_echo_unverified_;
      }
      if (rejected && have_base_state_) {
        previously_had_base = true;
        have_base_state_ = false;
        stopped_frame_count_ = 0;
        startup_health_count_ = 0;
        session_ready_.store(false);
        if (profile_.enables_protocol42_odometry) {
          odometry_validator_->mark_state_timeout();
          latest_odometry_decision_ = {
            washbot::OdometryValidityState::Lost, false, false, false,
            "BASE_STATE_source_time_untrusted"};
        }
      }
    }
    if (!rejected) {
      return true;
    }
    record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
    if (previously_had_base) {
      // During an intentional mode/session rebuild, late old-session feedback
      // is discarded but must not create a second session while the MCU is
      // still accepting STOPs for the first new session. The odometry gate
      // remains closed until fresh feedback for that new session is validated.
      const auto current = protocol5_runtime_->snapshot();
      const bool old_session_during_mode_rebuild = current.mode_transition_pending &&
        (current.communication_state == washbot::Protocol5CommunicationState::EstablishingStop ||
         current.communication_state == washbot::Protocol5CommunicationState::Verifying) &&
        state.session_id_echo != current.session_id;
      if (!old_session_during_mode_rebuild) {
        apply_protocol5_transition(protocol5_runtime_->on_base_state_timeout());
      }
      apply_protocol5_transition(protocol5_runtime_->on_odom_availability(
          washbot::Protocol5SensorAvailability::Unavailable));
      publish_base_link_state(__func__);
      context_condition_.notify_all();
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejected P5 BASE_STATE: %s; no motion or stop evidence", reason);
    return false;
  }

  void handle_base_state(const Frame &frame)
  {
    BaseState state;
    const bool protocol5 = protocol5_runtime_ != nullptr;
    if (!washbot::protocol4::decode_base_state(frame, state) ||
        state.boot_id == 0U ||
        (!protocol5 && (state.control_mode > 3U || state.safety_state > 6U ||
        (state.status_flags & kReservedStatusMask) != 0U)))
    {
      ++invalid_payload_frames_;
      record_protocol5_discard(
        washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      return;
    }

    const auto arrival = this->now();
    const int64_t current_steady_ns = steady_now_ns();
    if (!protocol5_base_source_admitted(state, current_steady_ns)) {
      return;
    }
    bool boot_changed = false;
    bool protocol5_stamp_rollback = false;
    bool invalidate_command = false;
    bool became_ready = false;
    bool actual_stopped_confirmed = false;
    bool have_protocol44_transition = false;
    bool protocol44_cross_frame_coherent = true;
    bool protocol_stage_mismatch = false;
    washbot::Protocol44SessionTransition protocol44_transition;
    washbot::OdometryDecision odometry_decision;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      boot_changed = have_boot_id_ && state.boot_id != boot_id_;
      if (!have_boot_id_ || boot_changed) {
        have_boot_id_ = true;
        boot_id_ = state.boot_id;
        if (boot_changed && profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
          have_system_stamp_ = false;
        }
        rx_sequences_.reset_all();
        reset_protocol5_sequences();
        startup_health_count_ = 0;
        session_ready_.store(false);
        invalidate_command = true;
        if (boot_changed && profile_.kind ==
          washbot::ProtocolProfileKind::AdvancedProtocol44)
        {
          have_ultrasonic_state_ = false;
          ultrasonic_healthy_frame_count_ = 0;
          latest_ultrasonic_error_ = "waiting_for_post_boot_ultrasonic_state";
          latest_protocol44_semantic_valid_ = false;
          protocol44_ultrasonic_coherence_monitor_.reset();
          latest_protocol44_coherence_ = {};
        }
      }
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
          have_base_stamp_) {
        const uint32_t delta = state.stamp_ms - base_stamp_ms_;
        protocol5_stamp_rollback = delta >= (uint32_t{1} << 31U);
      }
      if (protocol5_stamp_rollback) {
        reset_protocol5_sequences();
      }
      const bool accepted = !profile_.enforce_state_sequence ||
        accept_sequence(
          MessageType::BaseState, state.frame_seq, &frame.payload,
          state.session_id_echo, state.boot_id);
      if (!accepted) {
        return;
      }

      if (profile_.requires_protocol41_invalid_odometry) {
        protocol_stage_mismatch =
          !washbot::protocol41_invalid_odometry_semantics(state);
        odometry_decision = {
          washbot::OdometryValidityState::Invalid, false, false, false,
          protocol_stage_mismatch ?
          "Protocol_4.1_stage_semantics_mismatch" :
          "Protocol_4.1_requires_ODOM_INVALID"};
      } else if (profile_.enables_protocol42_odometry) {
        odometry_decision = odometry_validator_->observe(state);
      } else {
        const bool odometry_valid =
          (state.status_flags & kStatusOdomInvalid) == 0U;
        odometry_decision = {
          odometry_valid ? washbot::OdometryValidityState::Valid :
          washbot::OdometryValidityState::Invalid,
          odometry_valid, false, false,
          odometry_valid ? "legacy_protocol4_odometry_valid" : "ODOM_INVALID"};
      }
      protocol_stage_mismatch_ = protocol_stage_mismatch;
      latest_odometry_decision_ = odometry_decision;

      latest_base_state_ = state;
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
        have_base_stamp_ = true;
        base_stamp_ms_ = state.stamp_ms;
      }
      ++base_state_generation_;
      have_base_state_ = true;
      last_base_state_ns_ = current_steady_ns;
      if (std::abs(static_cast<double>(state.vx_actual_mm_s) / 1000.0) <=
            stopped_linear_threshold_ &&
          std::abs(static_cast<double>(state.wz_actual_mrad_s) / 1000.0) <=
            stopped_angular_threshold_)
      {
        stopped_frame_count_ = std::min(stopped_frame_count_ + 1, 1000000);
      } else {
        stopped_frame_count_ = 0;
      }
      actual_stopped_confirmed =
        stopped_frame_count_ >= stopped_confirm_frames_;

      const uint32_t active_fault_flags =
        state.status_flags & kBasicFaultStatusMask;
      const bool active_safety_fault =
        state.safety_state == kSafetyFaultStop ||
        state.safety_state == kSafetyEstop;
      if (active_fault_flags != 0U || active_safety_fault) {
        if (!fault_latched_) {
          fault_latched_ = true;
          fault_first_ns_ = current_steady_ns;
          latched_fault_flags_ = 0U;
        }
        fault_last_ns_ = current_steady_ns;
        latched_fault_flags_ |= active_fault_flags;
        latched_fault_safety_state_ = state.safety_state;
      } else if (fault_latched_ &&
        static_cast<double>(current_steady_ns - fault_last_ns_) / 1.0e9 >=
          fault_latch_timeout_s_)
      {
        fault_latched_ = false;
        fault_first_ns_ = 0;
        fault_last_ns_ = 0;
        latched_fault_flags_ = 0U;
        latched_fault_safety_state_ = kSafetyNormal;
      }

      uint32_t startup_blocking_mask =
        profile_.kind == washbot::ProtocolProfileKind::BasicProtocol41 ?
        kStartupBlockingStatusMask & ~kStatusOdomInvalid :
        kStartupBlockingStatusMask;
      startup_blocking_mask = washbot::startup_blocking_mask_for_profile(
        profile_, startup_blocking_mask);
      if (profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 &&
          !autonomous_mode_)
      {
        // The 4.3 lower controller remains responsible for direction-aware
        // maintenance escape. Stale data is never exempted.
        startup_blocking_mask &= ~kStatusUltrasonicFault;
      }
      // Basic Protocol 4.1 may report DISABLED while STOP keeps motor output
      // off. A matching, fault-free DISABLED state proves the command session
      // is alive and permits a supervised VELOCITY request; the lower
      // controller remains authoritative for motor enable and applied speed.
      const bool basic_disabled =
        profile_.kind == washbot::ProtocolProfileKind::BasicProtocol41 &&
        state.safety_state == kSafetyDisabled;
      const bool protocol43_maintenance_obstacle =
        profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 &&
        !autonomous_mode_ &&
        state.safety_state == kSafetyObstacleStop;
      const bool protocol44_safe_state =
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
        (state.safety_state == kSafetyNormal ||
        state.safety_state == kSafetySpeedLimited ||
        (state.safety_state == kSafetyDisabled &&
        protocol44_control_mode_ &&
        protocol44_control_mode_->allows_disabled_state()));
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44) {
        const bool ultrasonic_recent_for_coherence =
          have_ultrasonic_state_ &&
          seconds_since(last_ultrasonic_state_ns_) * 1000.0 <= 250.0;
        const auto coherence_error =
          ultrasonic_recent_for_coherence &&
          latest_protocol44_semantic_valid_ ?
          washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
            state, latest_ultrasonic_state_) :
          washbot::protocol4::Protocol44UltrasonicCoherenceError::None;
        latest_protocol44_coherence_ =
          protocol44_ultrasonic_coherence_monitor_.observe(coherence_error);
        protocol44_cross_frame_coherent =
          !latest_protocol44_coherence_.confirmed;
        if (coherence_error !=
          washbot::protocol4::Protocol44UltrasonicCoherenceError::None)
        {
          latest_ultrasonic_error_ =
            latest_protocol44_coherence_.confirmed ?
            std::string("cross_frame_confirmed:") +
            washbot::protocol4::protocol44_ultrasonic_coherence_error_name(
              coherence_error) :
            std::string("cross_frame_pending:") +
            washbot::protocol4::protocol44_ultrasonic_coherence_error_name(
              coherence_error);
        } else if (latest_protocol44_semantic_valid_ &&
          ultrasonic_recent_for_coherence)
        {
          latest_ultrasonic_error_ = "none";
        }
      }
      const bool base_normal =
        (state.safety_state == kSafetyNormal || basic_disabled ||
        protocol43_maintenance_obstacle || protocol44_safe_state) &&
        (state.status_flags & startup_blocking_mask) == 0U &&
        protocol44_cross_frame_coherent &&
        !protocol_stage_mismatch &&
        (!profile_.enables_protocol42_odometry ||
        odometry_decision.publish_odometry);
      const double ultrasonic_recent_limit_ms =
        profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 ?
        static_cast<double>(ultrasonic_timeout_ms_) : 250.0;
      const bool ultrasonic_recent = have_ultrasonic_state_ &&
        seconds_since(last_ultrasonic_state_ns_) * 1000.0 <=
        ultrasonic_recent_limit_ms;
      const bool ultrasonic_obstacle =
        host_ultrasonic_interlock_.stop_mask() != 0U;
      const bool ultrasonic_all_channels_healthy =
        ultrasonic_healthy_frame_count_ >= ultrasonic_valid_frames_ &&
        latest_ultrasonic_valid_mask_ == kAllUltrasonicSensors &&
        latest_ultrasonic_fault_mask_ == 0U;
      const bool ultrasonic_normal = washbot::ultrasonic_session_acceptable(
        profile_, autonomous_mode_, ultrasonic_recent,
        ultrasonic_all_channels_healthy, ultrasonic_obstacle);

      if (protocol44_session_) {
        protocol44_transition =
          protocol44_session_->on_base_state(state, base_normal);
        have_protocol44_transition = true;
        const auto snapshot = protocol44_session_->snapshot();
        session_id_.store(snapshot.session_id);
        session_ready_.store(
          snapshot.state == washbot::Protocol44SessionState::Ready);
        startup_health_count_ = std::min(
          snapshot.healthy_base_frames,
          snapshot.healthy_ultrasonic_frames);
        became_ready = protocol44_transition.became_ready;
      } else if (!protocol5_runtime_) {
        const bool session_matches =
          state.session_id_echo == session_id_.load();
        if (!session_matches || state.safety_state == kSafetyFaultStop ||
            state.safety_state == kSafetyEstop ||
            (state.safety_state == kSafetyDisabled && !basic_disabled) ||
            (state.status_flags & startup_blocking_mask) != 0U ||
            protocol_stage_mismatch ||
            (profile_.enables_protocol42_odometry &&
            !odometry_decision.publish_odometry))
        {
          session_ready_.store(false);
          invalidate_command = true;
          startup_health_count_ = 0;
        } else if (!session_ready_.load()) {
          if (base_normal && ultrasonic_normal) {
            ++startup_health_count_;
            if (startup_health_count_ >= startup_healthy_frames_) {
              if (profile_.kind ==
                washbot::ProtocolProfileKind::BasicProtocol43)
              {
                // A command received before recovery completed must never be
                // reused when Protocol 4.3 becomes ready again. Clear it before
                // exposing ready=true to the writer thread.
                invalidate_motion_command(true);
              }
              session_ready_.store(true);
              became_ready = true;
            }
          } else {
            startup_health_count_ = 0;
          }
        }
      }
    }

    if (protocol5_runtime_ && !p6_ && !protocol5_stamp_rollback) {
      const auto sent_ns = protocol5_command_echo_window_.stop_sent_ns(
        state.session_id_echo, state.cmd_seq_echo);
      if (sent_ns.has_value() && *sent_ns <= current_steady_ns) {
        protocol5_mode_causality_.observe_base(
          state.boot_id, state.session_id_echo, state.stamp_ms, *sent_ns, true);
      }
    }
    if (have_protocol44_transition) {
      apply_protocol44_transition(protocol44_transition);
    }
    if (protocol5_runtime_ && protocol5_stamp_rollback) {
      apply_protocol5_transition(protocol5_runtime_->on_transport_lost());
    }
    if (protocol5_runtime_) {
      const auto communication =
        protocol5_runtime_->on_base_state(state);
      became_ready = communication.became_ready;
      apply_protocol5_transition(communication);

      const auto odom_availability = odometry_decision.publish_odometry ?
        washbot::Protocol5SensorAvailability::Available :
        washbot::Protocol5SensorAvailability::Unavailable;
      apply_protocol5_transition(
        protocol5_runtime_->on_odom_availability(odom_availability));

      const uint32_t ultrasonic_fault_bits =
        state.status_flags &
        (kStatusUltrasonicFault | kStatusUltrasonicCrosstalk);
      if ((state.status_flags & kStatusUltrasonicStale) != 0U) {
        apply_protocol5_transition(
          protocol5_runtime_->on_ultrasonic_availability(
            washbot::Protocol5SensorAvailability::Stale));
      } else if (ultrasonic_fault_bits != 0U) {
        apply_protocol5_transition(
          protocol5_runtime_->on_ultrasonic_availability(
            washbot::Protocol5SensorAvailability::Fault));
      }
      apply_protocol5_transition(
        protocol5_runtime_->on_ultrasonic_danger(
          state.safety_state == kSafetyObstacleStop ||
          (state.status_flags & kStatusUltrasonicStop) != 0U));

      const bool ultrasonic_only_fault_stop =
        state.safety_state == kSafetyFaultStop &&
        ultrasonic_fault_bits != 0U &&
        (state.status_flags & kP5BaseMotionBlockingStatusMask) == 0U;
      const bool base_safety_state_inhibit =
        state.safety_state != kSafetyNormal &&
        state.safety_state != kSafetySpeedLimited &&
        state.safety_state != kSafetyObstacleStop &&
        !ultrasonic_only_fault_stop;
      apply_protocol5_transition(
        protocol5_runtime_->on_base_motion_safety(
          base_safety_state_inhibit ||
          (state.status_flags & kP5BaseMotionBlockingStatusMask) != 0U));
    }
    if (protocol44_control_mode_ &&
        protocol44_control_mode_->observe(
          static_cast<ControlMode>(state.control_mode),
          state.cmd_seq_echo,
          actual_stopped_confirmed,
          state.session_id_echo == session_id_.load()))
    {
      const auto control_mode = protocol44_control_mode_->snapshot();
      RCLCPP_INFO(
        this->get_logger(), "Protocol 4.4 explicit %s physically confirmed",
        washbot::protocol44_control_mode_name(control_mode.requested_mode));
    }
    if (boot_changed || odometry_decision.reset_detected) {
      lower_clock_.reset(state.boot_id, state.stamp_ms, arrival);
    }
    const auto sample_time = lower_clock_.map(state.boot_id, state.stamp_ms, arrival);
    if (protocol5_inertial_bridge_) {
      protocol5_inertial_bridge_->observe_clock_anchor(
        state.boot_id, state.stamp_ms, arrival.nanoseconds(),
        SteadyClock::time_point{std::chrono::nanoseconds(current_steady_ns)});
      synchronize_protocol5_inertial_availability(
        protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
    }
    if (boot_changed) {
      if (protocol5_runtime_) {
        protocol5_revoke_device_info("MCU boot_id changed");
      }
      if (!protocol44_session_ && !protocol5_runtime_ &&
          maintenance_manager_)
      {
        maintenance_manager_->cancel("lower boot_id changed");
        context_condition_.notify_all();
      }
      RCLCPP_ERROR(
        this->get_logger(),
        "Lower controller restarted: new boot_id=%u new session_id=%u",
        static_cast<unsigned int>(state.boot_id),
        static_cast<unsigned int>(session_id_.load()));
    }
    if (odometry_decision.reset_detected && !boot_changed) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Protocol 4.2 lower restart/reset detected with unchanged boot_id: %s",
        odometry_decision.reason.c_str());
    }
    if (odometry_decision.fault_active) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Protocol 4.2 odometry blocked by fault: safety_state=%u status_flags=%s",
        static_cast<unsigned int>(state.safety_state),
        hexadecimal(state.status_flags).c_str());
    }
    if (protocol_stage_mismatch) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Protocol 4.1 stage mismatch: ODOM_INVALID must be set and "
        "x/y/yaw/ticks must remain zero");
    }
    if (invalidate_command) {
      invalidate_motion_command(true);
    }
    if (became_ready) {
      RCLCPP_INFO(
        this->get_logger(), "protocol runtime established: session_id=%u boot_id=%u",
        static_cast<unsigned int>(session_id_.load()),
        static_cast<unsigned int>(state.boot_id));
    }
    publish_base_state(
      state, sample_time, odometry_decision.publish_odometry);
    publish_base_link_state(__func__);
    context_condition_.notify_all();
    ++base_state_frames_;
  }

  void handle_ultrasonic_state(const Frame &frame)
  {
    UltrasonicState state;
    const bool protocol5 =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5;
    if (protocol5 &&
        frame.payload.size() == washbot::protocol5::kUltrasonicStatePayloadSize) {
      bool reserved_mask_bits = false;
      for (std::size_t offset = 12U; offset <= 17U; ++offset) {
        reserved_mask_bits = reserved_mask_bits ||
          (frame.payload[offset] & 0xF0U) != 0U;
      }
      if (reserved_mask_bits) {
        ++ultrasonic_reserved_mask_frames_;
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Protocol 5 ULTRASONIC_STATE contains future reserved mask bits; "
          "only US0..US3 are used");
      }
    }
    washbot::protocol5::PayloadDecodeError protocol5_decode_error =
      washbot::protocol5::PayloadDecodeError::None;
    auto validation = washbot::protocol4::Protocol43UltrasonicError::None;
    auto protocol44_validation =
      washbot::protocol4::Protocol44UltrasonicError::None;
    bool decoded = false;
    if (protocol5) {
      protocol5_decode_error =
        washbot::protocol5::decode_ultrasonic_state(frame, state);
      decoded = protocol5_decode_error ==
        washbot::protocol5::PayloadDecodeError::None;
    } else {
      decoded = washbot::protocol4::decode_ultrasonic_state(frame, state);
    }
    const bool protocol5_unknown_safety = protocol5 && state.safety_state > 6U;
    if (!decoded || (!protocol5 && state.safety_state > 6U))
    {
      ++invalid_payload_frames_;
      if (protocol5_decode_error ==
        washbot::protocol5::PayloadDecodeError::InvalidLength)
      {
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::Length);
      } else {
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      }
      if (protocol5) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Discarded invalid Protocol 5 ULTRASONIC_STATE payload: %s",
          washbot::protocol5::payload_decode_error_name(protocol5_decode_error));
        mark_ultrasonic_invalid(std::string("protocol5_") +
          washbot::protocol5::payload_decode_error_name(protocol5_decode_error));
      } else {
        mark_ultrasonic_invalid("structural_payload_error");
      }
      return;
    }
    if (protocol5 && !p6_ &&
        !protocol5_sensor_source_admitted(state.stamp_ms, ultrasonic_timeout_ms_))
    {
      ++protocol5_ultrasonic_source_rejected_;
      record_protocol5_discard(washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
      bool had_state = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        had_state = have_ultrasonic_state_;
        have_ultrasonic_state_ = false;
        last_ultrasonic_state_ns_ = 0;
      }
      if (had_state) {
        mark_ultrasonic_invalid("untrusted_source_age");
      }
      return;
    }
    if (profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43) {
      validation = washbot::protocol4::validate_protocol43_ultrasonic_state(state);
      const bool protective_stop_metadata_mismatch =
        washbot::protocol4::protocol43_protective_stop_metadata_error(
        state, validation);
      if (validation != washbot::protocol4::Protocol43UltrasonicError::None &&
          !protective_stop_metadata_mismatch)
      {
        ++invalid_payload_frames_;
        mark_ultrasonic_invalid(
          washbot::protocol4::protocol43_ultrasonic_error_name(validation));
        return;
      }
      if (protective_stop_metadata_mismatch) {
        ++invalid_payload_frames_;
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Protocol 4.3 lower-controller stop metadata mismatch: %s; "
          "host directional interlock remains active",
          washbot::protocol4::protocol43_ultrasonic_error_name(validation));
      }
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44)
    {
      protocol44_validation =
        washbot::protocol4::validate_protocol44_ultrasonic_state(state);
      if (protocol44_validation !=
        washbot::protocol4::Protocol44UltrasonicError::None)
      {
        ++invalid_payload_frames_;
        mark_ultrasonic_invalid(
          washbot::protocol4::protocol44_ultrasonic_error_name(
            protocol44_validation));
        return;
      }
    } else if (!protocol5) {
      if (((state.valid_mask | state.active_mask | state.warning_mask |
          state.stop_mask | state.hard_stop_mask | state.fault_mask) &
          0xC0U) != 0U)
      {
        ++invalid_payload_frames_;
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
        return;
      }
      if (state.fault_mask !=
          static_cast<uint8_t>((~state.valid_mask) & kAllUltrasonicSensors))
      {
        ++invalid_payload_frames_;
        record_protocol5_discard(
          washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
        return;
      }
      for (std::size_t index = 0; index < 4; ++index) {
        const bool valid = (state.valid_mask & (1U << index)) != 0U;
        if (valid == (state.distance_mm[index] == kInvalidUltrasonicDistance)) {
          ++invalid_payload_frames_;
          record_protocol5_discard(
            washbot::Protocol5DiscardedFrameReason::SemanticInvalid);
          return;
        }
      }
    }

    bool protocol44_ultrasonic_healthy =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
      washbot::protocol4::protocol44_ultrasonic_session_healthy(
        state, protocol44_validation);
    bool clear_old_command = false;
    bool have_protocol44_transition = false;
    auto protocol44_coherence_error =
      washbot::protocol4::Protocol44UltrasonicCoherenceError::None;
    washbot::Protocol44SessionTransition protocol44_transition;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (profile_.enforce_state_sequence &&
          !accept_sequence(
            MessageType::UltrasonicState, state.frame_seq, &frame.payload,
            protocol5_runtime_ ? protocol5_runtime_->snapshot().session_id : 0U,
            protocol5_runtime_ && protocol5_runtime_->snapshot().have_boot_id ?
            protocol5_runtime_->snapshot().boot_id : 0U))
      {
        return;
      }
      if (profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43) {
        clear_old_command = host_ultrasonic_interlock_.update(
          state.stop_mask, state.fault_mask);
      }
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
          ((state.stop_mask | state.hard_stop_mask | state.fault_mask) != 0U ||
          protocol5_unknown_safety)) {
      }
      if (washbot::protocol43_should_close_session(
          profile_, autonomous_mode_, state.stop_mask, state.fault_mask))
      {
        session_ready_.store(false);
        startup_health_count_ = 0;
      }
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44) {
        const bool base_recent = have_base_state_ &&
          seconds_since(last_base_state_ns_) * 1000.0 <= state_timeout_ms_;
        protocol44_coherence_error = base_recent ?
          washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
            latest_base_state_, state) :
          washbot::protocol4::Protocol44UltrasonicCoherenceError::None;
        latest_protocol44_coherence_ =
          protocol44_ultrasonic_coherence_monitor_.observe(
            protocol44_coherence_error);
        protocol44_ultrasonic_healthy =
          protocol44_ultrasonic_healthy &&
          !latest_protocol44_coherence_.confirmed;
      }
      have_ultrasonic_state_ = true;
      last_ultrasonic_state_ns_ = steady_now_ns();
      if (first_ultrasonic_state_ns_ == 0) {
        first_ultrasonic_state_ns_ = last_ultrasonic_state_ns_;
      }
      latest_ultrasonic_state_ = state;
      latest_ultrasonic_valid_mask_ = state.valid_mask;
      latest_ultrasonic_fault_mask_ = state.fault_mask;
      latest_ultrasonic_stop_mask_ = state.stop_mask;
      latest_protocol44_semantic_valid_ =
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44;
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
          protocol44_coherence_error !=
          washbot::protocol4::Protocol44UltrasonicCoherenceError::None)
      {
        latest_ultrasonic_error_ =
          latest_protocol44_coherence_.confirmed ?
          std::string("cross_frame_confirmed:") +
          washbot::protocol4::protocol44_ultrasonic_coherence_error_name(
            protocol44_coherence_error) :
          std::string("cross_frame_pending:") +
          washbot::protocol4::protocol44_ultrasonic_coherence_error_name(
            protocol44_coherence_error);
      } else {
        latest_ultrasonic_error_ =
          validation == washbot::protocol4::Protocol43UltrasonicError::None ?
          "none" :
          washbot::protocol4::protocol43_ultrasonic_error_name(validation);
      }
      const bool protocol44_lock_active =
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
        (washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(state) ||
        latest_protocol44_coherence_.confirmed);
      if (validation != washbot::protocol4::Protocol43UltrasonicError::None ||
          protocol44_lock_active)
      {
        const int64_t now_ns = steady_now_ns();
        if (ultrasonic_fault_first_ns_ == 0) {
          ultrasonic_fault_first_ns_ = now_ns;
        }
        ultrasonic_fault_last_ns_ = now_ns;
      }
      const bool required_valid_mask_ok =
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 ?
        washbot::protocol5_ultrasonic_valid_mask_ready(state.valid_mask) :
        state.valid_mask == kAllUltrasonicSensors;
      const bool healthy_frame =
        validation == washbot::protocol4::Protocol43UltrasonicError::None &&
        required_valid_mask_ok &&
        state.fault_mask == 0U &&
        (profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol44 ||
        protocol44_ultrasonic_healthy);
      if (healthy_frame)
      {
        ultrasonic_healthy_frame_count_ =
          std::min(ultrasonic_healthy_frame_count_ + 1, 1000000);
      } else {
        ultrasonic_healthy_frame_count_ = 0;
      }
      if (protocol44_session_) {
        protocol44_transition = protocol44_session_->on_ultrasonic_state(
          state, protocol44_ultrasonic_healthy);
        have_protocol44_transition = true;
        const auto snapshot = protocol44_session_->snapshot();
        session_ready_.store(
          snapshot.state == washbot::Protocol44SessionState::Ready);
        startup_health_count_ = std::min(
          snapshot.healthy_base_frames,
          snapshot.healthy_ultrasonic_frames);
      }
    }

    if (have_protocol44_transition) {
      apply_protocol44_transition(protocol44_transition);
    }
    if (protocol5_runtime_) {
      const auto availability =
        protocol5_unknown_safety || state.fault_mask != 0U ?
        washbot::Protocol5SensorAvailability::Fault :
        (washbot::protocol5_ultrasonic_valid_mask_ready(state.valid_mask) ?
        washbot::Protocol5SensorAvailability::Available :
        washbot::Protocol5SensorAvailability::Unavailable);
      apply_protocol5_transition(
        protocol5_runtime_->on_ultrasonic_availability(availability));
      apply_protocol5_transition(
        protocol5_runtime_->on_ultrasonic_danger(
          state.hard_stop_mask != 0U));
    }
    if (clear_old_command) {
      invalidate_motion_command(true);
      RCLCPP_WARN(
        this->get_logger(),
        "%s ultrasonic stop/fault transition cleared the old command",
        profile_.version);
    }
    const auto sample_time = lower_clock_.map_without_boot(state.stamp_ms, this->now());
    publish_ultrasonic_state(state, sample_time);
    ++ultrasonic_state_frames_;
  }

  void mark_ultrasonic_invalid(const std::string &reason)
  {
    const bool protocol43 =
      profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43;
    const bool protocol44 =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44;
    const bool protocol5 =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5;
    if (!protocol43 && !protocol44 && !protocol5) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ultrasonic_healthy_frame_count_ = 0;
      latest_ultrasonic_error_ = reason;
      if (protocol44) {
        latest_protocol44_semantic_valid_ = false;
      }
      const int64_t now_ns = steady_now_ns();
      if (ultrasonic_fault_first_ns_ == 0) {
        ultrasonic_fault_first_ns_ = now_ns;
      }
      ultrasonic_fault_last_ns_ = now_ns;
      if (!protocol5) {
        session_ready_.store(false);
        startup_health_count_ = 0;
      }
    }
    if (protocol44 && protocol44_session_) {
      apply_protocol44_transition(protocol44_session_->on_ultrasonic_state(
          UltrasonicState{}, false));
    } else if (protocol5 && protocol5_runtime_) {
      apply_protocol5_transition(
        protocol5_runtime_->on_ultrasonic_availability(
          washbot::Protocol5SensorAvailability::Fault));
    } else {
      invalidate_motion_command(true);
    }
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Protocol %s invalid ULTRASONIC_STATE: %s; motion gate closed",
      protocol_version_.c_str(), reason.c_str());
  }

  void invalidate_motion_command(bool quick_stop)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    invalidate_motion_command_locked(quick_stop);
  }

  void invalidate_motion_command_locked(bool quick_stop)
  {
    have_command_ = false;
    target_vx_ = 0.0;
    target_wz_ = 0.0;
    limited_vx_ = 0.0;
    limited_wz_ = 0.0;
    stop_latched_ = quick_stop;
  }

  void update_state_timeout()
  {
    bool base_lost = false;
    bool ultrasonic_lost = false;
    bool system_lost = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (have_base_state_ &&
          seconds_since(last_base_state_ns_) * 1000.0 >= state_timeout_ms_)
      {
        have_base_state_ = false;
        startup_health_count_ = 0;
        session_ready_.store(false);
        if (profile_.enables_protocol42_odometry) {
          odometry_validator_->mark_state_timeout();
          latest_odometry_decision_ = {
            washbot::OdometryValidityState::Lost, false, false, false,
            "BASE_STATE_timeout"};
        }
        base_lost = true;
      }
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
          have_system_state_ &&
          seconds_since(last_system_state_ns_) * 1000.0 >=
          static_cast<double>(system_state_timeout_ms_))
      {
        have_system_state_ = false;
        system_lost = true;
      }
      if ((profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 ||
          profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 ||
          profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) &&
          have_ultrasonic_state_ &&
          seconds_since(last_ultrasonic_state_ns_) * 1000.0 >=
          ultrasonic_timeout_ms_)
      {
        have_ultrasonic_state_ = false;
        ultrasonic_healthy_frame_count_ = 0;
        if (!protocol5_runtime_) {
          startup_health_count_ = 0;
          session_ready_.store(false);
        }
        latest_ultrasonic_error_ = "ULTRASONIC_STATE_timeout";
        const int64_t now_ns = steady_now_ns();
        if (ultrasonic_fault_first_ns_ == 0) {
          ultrasonic_fault_first_ns_ = now_ns;
        }
        ultrasonic_fault_last_ns_ = now_ns;
        ultrasonic_lost = true;
      }
    }
    if (base_lost) {
      if (protocol44_session_) {
        apply_protocol44_transition(protocol44_session_->on_timeout(
            washbot::Protocol44TimeoutSource::BaseState));
      } else if (protocol5_runtime_) {
        apply_protocol5_transition(
          protocol5_runtime_->on_base_state_timeout());
        apply_protocol5_transition(
          protocol5_runtime_->on_odom_availability(
            washbot::Protocol5SensorAvailability::Unavailable));
      } else if (maintenance_manager_) {
        maintenance_manager_->cancel("BASE_STATE timeout");
        context_condition_.notify_all();
      }
      RCLCPP_ERROR(this->get_logger(), "BASE_STATE timed out; motion gate closed");
      if (!protocol44_session_ && !protocol5_runtime_) {
        invalidate_motion_command(true);
      }
    }
    if (system_lost && protocol5_runtime_) {
      if (protocol5_inertial_bridge_) {
        protocol5_inertial_bridge_->reset_for_transport();
        synchronize_protocol5_inertial_availability(
          protocol5_inertial_bridge_->snapshot(SteadyClock::now()));
      }
      apply_protocol5_transition(
        protocol5_runtime_->on_base_motion_safety(true));
      invalidate_motion_command(true);
      RCLCPP_ERROR(
        this->get_logger(),
        "SYSTEM_STATE timed out; Protocol 5 mode/motion gate closed");
    }
    if (ultrasonic_lost) {
      if (protocol44_session_) {
        apply_protocol44_transition(protocol44_session_->on_timeout(
            washbot::Protocol44TimeoutSource::UltrasonicState));
      } else if (protocol5_runtime_) {
        apply_protocol5_transition(
          protocol5_runtime_->on_ultrasonic_availability(
            washbot::Protocol5SensorAvailability::Stale));
      }
      RCLCPP_ERROR(
        this->get_logger(),
        "ULTRASONIC_STATE timed out; protocol motion gate closed");
      if (!protocol44_session_ && !protocol5_runtime_) {
        invalidate_motion_command(true);
      }
    }
  }

  void publish_base_state(
    const BaseState &state, const rclcpp::Time &stamp,
    bool publish_odometry)
  {
    washbot_msgs::msg::BaseState message;
    message.header.stamp = stamp;
    message.header.frame_id = odom_frame_;
    message.frame_seq = state.frame_seq;
    message.boot_id = state.boot_id;
    message.session_id_echo = state.session_id_echo;
    message.cmd_seq_echo = state.cmd_seq_echo;
    message.stamp_ms = state.stamp_ms;
    message.cmd_age_ms = state.cmd_age_ms;
    message.x_mm = state.x_mm;
    message.y_mm = state.y_mm;
    message.yaw_mrad = state.yaw_mrad;
    message.vx_command_mm_s = state.vx_command_mm_s;
    message.wz_command_mrad_s = state.wz_command_mrad_s;
    message.vx_applied_mm_s = state.vx_applied_mm_s;
    message.wz_applied_mrad_s = state.wz_applied_mrad_s;
    message.vx_actual_mm_s = state.vx_actual_mm_s;
    message.wz_actual_mrad_s = state.wz_actual_mrad_s;
    message.left_velocity_mm_s = state.left_velocity_mm_s;
    message.right_velocity_mm_s = state.right_velocity_mm_s;
    message.left_ticks = state.left_ticks;
    message.right_ticks = state.right_ticks;
    message.control_mode = state.control_mode;
    message.safety_state = state.safety_state;
    message.status_flags = state.status_flags;
    message.battery_mv = state.battery_mv;
    base_state_pub_->publish(message);

    std_msgs::msg::UInt8 safety;
    safety.data = state.safety_state;
    safety_state_pub_->publish(safety);

    if (!publish_odometry) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Wheel odometry is not validated for protocol %s; suppressing "
        "/wheel/odom and odom TF", protocol_version_.c_str());
      return;
    }

    const double x = static_cast<double>(state.x_mm) / 1000.0;
    const double y = static_cast<double>(state.y_mm) / 1000.0;
    const double yaw = static_cast<double>(state.yaw_mrad) / 1000.0;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, std::remainder(yaw, kTwoPi));
    orientation.normalize();

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = x;
    odometry.pose.pose.position.y = y;
    odometry.pose.pose.orientation.x = orientation.x();
    odometry.pose.pose.orientation.y = orientation.y();
    odometry.pose.pose.orientation.z = orientation.z();
    odometry.pose.pose.orientation.w = orientation.w();
    odometry.twist.twist.linear.x =
      static_cast<double>(state.vx_actual_mm_s) / 1000.0;
    odometry.twist.twist.linear.y = 0.0;
    odometry.twist.twist.angular.z =
      static_cast<double>(state.wz_actual_mrad_s) / 1000.0;
    odometry.pose.covariance[0] = odom_pose_covariance_xy_;
    odometry.pose.covariance[7] = odom_pose_covariance_xy_;
    odometry.pose.covariance[35] = odom_pose_covariance_yaw_;
    odometry.twist.covariance[0] = odom_twist_covariance_linear_;
    odometry.twist.covariance[7] = odom_twist_covariance_linear_;
    odometry.twist.covariance[35] = odom_twist_covariance_angular_;
    odom_pub_->publish(odometry);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odometry.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = x;
      transform.transform.translation.y = y;
      transform.transform.rotation = odometry.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  void publish_ultrasonic_state(
    const UltrasonicState &state, const rclcpp::Time &stamp)
  {
    washbot_msgs::msg::UltrasonicState message;
    message.header.stamp = stamp;
    message.header.frame_id = base_frame_;
    message.frame_seq = state.frame_seq;
    message.stamp_ms = state.stamp_ms;
    for (std::size_t index = 0; index < 4; ++index) {
      message.distance_mm[index] = state.distance_mm[index];
    }
    message.valid_mask = state.valid_mask;
    message.active_mask = state.active_mask;
    message.warning_mask = state.warning_mask;
    message.stop_mask = state.stop_mask;
    message.hard_stop_mask = state.hard_stop_mask;
    message.fault_mask = state.fault_mask;
    message.safety_state = state.safety_state;
    message.forward_limit_mm_s = state.forward_limit_mm_s;
    message.reverse_limit_mm_s = state.reverse_limit_mm_s;
    message.rotation_limit_mrad_s = state.rotation_limit_mrad_s;
    ultrasonic_state_pub_->publish(message);

    for (std::size_t index = 0; index < 4; ++index) {
      sensor_msgs::msg::Range range;
      range.header.stamp = stamp;
      range.header.frame_id = ultrasonic_frames_[index];
      range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
      range.field_of_view = static_cast<float>(ultrasonic_field_of_view_);
      range.min_range = static_cast<float>(ultrasonic_min_range_);
      range.max_range = static_cast<float>(ultrasonic_max_range_);
      const bool valid = (state.valid_mask & (1U << index)) != 0U;
      range.range = valid ?
        static_cast<float>(state.distance_mm[index]) / 1000.0F :
        std::numeric_limits<float>::quiet_NaN();
      range_pubs_[index]->publish(range);
    }
  }

  void publish_link_ordered(washbot_msgs::msg::BaseLinkState & message, const char * source)
  {
    washbot::LinkPublishRecord record;
    record.source = source;
    record.session_id = message.session_id;
    record.command_generation = message.command_generation;
    record.communication_ready = message.communication_ready;
    record.motion_allowed = message.motion_allowed;
    const auto records = link_publish_order_.publish(record,
      [&]() { return this->now().nanoseconds(); }, // Capture inside ordered publish, never clamp.
      [&]() { return this->now().nanoseconds(); },
      [&](int64_t stamp) {
        message.header.stamp = rclcpp::Time(stamp);
        base_link_state_pub_->publish(message);
      });
    if (!records.empty()) {
      std::ostringstream out;
      out << "LINK_PUBLISH_REORDER [";
      for (const auto & r : records) {
        out << "{seq=" << r.publish_seq << ",thread=" << r.thread_id
            << ",source=" << r.source << ",stamp_capture_ns=" << r.stamp_capture_ns
            << ",publish_call_ns=" << r.publish_call_ns << ",session=" << r.session_id
            << ",generation=" << r.command_generation << ",ready=" << r.communication_ready
            << ",allowed=" << r.motion_allowed << "},";
      }
      out << "]";
      RCLCPP_ERROR(this->get_logger(), "%s", out.str().c_str());
    }
  }

  void publish_base_link_state(const char * source)
  {
    // Serialize the final snapshot too: an earlier in-flight generation must not
    // follow a newer snapshot with a freshly restamped header. No caller holds
    // state/runtime snapshot locks (this function already acquired them before).
    // Order: link -> state (released) -> runtime (released) -> order diagnostics.
    std::lock_guard<std::mutex> publish_lock(link_state_publish_mutex_);
    washbot_msgs::msg::BaseLinkState message;
    message.header.frame_id = base_frame_;
    message.transport_connected = transport_connected_.load();
    message.session_id = session_id_.load();
    message.last_tx_seq = last_tx_seq_.load();

    BaseState base_state;
    int64_t last_base_state_ns = 0;
    int64_t last_ultrasonic_state_ns = 0;
    bool have_base_state = false;
    bool have_ultrasonic_state = false;
    washbot::OdometryDecision odometry_decision;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      base_state = latest_base_state_;
      last_base_state_ns = last_base_state_ns_;
      last_ultrasonic_state_ns = last_ultrasonic_state_ns_;
      have_base_state = have_base_state_;
      have_ultrasonic_state = have_ultrasonic_state_;
      odometry_decision = latest_odometry_decision_;
    }
    message.base_state_fresh = have_base_state &&
      seconds_since(last_base_state_ns) * 1000.0 <= state_timeout_ms_;
    message.ultrasonic_state_fresh = have_ultrasonic_state &&
      seconds_since(last_ultrasonic_state_ns) * 1000.0 <=
      ultrasonic_timeout_ms_;
    message.boot_id = have_base_state ? base_state.boot_id : 0U;
    message.cmd_seq_echo = have_base_state ? base_state.cmd_seq_echo : 0U;
    message.observed_control_mode = have_base_state ?
      base_state.control_mode :
      washbot_msgs::msg::BaseLinkState::CONTROL_MODE_UNKNOWN;
    message.safety_state = have_base_state ? base_state.safety_state : 0U;
    message.status_flags = have_base_state ? base_state.status_flags : 0U;
    message.odom_availability = odometry_decision.publish_odometry ?
      washbot_msgs::msg::BaseLinkState::AVAILABILITY_AVAILABLE :
      washbot_msgs::msg::BaseLinkState::AVAILABILITY_UNAVAILABLE;
    message.ultrasonic_availability = message.ultrasonic_state_fresh ?
      washbot_msgs::msg::BaseLinkState::AVAILABILITY_AVAILABLE :
      washbot_msgs::msg::BaseLinkState::AVAILABILITY_STALE;
    message.imu_availability =
      washbot_msgs::msg::BaseLinkState::AVAILABILITY_UNKNOWN;

    if (protocol5_runtime_) {
      const auto runtime = protocol5_runtime_->snapshot();
      message.session_id = runtime.session_id;
      if (runtime.have_boot_id) {
        message.boot_id = runtime.boot_id;
      }
      const bool device_info_admitted =
        protocol5_device_info_admitted_.load();
      message.communication_ready =
        runtime.communication_ready && device_info_admitted;
      message.session_ready = message.communication_ready;
      message.motion_inhibited =
        runtime.motion_inhibited || !device_info_admitted;
      message.motion_inhibit_reasons = runtime.motion_inhibit_reasons;
      if (!device_info_admitted) {
        message.motion_inhibit_reasons |=
          washbot_msgs::msg::BaseLinkState::MOTION_INHIBIT_LEGACY;
      }
      message.fresh_twist_required = runtime.fresh_twist_required;
      message.communication_rearm_required =
        runtime.communication_rearm_required;
      message.odom_availability =
        availability_message_value(runtime.odom_availability);
      message.ultrasonic_availability =
        availability_message_value(runtime.ultrasonic_availability);
      message.imu_availability =
        availability_message_value(runtime.imu_availability);
      message.command_generation = runtime.command_generation;
      message.requested_control_mode =
        washbot_msgs::msg::BaseLinkState::CONTROL_MODE_VELOCITY;

      if (!message.transport_connected) {
        message.state =
          washbot_msgs::msg::BaseLinkState::LINK_DISCONNECTED;
      } else {
        switch (runtime.communication_state) {
          case washbot::Protocol5CommunicationState::EstablishingStop:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_ESTABLISHING_STOP;
            break;
          case washbot::Protocol5CommunicationState::ModeChangingStop:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_MODE_CHANGING_STOP;
            break;
          case washbot::Protocol5CommunicationState::Verifying:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_VERIFYING;
            break;
          case washbot::Protocol5CommunicationState::Ready:
            message.state = washbot_msgs::msg::BaseLinkState::LINK_READY;
            break;
          case washbot::Protocol5CommunicationState::BootChanged:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_BOOT_CHANGED;
            break;
          case washbot::Protocol5CommunicationState::LinkLost:
            message.state = washbot_msgs::msg::BaseLinkState::LINK_LOST;
            break;
          case washbot::Protocol5CommunicationState::HardTimeoutLocked:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_HARD_TIMEOUT_LOCKED;
            break;
          case washbot::Protocol5CommunicationState::SessionMismatch:
            message.state =
              washbot_msgs::msg::BaseLinkState::LINK_SESSION_MISMATCH;
            break;
        }
      }

      const bool maintenance_active = maintenance_operation_active_.load();
      if (maintenance_active) {
        message.motion_inhibited = true;
        message.motion_inhibit_reasons |=
          washbot_msgs::msg::BaseLinkState::MOTION_INHIBIT_LEGACY;
      }
      if (!p6_ && (!heading_safety_evidence_available() || heading_pipeline_inhibited_.load())) {
        message.motion_inhibited = true;
        message.motion_inhibit_reasons |=
          washbot_msgs::msg::BaseLinkState::MOTION_INHIBIT_LEGACY;
      }
      const bool mode_ready = p6_ || protocol5_mode_allows_motion_locked();
      message.motion_allowed = message.transport_connected &&
        message.communication_ready && message.base_state_fresh &&
        !message.motion_inhibited &&
        !message.fresh_twist_required &&
        !message.communication_rearm_required &&
        device_info_admitted &&
        !maintenance_active && mode_ready;
      message.upper_layer_inhibit = !message.motion_allowed;
      if (!message.transport_connected) {
        message.reason = "transport_disconnected";
      } else if (!message.base_state_fresh) {
        message.reason = "BASE_STATE_unavailable_or_stale";
      } else if (!device_info_admitted) {
        message.reason = "DEVICE_INFO_not_admitted";
      } else if (maintenance_active) {
        message.reason = "maintenance_operation_active";
      } else if (!p6_ && !heading_safety_evidence_available()) {
        message.reason = "heading_physical_safety_evidence_unavailable";
      } else if (!p6_ && heading_pipeline_inhibited_.load()) {
        message.reason = "heading_input_latched_stop";
      } else if (!mode_ready && !runtime.motion_inhibited && !runtime.communication_rearm_required) {
        message.reason = "waiting_for_causal_mode_feedback";
      } else {
        message.reason = runtime.reason;
      }
      publish_link_ordered(message, source);
      return;
    }

    if (!protocol44_session_ || !protocol44_control_mode_) {
      message.state = washbot_msgs::msg::BaseLinkState::LINK_UNSUPPORTED;
      message.requested_control_mode =
        washbot_msgs::msg::BaseLinkState::CONTROL_MODE_VELOCITY;
      message.upper_layer_inhibit = true;
      message.motion_inhibited = true;
      message.motion_inhibit_reasons =
        washbot_msgs::msg::BaseLinkState::MOTION_INHIBIT_LEGACY;
      message.reason = "base_link_state_requires_protocol_version_4.4";
      publish_link_ordered(message, source);
      return;
    }

    const auto session = protocol44_session_->snapshot();
    const auto control_mode = protocol44_control_mode_->snapshot();
    message.session_ready =
      session.state == washbot::Protocol44SessionState::Ready;
    message.requested_control_mode =
      static_cast<uint8_t>(control_mode.requested_mode);
    message.mode_override_active = control_mode.override_active;
    message.mode_request_pending = control_mode.pending;
    message.mode_request_completed = control_mode.completed;
    message.mode_command_echoed = control_mode.command_echoed;
    message.mode_request_generation = control_mode.generation;

    if (!message.transport_connected) {
      message.state = washbot_msgs::msg::BaseLinkState::LINK_DISCONNECTED;
    } else {
      switch (session.state) {
        case washbot::Protocol44SessionState::EstablishingStop:
          message.state =
            washbot_msgs::msg::BaseLinkState::LINK_ESTABLISHING_STOP;
          break;
        case washbot::Protocol44SessionState::Verifying:
          message.state = washbot_msgs::msg::BaseLinkState::LINK_VERIFYING;
          break;
        case washbot::Protocol44SessionState::Ready:
          message.state = washbot_msgs::msg::BaseLinkState::LINK_READY;
          break;
        case washbot::Protocol44SessionState::BootChanged:
          message.state = washbot_msgs::msg::BaseLinkState::LINK_BOOT_CHANGED;
          break;
        case washbot::Protocol44SessionState::LinkLost:
          message.state = washbot_msgs::msg::BaseLinkState::LINK_LOST;
          break;
        case washbot::Protocol44SessionState::HardTimeoutLocked:
          message.state =
            washbot_msgs::msg::BaseLinkState::LINK_HARD_TIMEOUT_LOCKED;
          break;
        case washbot::Protocol44SessionState::SafetyLocked:
          message.state = washbot_msgs::msg::BaseLinkState::LINK_SAFETY_LOCKED;
          break;
      }
    }

    const bool base_motion_safe = message.base_state_fresh &&
      (message.safety_state == kSafetyNormal ||
      message.safety_state == kSafetySpeedLimited) &&
      (message.status_flags & kStartupBlockingStatusMask) == 0U;
    const bool maintenance_active = maintenance_operation_active_.load();
    message.motion_allowed = message.transport_connected &&
      message.session_ready && message.base_state_fresh &&
      message.ultrasonic_state_fresh &&
      base_motion_safe && protocol44_control_mode_->velocity_unlocked() &&
      !maintenance_active;
    message.upper_layer_inhibit = !message.motion_allowed;
    message.communication_ready = message.session_ready;
    message.motion_inhibited = !message.motion_allowed;
    message.motion_inhibit_reasons = message.motion_inhibited ?
      washbot_msgs::msg::BaseLinkState::MOTION_INHIBIT_LEGACY : 0U;
    message.fresh_twist_required = false;
    message.communication_rearm_required = false;
    message.command_generation = 0U;
    if (!message.transport_connected) {
      message.reason = "transport_disconnected";
    } else if (!message.session_ready) {
      message.reason = session.reason;
    } else if (!message.base_state_fresh) {
      message.reason = "BASE_STATE_unavailable_or_stale";
    } else if (!message.ultrasonic_state_fresh) {
      message.reason = "ULTRASONIC_STATE_unavailable_or_stale";
    } else if (maintenance_active) {
      message.reason = "maintenance_operation_active";
    } else {
      message.reason = control_mode.reason;
    }
    publish_link_ordered(message, source);
  }

  void set_control_mode_callback(
    const std::shared_ptr<washbot_msgs::srv::SetBaseControlMode::Request> request,
    std::shared_ptr<washbot_msgs::srv::SetBaseControlMode::Response> response)
  {
    response->requested_mode = request->mode;
    response->observed_mode =
      washbot_msgs::msg::BaseLinkState::CONTROL_MODE_UNKNOWN;
    if(p6_) {
      if(request->mode>3) {response->message="P6 invalid control mode";return;}
      const auto runtime=protocol5_runtime_->snapshot();
      if(request->mode==1) {
        std::lock_guard<std::mutex> lock(p6_mutex_);
        if(!p6_zero_valid_ || !protocol5_device_info_admitted() || !runtime.communication_ready ||
          runtime.communication_rearm_required || runtime.motion_inhibited) {
          response->message="P6 original safety gate or HOME epoch closed";return;
        }
        invalidate_motion_command(true);p6_control_override_.store(-1);
      } else {p6_control_override_.store(request->mode);invalidate_motion_command(true);}
      response->accepted=true;response->completed=false;response->message="P6 explicit mode accepted; verify actual feedback";
      return;
    }
    if (!protocol44_control_mode_) {
      response->message =
        "control mode service requires protocol_version=4.4";
      return;
    }
    std::unique_lock<std::mutex> maintenance_gate_lock(maintenance_gate_mutex_);
    if (maintenance_operation_active_.load()) {
      response->message =
        "control mode changes are blocked while maintenance is active";
      return;
    }

    bool velocity_unlock_allowed = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool base_fresh = have_base_state_ &&
        seconds_since(last_base_state_ns_) * 1000.0 <= state_timeout_ms_;
      if (have_base_state_) {
        response->observed_mode = latest_base_state_.control_mode;
      }
      const bool unlockable_safety_state = have_base_state_ &&
        (latest_base_state_.safety_state == kSafetyNormal ||
        latest_base_state_.safety_state == kSafetySpeedLimited ||
        latest_base_state_.safety_state == kSafetyDisabled);
      velocity_unlock_allowed = base_fresh && unlockable_safety_state &&
        (latest_base_state_.status_flags & kStartupBlockingStatusMask) == 0U;
    }

    const auto result = protocol44_control_mode_->request(
      request->mode, velocity_unlock_allowed);
    response->accepted = result.accepted;
    response->completed = result.completed;
    response->request_generation = result.generation;
    response->message = result.reason;
    if (result.invalidate_command) {
      invalidate_motion_command(true);
    }
    if (result.accepted &&
        request->mode == static_cast<uint8_t>(ControlMode::Velocity))
    {
      apply_protocol44_transition(
        protocol44_session_->on_control_mode_rearm());
    }
    if (result.accepted) {
      RCLCPP_INFO(
        this->get_logger(),
        "Accepted Protocol 4.4 control mode request=%u generation=%lu: %s",
        static_cast<unsigned int>(request->mode),
        static_cast<unsigned long>(result.generation), result.reason.c_str());
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected Protocol 4.4 control mode request=%u: %s",
        static_cast<unsigned int>(request->mode), result.reason.c_str());
    }
    publish_base_link_state(__func__);
  }

  bool begin_maintenance_operation(std::string &reason)
  {
    {
      std::lock_guard<std::mutex> gate_lock(maintenance_gate_mutex_);
      if (maintenance_operation_active_.load()) {
        reason = "another maintenance operation is active";
        return false;
      }
      maintenance_operation_active_.store(true);
      std::lock_guard<std::mutex> command_lock(command_mutex_);
      invalidate_motion_command_locked(true);
    }
    publish_base_link_state(__func__);
    reason = "ready";
    return true;
  }

  void end_maintenance_operation()
  {
    {
      std::lock_guard<std::mutex> gate_lock(maintenance_gate_mutex_);
      maintenance_operation_active_.store(false);
    }
    publish_base_link_state(__func__);
  }

  bool maintenance_admission(
    bool allow_active_fault, std::string &reason,
    uint16_t *boot_id = nullptr, bool require_stopped = true,
    bool require_clear_state = false)
  {
    if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
      if (!protocol5_runtime_ || !protocol5_device_info_admitted()) {
        reason = "Protocol 5 DEVICE_INFO admission is closed";
        return false;
      }
      const auto runtime = protocol5_runtime_->snapshot();
      if (!runtime.communication_ready ||
          runtime.communication_rearm_required) {
        reason = "Protocol 5 communication is not ready";
        return false;
      }
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_base_state_ ||
          seconds_since(last_base_state_ns_) * 1000.0 >=
          static_cast<double>(state_timeout_ms_)) {
        reason = "BASE_STATE is unavailable or stale";
        return false;
      }
      if (!have_system_state_ ||
          seconds_since(last_system_state_ns_) * 1000.0 >=
          static_cast<double>(system_state_timeout_ms_)) {
        reason = "SYSTEM_STATE is unavailable or stale";
        return false;
      }
      if (latest_base_state_.session_id_echo != runtime.session_id ||
          latest_system_state_.session_id_echo != runtime.session_id ||
          (require_stopped && (!runtime.stop_echo_confirmed ||
          stopped_frame_count_ < stopped_confirm_frames_))) {
        reason = "Protocol 5 active session STOP baseline is not confirmed";
        return false;
      }
      const bool stopped = latest_base_state_.control_mode ==
        static_cast<uint8_t>(ControlMode::Stop) ||
        latest_base_state_.control_mode ==
        static_cast<uint8_t>(ControlMode::Disable) ||
        latest_base_state_.control_mode ==
        static_cast<uint8_t>(ControlMode::QuickStop);
      if (require_stopped && !stopped) {
        reason = "control mode is not maintenance-safe";
        return false;
      }
      if (require_clear_state &&
          latest_system_state_.state != washbot::protocol5::TaskState::Idle &&
          latest_system_state_.state != washbot::protocol5::TaskState::Paused &&
          latest_system_state_.state != washbot::protocol5::TaskState::Error) {
        reason = "Protocol 5 CLEAR_FAULT requires IDLE, PAUSED, or ERROR state";
        return false;
      }
      if (!allow_active_fault &&
          (latest_system_state_.mode != washbot::protocol5::RobotMode::Idle ||
           latest_system_state_.state != washbot::protocol5::TaskState::Idle)) {
        reason = "Protocol 5 parameter SET requires IDLE/IDLE";
        return false;
      }
      if (!allow_active_fault &&
          (latest_base_state_.safety_state == kSafetyEstop ||
          (latest_base_state_.status_flags & bit(3)) != 0U)) {
        reason = "physical emergency stop is active";
        return false;
      }
      if (boot_id != nullptr) {
        *boot_id = latest_base_state_.boot_id;
      }
      reason = "ready";
      return true;
    }
    if (profile_.kind != washbot::ProtocolProfileKind::AdvancedProtocol44) {
      reason = "maintenance services require protocol_version=4.4 or 5.0";
      return false;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!have_base_state_ ||
        seconds_since(last_base_state_ns_) * 1000.0 >= state_timeout_ms_)
    {
      reason = "BASE_STATE is unavailable or stale";
      return false;
    }
    const auto protocol44_snapshot = protocol44_session_->snapshot();
    if (latest_base_state_.session_id_echo != protocol44_snapshot.session_id ||
        !protocol44_snapshot.stop_echo_confirmed)
    {
      reason = "new session STOP has not been echoed";
      return false;
    }
    if (stopped_frame_count_ < stopped_confirm_frames_) {
      reason = "actual chassis velocity is not confirmed zero";
      return false;
    }
    const bool stopped_mode = latest_base_state_.control_mode ==
      static_cast<uint8_t>(ControlMode::Stop) ||
      latest_base_state_.control_mode ==
      static_cast<uint8_t>(ControlMode::Disable) ||
      (allow_active_fault && latest_base_state_.control_mode ==
      static_cast<uint8_t>(ControlMode::QuickStop));
    if (!stopped_mode)
    {
      reason = "control mode is not maintenance-safe";
      return false;
    }
    if (latest_base_state_.safety_state == kSafetyEstop ||
        (latest_base_state_.status_flags & bit(3)) != 0U)
    {
      reason = "physical emergency stop cannot be cleared by maintenance service";
      return false;
    }
    if ((latest_base_state_.status_flags & (bit(1) | bit(2))) != 0U) {
      reason = "command or communication timeout lock is still active";
      return false;
    }
    if (!allow_active_fault &&
        ((latest_base_state_.status_flags & kBasicFaultStatusMask) != 0U ||
        latest_base_state_.safety_state == kSafetyFaultStop))
    {
      reason = "active base fault blocks parameter modification";
      return false;
    }
    if (boot_id != nullptr) {
      *boot_id = latest_base_state_.boot_id;
    }
    reason = "ready";
    return true;
  }

  washbot::MaintenanceOutcome execute_maintenance(
    const washbot::MaintenanceRequest &request)
  {
    auto outcome = maintenance_manager_->execute(
      request,
      [this](const std::vector<uint8_t> &frame) {
        const bool sent = write_frame(frame);
        if (sent) {
          ++tx_frames_;
          ++maintenance_request_frames_;
        } else {
          ++tx_failures_;
        }
        return sent;
      });
    publish_maintenance_status();
    return outcome;
  }

  washbot::MaintenanceOutcome read_parameter(uint16_t param_id)
  {
    washbot::MaintenanceRequest request;
    request.type = MessageType::GetParam;
    request.param_id = param_id;
    return execute_maintenance(request);
  }

  static uint32_t set_request_value_bits(
    const washbot_msgs::srv::SetBaseParameter::Request &request)
  {
    if (request.value_type ==
        static_cast<uint8_t>(washbot::protocol4::ParameterValueType::Int32))
    {
      return static_cast<uint32_t>(request.int_value);
    }
    if (request.value_type ==
        static_cast<uint8_t>(washbot::protocol4::ParameterValueType::Float32))
    {
      uint32_t bits = 0U;
      static_assert(sizeof(bits) == sizeof(request.float_value));
      std::memcpy(&bits, &request.float_value, sizeof(bits));
      return bits;
    }
    return request.uint_value;
  }

  template<typename ResponseT>
  static void fill_report_values(
    const washbot::protocol4::ParamReport &report, ResponseT &response)
  {
    response.int_value = static_cast<int32_t>(report.value_bits);
    response.uint_value = report.value_bits;
    std::memcpy(&response.float_value, &report.value_bits, sizeof(report.value_bits));
    response.source = static_cast<uint8_t>(report.source);
    response.persisted = report.persisted;
    response.parameter_version = report.parameter_version;
  }

  template<typename ResponseT>
  static void fill_outcome(
    const washbot::MaintenanceOutcome &outcome, ResponseT &response)
  {
    response.transaction_id = outcome.transaction_id;
    response.result_code = static_cast<uint8_t>(outcome.result_code);
    response.error_code = outcome.error_code;
    response.message = outcome.message;
  }

  void get_parameter_callback(
    const std::shared_ptr<washbot_msgs::srv::GetBaseParameter::Request> request,
    std::shared_ptr<washbot_msgs::srv::GetBaseParameter::Response> response)
  {
    const washbot::ParameterRule *parameter_rule = profile_.kind ==
      washbot::ProtocolProfileKind::AdvancedProtocol5 ?
      washbot::find_protocol5_parameter_rule(request->param_id) :
      washbot::find_parameter_rule(request->param_id);
    if (parameter_rule == nullptr) {
      response->message = "param_id is not in the active protocol parameter whitelist";
      return;
    }
    std::string reason;
    if (!begin_maintenance_operation(reason)) {
      response->message = reason;
      return;
    }
    ScopeExit maintenance_scope([this]() {end_maintenance_operation();});
    if (!maintenance_admission(true, reason, nullptr, false, false)) {
      response->message = reason;
      return;
    }
    const auto outcome = read_parameter(request->param_id);
    fill_outcome(outcome, *response);
    if (!outcome.success || !outcome.has_report) {
      return;
    }
    response->success = true;
    response->value_type = static_cast<uint8_t>(outcome.report.value_type);
    fill_report_values(outcome.report, *response);
  }

  bool wait_for_reboot(uint64_t initial_generation)
  {
    maintenance_waiting_reboot_.store(true);
    publish_maintenance_status();
    std::unique_lock<std::mutex> lock(context_mutex_);
    const bool changed = context_condition_.wait_for(
      lock, std::chrono::milliseconds(maintenance_persist_reboot_timeout_ms_),
      [this, initial_generation]() {
        return boot_generation_.load() != initial_generation || !rclcpp::ok();
      });
    maintenance_waiting_reboot_.store(false);
    publish_maintenance_status();
    return changed && rclcpp::ok();
  }

  bool wait_for_maintenance_rearm(std::string &reason)
  {
    const auto deadline = SteadyClock::now() +
      std::chrono::milliseconds(maintenance_rearm_timeout_ms_);
    std::unique_lock<std::mutex> lock(context_mutex_);
    while (SteadyClock::now() < deadline) {
      if (maintenance_admission(true, reason, nullptr, false, false)) {
        return true;
      }
      context_condition_.wait_until(lock, deadline);
    }
    return maintenance_admission(true, reason, nullptr, false, false);
  }

  void set_parameter_callback(
    const std::shared_ptr<washbot_msgs::srv::SetBaseParameter::Request> request,
    std::shared_ptr<washbot_msgs::srv::SetBaseParameter::Response> response)
  {
    if (request->value_type >
        static_cast<uint8_t>(washbot::protocol4::ParameterValueType::Float32))
    {
      response->message = "value_type is invalid";
      return;
    }
    const auto value_type =
      static_cast<washbot::protocol4::ParameterValueType>(request->value_type);
    const uint32_t value_bits = set_request_value_bits(*request);
    std::string reason;
    const bool parameter_valid = profile_.kind ==
      washbot::ProtocolProfileKind::AdvancedProtocol5 ?
      washbot::validate_protocol5_parameter_value(
        request->param_id, value_type, value_bits, reason) :
      washbot::validate_parameter_value(
        request->param_id, value_type, value_bits, reason);
    if (!parameter_valid)
    {
      response->message = reason;
      return;
    }
    if (!begin_maintenance_operation(reason)) {
      response->message = reason;
      return;
    }
    ScopeExit maintenance_scope([this]() {end_maintenance_operation();});
    if (!maintenance_admission(false, reason)) {
      response->message = reason;
      return;
    }
    const uint64_t boot_generation_before = boot_generation_.load();
    washbot::MaintenanceRequest set_request;
    set_request.type = MessageType::SetParam;
    set_request.param_id = request->param_id;
    set_request.value_type = value_type;
    set_request.persist = request->persist;
    set_request.value_bits = value_bits;
    const auto set_outcome = execute_maintenance(set_request);
    fill_outcome(set_outcome, *response);
    response->applied = set_outcome.success;
    if (!set_outcome.success) {
      return;
    }

    const auto readback = read_parameter(request->param_id);
    if (!readback.success || !readback.has_report) {
      response->message = "SET ACK received but immediate PARAM_REPORT failed: " +
        readback.message;
      return;
    }
    fill_report_values(readback.report, *response);
    if (!washbot::validate_set_readback(
        readback.report, request->param_id, value_type, value_bits,
        set_outcome.parameter_version, request->persist, false, reason,
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5))
    {
      response->message =
        "SET ACK and immediate PARAM_REPORT are inconsistent: " + reason;
      return;
    }
    response->readback_verified = true;
    if (!request->persist || profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
      if (request->persist && !readback.report.persisted) {
        response->message = "Protocol 5 SET ACK did not confirm PERSISTED PARAM_REPORT";
        return;
      }
      response->success = true;
      response->message = request->persist ?
        "SET ACK, persistent write, and PARAM_REPORT verified" :
        "SET ACK and PARAM_REPORT verified";
      return;
    }

    if (!wait_for_reboot(boot_generation_before)) {
      response->message =
        "parameter applied and persisted, but reboot verification timed out";
      return;
    }
    if (!wait_for_maintenance_rearm(reason)) {
      response->message = "lower rebooted, but maintenance session did not rearm: " + reason;
      return;
    }
    const auto reboot_readback = read_parameter(request->param_id);
    if (!reboot_readback.success || !reboot_readback.has_report) {
      response->message = "post-reboot PARAM_REPORT failed: " + reboot_readback.message;
      return;
    }
    fill_report_values(reboot_readback.report, *response);
    if (!washbot::validate_set_readback(
        reboot_readback.report, request->param_id, value_type, value_bits,
        set_outcome.parameter_version, true, true, reason,
        profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5))
    {
      response->message =
        "post-reboot PARAM_REPORT does not match persisted SET: " + reason;
      return;
    }
    response->success = true;
    response->reboot_verified = true;
    response->message = "persistent SET verified after lower reboot";
  }

  void clear_fault_callback(
    const std::shared_ptr<washbot_msgs::srv::ClearBaseFault::Request> request,
    std::shared_ptr<washbot_msgs::srv::ClearBaseFault::Response> response)
  {
    const bool protocol5_clear_all =
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5 &&
      request->fault_mask == 0xFFFFFFFFU;
    const uint32_t clearable_mask = profile_.kind ==
      washbot::ProtocolProfileKind::AdvancedProtocol5 ?
      washbot::protocol5_clearable_fault_mask() : washbot::clearable_fault_mask();
    if (request->fault_mask == 0U ||
        (!protocol5_clear_all &&
        (request->fault_mask & ~clearable_mask) != 0U))
    {
      response->message = "fault_mask contains zero or non-clearable fault bits";
      return;
    }
    std::string reason;
    if (!begin_maintenance_operation(reason)) {
      response->message = reason;
      return;
    }
    ScopeExit maintenance_scope([this]() {end_maintenance_operation();});
    uint16_t boot_before = 0U;
    if (!maintenance_admission(true, reason, &boot_before, true, true)) {
      response->message = reason;
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
        response->remaining_fault_mask =
          protocol5_active_clear_fault_mask(
            latest_base_state_.status_flags) & request->fault_mask;
      } else {
        response->remaining_fault_mask =
          latest_base_state_.status_flags & request->fault_mask;
      }
    }
    washbot::MaintenanceRequest clear_request;
    clear_request.type = MessageType::ClearFault;
    clear_request.fault_mask = request->fault_mask;
    const auto outcome = execute_maintenance(clear_request);
    fill_outcome(outcome, *response);
    response->acknowledged = outcome.success;
    if (!outcome.success) {
      return;
    }

    uint64_t generation_after_ack = 0U;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      generation_after_ack = base_state_generation_;
    }

    const auto deadline = SteadyClock::now() +
      std::chrono::milliseconds(maintenance_state_confirm_timeout_ms_);
    std::unique_lock<std::mutex> context_lock(context_mutex_);
    bool received_fresh_state = false;
    while (SteadyClock::now() < deadline) {
      {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol5) {
          response->remaining_fault_mask =
            protocol5_active_clear_fault_mask(
              latest_base_state_.status_flags) & request->fault_mask;
          if (base_state_generation_ > generation_after_ack) {
            received_fresh_state = true;
            if (latest_base_state_.boot_id != boot_before) {
              response->message =
                "boot changed before CLEAR_FAULT state verification";
              return;
            }
            if (response->remaining_fault_mask == 0U) {
              response->success = true;
              response->state_verified = true;
              response->message =
                "CLEAR_FAULT ACK and fresh BASE_STATE verified";
              return;
            }
          }
        } else {
          response->remaining_fault_mask =
            latest_base_state_.status_flags & request->fault_mask;
          const auto verification = washbot::evaluate_clear_fault_state(
            latest_base_state_, base_state_generation_, generation_after_ack,
            boot_before, request->fault_mask);
          if (verification == washbot::ClearFaultVerification::BootChanged) {
            response->message = "boot changed before CLEAR_FAULT state verification";
            return;
          }
          if (verification !=
              washbot::ClearFaultVerification::WaitingForFreshState)
          {
            received_fresh_state = true;
          }
          if (verification == washbot::ClearFaultVerification::Verified) {
            response->success = true;
            response->state_verified = true;
            response->message =
              "CLEAR_FAULT ACK and fresh BASE_STATE verified";
            return;
          }
        }
      }
      context_condition_.wait_until(context_lock, deadline);
    }
    response->message = received_fresh_state ?
      "CLEAR_FAULT ACK received but fault condition remains active" :
      "CLEAR_FAULT ACK received but no fresh BASE_STATE arrived";
  }

  void publish_maintenance_status()
  {
    if (!maintenance_manager_ || !maintenance_status_pub_) {
      return;
    }
    const auto snapshot = maintenance_manager_->snapshot();
    washbot_msgs::msg::BaseMaintenanceStatus message;
    message.header.stamp = this->now();
    if (maintenance_waiting_reboot_.load()) {
      message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_WAITING_REBOOT;
      message.active = true;
      message.message = "waiting for lower reboot and persistent readback";
    } else {
      switch (snapshot.state) {
        case washbot::MaintenanceState::Idle:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_IDLE;
          break;
        case washbot::MaintenanceState::WaitingAck:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_WAITING_ACK;
          break;
        case washbot::MaintenanceState::WaitingReport:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_WAITING_REPORT;
          break;
        case washbot::MaintenanceState::Succeeded:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_SUCCEEDED;
          break;
        case washbot::MaintenanceState::Failed:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_FAILED;
          break;
        case washbot::MaintenanceState::Cancelled:
          message.state = washbot_msgs::msg::BaseMaintenanceStatus::STATE_CANCELLED;
          break;
      }
      message.active = snapshot.active;
      message.message = snapshot.message;
    }
    message.transaction_id = snapshot.transaction_id;
    message.request_type = static_cast<uint8_t>(snapshot.request_type);
    message.param_id = snapshot.param_id;
    message.attempt = snapshot.attempt;
    message.max_attempts = snapshot.max_attempts;
    message.result_code = snapshot.result_code;
    message.error_code = snapshot.error_code;
    message.parameter_version = snapshot.parameter_version;
    message.completed_transactions = snapshot.completed_transactions;
    message.failed_transactions = snapshot.failed_transactions;
    message.retries = snapshot.retries;
    message.late_or_mismatched_responses =
      snapshot.late_or_mismatched_responses;
    maintenance_status_pub_->publish(message);
  }

  void diagnostics_timer_callback()
  {
    washbot::Protocol5InertialSnapshot inertial_snapshot;
    const bool have_inertial_snapshot = protocol5_inertial_bridge_ != nullptr;
    if (have_inertial_snapshot) {
      const auto now = SteadyClock::now();
      protocol5_inertial_bridge_->tick(now);
      inertial_snapshot = protocol5_inertial_bridge_->snapshot(now);
      synchronize_protocol5_inertial_availability(inertial_snapshot);
    }
    publish_maintenance_status();
    publish_base_link_state(__func__);
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = this->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "washbot_base_driver/protocol" + protocol_version_;
    status.hardware_id = transport_ == "serial" ? serial_port_ : mcu_ip_;
    const auto link_order = link_publish_order_.stats();
    status.values.push_back(key_value("link_publish_seq", std::to_string(link_order.seq)));
    status.values.push_back(key_value("last_link_publish_stamp", std::to_string(link_order.stamp)));
    status.values.push_back(key_value("link_publish_reorder_count", std::to_string(link_order.reorder_count)));


    int64_t last_base_state_ns = 0;
    BaseState base_snapshot;
    bool have_base = false;
    int health_count = 0;
    bool stage_mismatch = false;
    washbot::OdometryDecision odometry_snapshot;
    bool fault_latched = false;
    int64_t fault_first_ns = 0;
    int64_t fault_last_ns = 0;
    uint32_t latched_fault_flags = 0;
    uint8_t latched_fault_safety_state = kSafetyNormal;
    bool have_ultrasonic = false;
    int64_t first_ultrasonic_ns = 0;
    int64_t last_ultrasonic_ns = 0;
    int ultrasonic_health_count = 0;
    uint8_t host_ultrasonic_stop_lock_mask = 0U;
    uint8_t host_ultrasonic_fault_lock_mask = 0U;
    UltrasonicState ultrasonic_snapshot;
    std::string ultrasonic_error;
    bool protocol44_semantic_valid = false;
    washbot::protocol4::Protocol44UltrasonicCoherenceSnapshot
      protocol44_coherence;
    int64_t ultrasonic_fault_first_ns = 0;
    int64_t ultrasonic_fault_last_ns = 0;
    bool have_device_info = false;
    bool have_system_state = false;
    int64_t last_device_info_ns = 0;
    int64_t last_system_state_ns = 0;
    washbot::protocol5::DeviceInfo device_info_snapshot;
    washbot::protocol5::SystemState system_state_snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_base_state_ns = last_base_state_ns_;
      have_base = have_base_state_;
      base_snapshot = latest_base_state_;
      health_count = startup_health_count_;
      stage_mismatch = protocol_stage_mismatch_;
      odometry_snapshot = latest_odometry_decision_;
      fault_latched = fault_latched_;
      fault_first_ns = fault_first_ns_;
      fault_last_ns = fault_last_ns_;
      latched_fault_flags = latched_fault_flags_;
      latched_fault_safety_state = latched_fault_safety_state_;
      have_ultrasonic = have_ultrasonic_state_;
      first_ultrasonic_ns = first_ultrasonic_state_ns_;
      last_ultrasonic_ns = last_ultrasonic_state_ns_;
      ultrasonic_health_count = ultrasonic_healthy_frame_count_;
      host_ultrasonic_stop_lock_mask = host_ultrasonic_interlock_.stop_mask();
      host_ultrasonic_fault_lock_mask = host_ultrasonic_interlock_.fault_mask();
      ultrasonic_snapshot = latest_ultrasonic_state_;
      ultrasonic_error = latest_ultrasonic_error_;
      protocol44_semantic_valid = latest_protocol44_semantic_valid_;
      protocol44_coherence = latest_protocol44_coherence_;
      ultrasonic_fault_first_ns = ultrasonic_fault_first_ns_;
      ultrasonic_fault_last_ns = ultrasonic_fault_last_ns_;
      have_device_info = have_device_info_;
      have_system_state = have_system_state_;
      last_device_info_ns = last_device_info_ns_;
      last_system_state_ns = last_system_state_ns_;
      device_info_snapshot = latest_device_info_;
      system_state_snapshot = latest_system_state_;
    }
    washbot::Protocol44SessionSnapshot protocol44_snapshot;
    const bool have_protocol44_snapshot = protocol44_session_ != nullptr;
    if (have_protocol44_snapshot) {
      protocol44_snapshot = protocol44_session_->snapshot();
    }
    washbot::Protocol44ControlModeSnapshot control_mode_snapshot;
    const bool have_control_mode_snapshot =
      protocol44_control_mode_ != nullptr;
    if (have_control_mode_snapshot) {
      control_mode_snapshot = protocol44_control_mode_->snapshot();
    }
    washbot::Protocol5RuntimeSnapshot protocol5_snapshot;
    const bool have_protocol5_snapshot = protocol5_runtime_ != nullptr;
    if (have_protocol5_snapshot) {
      protocol5_snapshot = protocol5_runtime_->snapshot();
    }
    washbot::Protocol5ModeStateSnapshot protocol5_mode_snapshot;
    const bool have_protocol5_mode_snapshot = protocol5_mode_state_ != nullptr;
    if (have_protocol5_mode_snapshot) {
      protocol5_mode_snapshot = protocol5_mode_state_->snapshot();
    }
    const double base_age = seconds_since(last_base_state_ns);
    const double ultrasonic_age = seconds_since(last_ultrasonic_ns);
    const double device_info_age = seconds_since(last_device_info_ns);
    const double system_state_age = seconds_since(last_system_state_ns);
    const bool ultrasonic_recent = have_ultrasonic &&
      ultrasonic_age * 1000.0 <= ultrasonic_timeout_ms_;
    const bool ultrasonic_channels_healthy =
      ultrasonic_recent &&
      ultrasonic_snapshot.valid_mask == kAllUltrasonicSensors &&
      ultrasonic_snapshot.fault_mask == 0U &&
      ultrasonic_health_count >= ultrasonic_valid_frames_;
    const bool ultrasonic_obstacle =
      ultrasonic_recent &&
      (profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 ?
      washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(
        ultrasonic_snapshot) :
      host_ultrasonic_stop_lock_mask != 0U);
    const auto protocol44_diagnostic_level =
      washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
        ultrasonic_recent, protocol44_semantic_valid,
        ultrasonic_snapshot, protocol44_coherence);
    const bool legacy_motion_allowed =
      session_ready_.load() &&
      (!protocol44_control_mode_ ||
      protocol44_control_mode_->velocity_unlocked()) &&
      have_base &&
      (base_snapshot.safety_state == kSafetyNormal ||
      base_snapshot.safety_state == kSafetySpeedLimited) &&
      (base_snapshot.status_flags & kStartupBlockingStatusMask) == 0U &&
      (profile_.kind != washbot::ProtocolProfileKind::BasicProtocol43 ||
        (ultrasonic_channels_healthy && !ultrasonic_obstacle));
    const bool motion_allowed = have_protocol5_snapshot ?
      protocol5_snapshot.communication_ready &&
      protocol5_mode_allows_motion_locked() &&
      (p6_ || (heading_safety_evidence_available() && !heading_pipeline_inhibited_.load())) &&
      !protocol5_snapshot.motion_inhibited &&
      !protocol5_snapshot.fresh_twist_required &&
      !protocol5_snapshot.communication_rearm_required :
      legacy_motion_allowed;
    const bool active_fault = have_base &&
      (((base_snapshot.status_flags & kBasicFaultStatusMask) != 0U) ||
      base_snapshot.safety_state == kSafetyFaultStop ||
      base_snapshot.safety_state == kSafetyEstop);
    if (have_protocol5_snapshot) {
      status.name = "washbot_base_driver/protocol5/communication";
      if (!transport_connected_.load()) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "transport disconnected";
      } else if (!std::isfinite(base_age) ||
        base_age * 1000.0 > state_timeout_ms_)
      {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "BASE_STATE unavailable";
      } else if (!protocol5_snapshot.communication_ready) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = protocol5_snapshot.reason;
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "Protocol 5 communication ready";
      }
    } else if (!transport_connected_.load()) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "transport disconnected";
    } else if (!std::isfinite(base_age) || base_age * 1000.0 > state_timeout_ms_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "BASE_STATE unavailable";
    } else if (active_fault) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "active base/encoder/driver/estop fault";
    } else if (stage_mismatch) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "Protocol 4.1 stage semantics mismatch";
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
      protocol44_diagnostic_level ==
      washbot::protocol4::Protocol44UltrasonicDiagnosticLevel::Error)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      if (!ultrasonic_recent) {
        status.message = "Protocol 4.4 ULTRASONIC_STATE unavailable or stale";
      } else if (!protocol44_semantic_valid) {
        status.message = "Protocol 4.4 ultrasonic semantic error";
      } else if (protocol44_coherence.confirmed) {
        status.message = "Protocol 4.4 BASE/ULTRASONIC contradiction";
      } else if (ultrasonic_snapshot.fault_mask != 0U) {
        status.message = "Protocol 4.4 ultrasonic sensor fault";
      } else if (ultrasonic_snapshot.hard_stop_mask != 0U) {
        status.message = "Protocol 4.4 ultrasonic hard stop";
      } else {
        status.message = "Protocol 4.4 ultrasonic directional stop";
      }
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 &&
      protocol44_diagnostic_level ==
      washbot::protocol4::Protocol44UltrasonicDiagnosticLevel::Warning)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message =
        protocol44_coherence.error !=
        washbot::protocol4::Protocol44UltrasonicCoherenceError::None ?
        "Protocol 4.4 BASE/ULTRASONIC coherence pending" :
        "Protocol 4.4 ultrasonic speed limited";
    } else if (profile_.enables_protocol42_odometry &&
      !odometry_snapshot.publish_odometry)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = std::string("wheel odometry ") +
        washbot::odometry_validity_state_name(odometry_snapshot.state) +
        "; /wheel/odom and TF are suppressed";
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 &&
      !ultrasonic_recent)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "ULTRASONIC_STATE unavailable or stale";
    } else if (profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 &&
      !ultrasonic_channels_healthy)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "Protocol 4.3 ultrasonic channel fault/degraded";
    } else if (
      profile_.kind == washbot::ProtocolProfileKind::BasicProtocol43 &&
      ultrasonic_obstacle)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "Protocol 4.3 lower controller obstacle stop";
    } else if (fault_latched) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "recent fault latched for post-event diagnosis";
    } else if (!session_ready_.load()) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "waiting for protocol4 session and healthy states";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "protocol4 link ready";
    }

    washbot::protocol4::ParserStats parser_stats;
    {
      std::lock_guard<std::mutex> lock(parser_mutex_);
      parser_stats = stream_parser_.stats();
    }
    std::string transport_error;
    {
      std::lock_guard<std::mutex> lock(transport_mutex_);
      transport_error = last_transport_error_;
    }

    status.values.push_back(key_value("protocol_version", protocol_version_));
    status.values.push_back(key_value(
        "protocol44_base_acceptance_authorized",
        protocol44_base_acceptance_authorized_ ? "true" : "false"));
    status.values.push_back(key_value(
      "ultrasonic_readiness_required",
      profile_.requires_ultrasonic_readiness ? "true" : "false"));
    status.values.push_back(key_value(
      "ultrasonic_ready",
      ultrasonic_channels_healthy && !ultrasonic_obstacle ? "true" : "false"));
    status.values.push_back(key_value(
      "ultrasonic_healthy_frames", std::to_string(ultrasonic_health_count)));
    status.values.push_back(key_value(
      "ultrasonic_state_age_s", std::to_string(ultrasonic_age)));
    const double ultrasonic_duration =
      first_ultrasonic_ns > 0 && last_ultrasonic_ns > first_ultrasonic_ns ?
      static_cast<double>(last_ultrasonic_ns - first_ultrasonic_ns) / 1.0e9 :
      0.0;
    const double ultrasonic_rate =
      ultrasonic_duration > 0.0 ?
      static_cast<double>(ultrasonic_state_frames_.load() - 1U) /
      ultrasonic_duration : 0.0;
    status.values.push_back(key_value(
      "ultrasonic_frame_rate_hz", std::to_string(ultrasonic_rate)));
    status.values.push_back(key_value(
      "ultrasonic_valid_mask", hexadecimal(ultrasonic_snapshot.valid_mask)));
    status.values.push_back(key_value(
      "ultrasonic_active_mask", hexadecimal(ultrasonic_snapshot.active_mask)));
    status.values.push_back(key_value(
      "ultrasonic_warning_mask", hexadecimal(ultrasonic_snapshot.warning_mask)));
    status.values.push_back(key_value(
      "ultrasonic_stop_mask", hexadecimal(ultrasonic_snapshot.stop_mask)));
    status.values.push_back(key_value(
      "ultrasonic_hard_stop_mask",
      hexadecimal(ultrasonic_snapshot.hard_stop_mask)));
    status.values.push_back(key_value(
      "ultrasonic_fault_mask", hexadecimal(ultrasonic_snapshot.fault_mask)));
    status.values.push_back(key_value(
      "ultrasonic_safety_state",
      std::to_string(static_cast<unsigned int>(ultrasonic_snapshot.safety_state))));
    status.values.push_back(key_value(
      "ultrasonic_forward_limit_mm_s",
      std::to_string(ultrasonic_snapshot.forward_limit_mm_s)));
    status.values.push_back(key_value(
      "ultrasonic_reverse_limit_mm_s",
      std::to_string(ultrasonic_snapshot.reverse_limit_mm_s)));
    status.values.push_back(key_value(
      "ultrasonic_rotation_limit_mrad_s",
      std::to_string(ultrasonic_snapshot.rotation_limit_mrad_s)));
    status.values.push_back(key_value(
      "host_ultrasonic_stop_lock_mask",
      hexadecimal(host_ultrasonic_stop_lock_mask)));
    status.values.push_back(key_value(
      "host_ultrasonic_fault_lock_mask",
      hexadecimal(host_ultrasonic_fault_lock_mask)));
    status.values.push_back(key_value(
      "host_ultrasonic_blocked_commands",
      std::to_string(host_ultrasonic_blocked_commands_.load())));
    status.values.push_back(key_value("ultrasonic_last_error", ultrasonic_error));
    status.values.push_back(key_value(
      "protocol44_ultrasonic_diagnostic_level",
      profile_.kind == washbot::ProtocolProfileKind::AdvancedProtocol44 ?
      washbot::protocol4::protocol44_ultrasonic_diagnostic_level_name(
        protocol44_diagnostic_level) : "not_applicable"));
    status.values.push_back(key_value(
      "protocol44_ultrasonic_semantic_valid",
      protocol44_semantic_valid ? "true" : "false"));
    status.values.push_back(key_value(
      "protocol44_cross_frame_error",
      washbot::protocol4::protocol44_ultrasonic_coherence_error_name(
        protocol44_coherence.error)));
    status.values.push_back(key_value(
      "protocol44_cross_frame_observations",
      std::to_string(protocol44_coherence.consecutive_observations)));
    status.values.push_back(key_value(
      "protocol44_cross_frame_confirmed",
      protocol44_coherence.confirmed ? "true" : "false"));
    status.values.push_back(key_value(
      "base_ultrasonic_limited_flag",
      have_base &&
      (base_snapshot.status_flags & kStatusUltrasonicLimited) != 0U ?
      "true" : "false"));
    status.values.push_back(key_value(
      "base_ultrasonic_stop_flag",
      have_base &&
      (base_snapshot.status_flags & kStatusUltrasonicStop) != 0U ?
      "true" : "false"));
    status.values.push_back(key_value(
      "base_ultrasonic_fault_flag",
      have_base &&
      (base_snapshot.status_flags & kStatusUltrasonicFault) != 0U ?
      "true" : "false"));
    status.values.push_back(key_value(
      "base_ultrasonic_stale_flag",
      have_base &&
      (base_snapshot.status_flags & kStatusUltrasonicStale) != 0U ?
      "true" : "false"));
    status.values.push_back(key_value(
      "ultrasonic_fault_first_age_s",
      std::to_string(seconds_since(ultrasonic_fault_first_ns))));
    status.values.push_back(key_value(
      "ultrasonic_fault_last_age_s",
      std::to_string(seconds_since(ultrasonic_fault_last_ns))));
    status.values.push_back(key_value(
      "obstacle_stop_active", ultrasonic_obstacle ? "true" : "false"));
    status.values.push_back(key_value(
      "motion_allowed", motion_allowed ? "true" : "false"));
    status.values.push_back(key_value(
      "heading_safety_evidence", !have_protocol5_snapshot || p6_ ? "not_applicable" :
      heading_safety_evidence_available() ? "synthetic_isolated" : "unavailable"));
    for (std::size_t index = 0; index < 4U; ++index) {
      status.values.push_back(key_value(
        "us" + std::to_string(index) + "_healthy",
        (ultrasonic_snapshot.valid_mask & (1U << index)) != 0U ?
        "true" : "false"));
      status.values.push_back(key_value(
        "us" + std::to_string(index) + "_distance_mm",
        have_ultrasonic ?
        std::to_string(ultrasonic_snapshot.distance_mm[index]) :
        "not_available"));
    }
    status.values.push_back(key_value("transport", transport_));
    status.values.push_back(key_value(
      "verify_mcu_ip", verify_mcu_ip_ ? "true" : "false"));
    status.values.push_back(key_value(
      "verify_mcu_port", verify_mcu_port_ ? "true" : "false"));
    status.values.push_back(key_value("transport_connected", transport_connected_.load() ? "true" : "false"));
    status.values.push_back(key_value("last_transport_error", transport_error));
    status.values.push_back(key_value(
      "session_id", std::to_string(session_id_.load())));
    status.values.push_back(key_value("session_ready", session_ready_.load() ? "true" : "false"));
    status.values.push_back(key_value(
      "protocol5_communication_state",
      have_protocol5_snapshot ?
      washbot::protocol5_communication_state_name(
        protocol5_snapshot.communication_state) : "not_applicable"));
    status.values.push_back(key_value(
      "protocol5_communication_ready",
      have_protocol5_snapshot && protocol5_snapshot.communication_ready ?
      "true" : "false"));
    status.values.push_back(key_value(
      "protocol5_communication_reason",
      have_protocol5_snapshot ? protocol5_snapshot.reason : "not_applicable"));
    status.values.push_back(key_value(
      "protocol5_command_generation",
      have_protocol5_snapshot ?
      std::to_string(protocol5_snapshot.command_generation) : "not_applicable"));
    status.values.push_back(key_value(
      "protocol5_motion_inhibit_reasons",
      have_protocol5_snapshot ?
      hexadecimal(protocol5_snapshot.motion_inhibit_reasons) : "not_applicable"));
    status.values.push_back(key_value(
      "fresh_twist_required",
      have_protocol5_snapshot && protocol5_snapshot.fresh_twist_required ?
      "true" : "false"));
    status.values.push_back(key_value(
      "communication_rearm_required",
      have_protocol5_snapshot &&
      protocol5_snapshot.communication_rearm_required ? "true" : "false"));
    status.values.push_back(key_value(
      "mode_transition_pending",
      have_protocol5_snapshot && protocol5_snapshot.mode_transition_pending ?
      "true" : "false"));
    status.values.push_back(key_value(
      "protocol44_stop_echo_confirmed",
      have_protocol44_snapshot && protocol44_snapshot.stop_echo_confirmed ?
      "true" : "false"));
    status.values.push_back(key_value(
      "protocol44_session_state",
      have_protocol44_snapshot ?
      washbot::protocol44_session_state_name(protocol44_snapshot.state) :
      "not_applicable"));
    status.values.push_back(key_value(
      "protocol44_session_reason",
      have_protocol44_snapshot ? protocol44_snapshot.reason : "not_applicable"));
    status.values.push_back(key_value(
      "protocol44_requested_control_mode",
      have_control_mode_snapshot ?
      washbot::protocol44_control_mode_name(control_mode_snapshot.requested_mode) :
      "not_applicable"));
    status.values.push_back(key_value(
      "protocol44_control_mode_pending",
      have_control_mode_snapshot && control_mode_snapshot.pending ?
      "true" : "false"));
    status.values.push_back(key_value(
      "protocol44_control_mode_completed",
      have_control_mode_snapshot && control_mode_snapshot.completed ?
      "true" : "false"));
    status.values.push_back(key_value(
      "protocol44_control_mode_reason",
      have_control_mode_snapshot ?
      control_mode_snapshot.reason : "not_applicable"));
    status.values.push_back(key_value(
      "protocol44_base_healthy_frames",
      std::to_string(protocol44_snapshot.healthy_base_frames)));
    status.values.push_back(key_value(
      "protocol44_ultrasonic_healthy_frames",
      std::to_string(protocol44_snapshot.healthy_ultrasonic_frames)));
    status.values.push_back(key_value(
      "protocol44_stopped_frames",
      std::to_string(protocol44_snapshot.stopped_frames)));
    status.values.push_back(key_value("healthy_frames", std::to_string(health_count)));
    status.values.push_back(key_value("last_tx_seq", std::to_string(last_tx_seq_.load())));
    status.values.push_back(key_value("tx_frames", std::to_string(tx_frames_.load())));
    status.values.push_back(key_value("tx_failures", std::to_string(tx_failures_.load())));
    status.values.push_back(key_value("base_state_frames", std::to_string(base_state_frames_.load())));
    status.values.push_back(key_value("ultrasonic_state_frames", std::to_string(ultrasonic_state_frames_.load())));
    status.values.push_back(key_value(
      "parser_crc_errors",
      std::to_string(parser_stats.crc_errors + udp_crc_errors_.load())));
    status.values.push_back(key_value(
      "parser_version_errors",
      std::to_string(parser_stats.version_errors + udp_version_errors_.load())));
    status.values.push_back(key_value(
      "parser_length_errors",
      std::to_string(parser_stats.length_errors + udp_length_errors_.load())));
    if (protocol5_runtime_ && !p6_) {
      status.values.push_back(key_value(
        "bench_trace_frames", std::to_string(bench_trace_frames_.load())));
      status.values.push_back(key_value(
        "base_source_behind_frames", std::to_string(protocol5_base_source_behind_.load())));
      status.values.push_back(key_value(
        "system_source_behind_frames", std::to_string(protocol5_system_source_behind_.load())));
      status.values.push_back(key_value(
        "base_source_reference_unavailable_frames",
        std::to_string(protocol5_base_reference_unavailable_.load())));
      status.values.push_back(key_value(
        "base_echo_unverified_frames", std::to_string(protocol5_base_echo_unverified_.load())));
      status.values.push_back(key_value(
        "imu_source_rejected_frames", std::to_string(protocol5_imu_source_rejected_.load())));
      status.values.push_back(key_value(
        "ultrasonic_source_rejected_frames",
        std::to_string(protocol5_ultrasonic_source_rejected_.load())));
    }
    status.values.push_back(key_value("invalid_datagrams", std::to_string(invalid_datagrams_.load())));
    status.values.push_back(key_value("invalid_payloads", std::to_string(invalid_payload_frames_.load())));
    status.values.push_back(key_value("duplicate_rx", std::to_string(duplicate_rx_frames_.load())));
    status.values.push_back(key_value("old_rx", std::to_string(old_rx_frames_.load())));
    status.values.push_back(key_value("seq_conflict_rx", std::to_string(seq_conflict_rx_frames_.load())));
    if (maintenance_manager_) {
      const auto maintenance = maintenance_manager_->snapshot();
      status.values.push_back(key_value(
        "maintenance_state",
        washbot::maintenance_state_name(maintenance.state)));
      status.values.push_back(key_value(
        "maintenance_active", maintenance.active ? "true" : "false"));
      status.values.push_back(key_value(
        "maintenance_transaction_id",
        std::to_string(maintenance.transaction_id)));
      status.values.push_back(key_value(
        "maintenance_completed",
        std::to_string(maintenance.completed_transactions)));
      status.values.push_back(key_value(
        "maintenance_failed",
        std::to_string(maintenance.failed_transactions)));
      status.values.push_back(key_value(
        "maintenance_retries", std::to_string(maintenance.retries)));
      status.values.push_back(key_value(
        "maintenance_late_or_mismatched",
        std::to_string(maintenance.late_or_mismatched_responses)));
      status.values.push_back(key_value(
        "maintenance_message", maintenance.message));
    }
    status.values.push_back(key_value("unexpected_udp_sources", std::to_string(unexpected_udp_sources_.load())));
    status.values.push_back(key_value("reconnect_attempts", std::to_string(reconnect_attempts_.load())));
    status.values.push_back(key_value("reconnect_successes", std::to_string(reconnect_successes_.load())));
    status.values.push_back(key_value(
      "last_protocol_frame_age_s", std::to_string(seconds_since(last_valid_protocol_rx_ns_.load()))));
    status.values.push_back(key_value(
      "protocol_stage_mismatch", stage_mismatch ? "true" : "false"));
    status.values.push_back(key_value(
      "odometry_state",
      washbot::odometry_validity_state_name(odometry_snapshot.state)));
    status.values.push_back(key_value(
      "odometry_reason", odometry_snapshot.reason));
    status.values.push_back(key_value(
      "fault_latched", fault_latched ? "true" : "false"));
    status.values.push_back(key_value(
      "latched_fault_flags", hexadecimal(latched_fault_flags)));
    status.values.push_back(key_value(
      "latched_fault_safety_state",
      std::to_string(latched_fault_safety_state)));
    status.values.push_back(key_value(
      "fault_first_age_s", std::to_string(seconds_since(fault_first_ns))));
    status.values.push_back(key_value(
      "fault_last_age_s", std::to_string(seconds_since(fault_last_ns))));
    if (have_base) {
      status.values.push_back(key_value("boot_id", std::to_string(base_snapshot.boot_id)));
      status.values.push_back(key_value("session_id_echo", std::to_string(base_snapshot.session_id_echo)));
      status.values.push_back(key_value("cmd_seq_echo", std::to_string(base_snapshot.cmd_seq_echo)));
      status.values.push_back(key_value("cmd_age_ms", std::to_string(base_snapshot.cmd_age_ms)));
      status.values.push_back(key_value("safety_state", std::to_string(base_snapshot.safety_state)));
      status.values.push_back(key_value("status_flags", hexadecimal(base_snapshot.status_flags)));
      status.values.push_back(key_value(
        "wheel_odom_valid",
        odometry_snapshot.publish_odometry ? "true" : "false"));
      status.values.push_back(key_value("battery_mv", std::to_string(base_snapshot.battery_mv)));
    }
    array.status.push_back(std::move(status));
    if (have_protocol5_snapshot) {
      diagnostic_msgs::msg::DiagnosticStatus base_status;
      base_status.name = "washbot_base_driver/protocol5/base";
      base_status.hardware_id = transport_ == "serial" ? serial_port_ : mcu_ip_;
      if (!have_base || base_age * 1000.0 > state_timeout_ms_) {
        base_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        base_status.message = "BASE_STATE unavailable or stale";
      } else if (active_fault) {
        base_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        base_status.message = "base safety fault";
      } else if (!odometry_snapshot.publish_odometry) {
        base_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        base_status.message = "wheel odometry unavailable";
      } else {
        base_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        base_status.message = "base state available";
      }
      base_status.values.push_back(key_value(
          "state_age_s", std::to_string(base_age)));
      base_status.values.push_back(key_value(
          "safety_state", have_base ?
          std::to_string(base_snapshot.safety_state) : "not_available"));
      base_status.values.push_back(key_value(
          "status_flags", have_base ?
          hexadecimal(base_snapshot.status_flags) : "not_available"));
      base_status.values.push_back(key_value(
          "odom_availability",
          availability_name(protocol5_snapshot.odom_availability)));
      base_status.values.push_back(key_value(
          "base_state_frames", std::to_string(base_state_frames_.load())));
      array.status.push_back(std::move(base_status));

      diagnostic_msgs::msg::DiagnosticStatus ultrasonic_status;
      ultrasonic_status.name = "washbot_base_driver/protocol5/ultrasonic";
      ultrasonic_status.hardware_id =
        transport_ == "serial" ? serial_port_ : mcu_ip_;
      if (protocol5_snapshot.ultrasonic_availability ==
        washbot::Protocol5SensorAvailability::Fault)
      {
        ultrasonic_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        ultrasonic_status.message = "ultrasonic sensor fault";
      } else if (protocol5_snapshot.ultrasonic_availability !=
        washbot::Protocol5SensorAvailability::Available)
      {
        ultrasonic_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        ultrasonic_status.message = std::string("ultrasonic ") +
          availability_name(protocol5_snapshot.ultrasonic_availability);
      } else if ((protocol5_snapshot.motion_inhibit_reasons &
        washbot::protocol5_inhibit_bit(
          washbot::Protocol5MotionInhibitReason::UltrasonicDanger)) != 0U)
      {
        ultrasonic_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        ultrasonic_status.message = "ultrasonic danger inhibits motion";
      } else {
        ultrasonic_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        ultrasonic_status.message = "ultrasonic state available";
      }
      ultrasonic_status.values.push_back(key_value(
          "availability",
          availability_name(protocol5_snapshot.ultrasonic_availability)));
      ultrasonic_status.values.push_back(key_value(
          "state_age_s", std::to_string(ultrasonic_age)));
      ultrasonic_status.values.push_back(key_value(
          "valid_mask", hexadecimal(ultrasonic_snapshot.valid_mask)));
      ultrasonic_status.values.push_back(key_value(
          "stop_mask", hexadecimal(ultrasonic_snapshot.stop_mask)));
      ultrasonic_status.values.push_back(key_value(
          "fault_mask", hexadecimal(ultrasonic_snapshot.fault_mask)));
      ultrasonic_status.values.push_back(key_value(
          "state_frames", std::to_string(ultrasonic_state_frames_.load())));
      ultrasonic_status.values.push_back(key_value(
          "reserved_mask_frames",
          std::to_string(ultrasonic_reserved_mask_frames_.load())));
      array.status.push_back(std::move(ultrasonic_status));

      diagnostic_msgs::msg::DiagnosticStatus device_status;
      device_status.name = "washbot_base_driver/protocol5/device_info";
      device_status.hardware_id =
        transport_ == "serial" ? serial_port_ : mcu_ip_;
      const uint32_t missing_required_capabilities = have_device_info ?
        device_info_required_capability_mask_ & ~device_info_snapshot.capability_bits :
        device_info_required_capability_mask_;
      const bool admission = protocol5_device_info_admitted_.load() &&
        have_device_info &&
        device_info_age * 1000.0 < device_info_timeout_ms_;
      if (!admission) {
        device_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        device_status.message = "DEVICE_INFO not admitted or stale";
      } else if (missing_required_capabilities != 0U) {
        device_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        device_status.message = "required capability not advertised";
      } else {
        device_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        device_status.message = "device identity admitted";
      }
      device_status.values.push_back(key_value(
          "state_age_s", std::to_string(device_info_age)));
      device_status.values.push_back(key_value(
          "profile", have_device_info ?
          std::to_string(device_info_snapshot.protocol_profile_major) + "." +
          std::to_string(device_info_snapshot.protocol_profile_minor) :
          "not_available"));
      device_status.values.push_back(key_value(
          "firmware", have_device_info ?
          std::to_string(device_info_snapshot.firmware_major) + "." +
          std::to_string(device_info_snapshot.firmware_minor) + "." +
          std::to_string(device_info_snapshot.firmware_patch) :
          "not_available"));
      device_status.values.push_back(key_value(
          "hardware_revision", have_device_info ?
          std::to_string(device_info_snapshot.hardware_revision) :
          "not_available"));
      device_status.values.push_back(key_value(
          "capability_bits", have_device_info ?
          hexadecimal(device_info_snapshot.capability_bits) : "not_available"));
      device_status.values.push_back(key_value(
          "admitted", admission ? "true" : "false"));
      device_status.values.push_back(key_value(
          "required_capability_bits",
          hexadecimal(device_info_required_capability_mask_)));
      device_status.values.push_back(key_value("hardware_profile", hardware_profile_));
      device_status.values.push_back(key_value(
          "development_profile", hardware_profile_ == "motion_only" ? "true" : "false"));
      device_status.values.push_back(key_value(
          "absent_actuators", hardware_profile_ == "motion_only" ? "Camera,Spray" : "none"));
      device_status.values.push_back(key_value(
          "missing_required_capabilities",
          hexadecimal(missing_required_capabilities)));
      device_status.values.push_back(key_value(
          "build_id", have_device_info ?
          std::to_string(device_info_snapshot.build_id) : "not_available"));
      device_status.values.push_back(key_value(
          "state_frames", std::to_string(device_info_frames_.load())));
      array.status.push_back(std::move(device_status));

      diagnostic_msgs::msg::DiagnosticStatus system_status;
      system_status.name = "washbot_base_driver/protocol5/system_state";
      system_status.hardware_id =
        transport_ == "serial" ? serial_port_ : mcu_ip_;
      if (!have_system_state ||
        system_state_age * 1000.0 > system_state_timeout_ms_)
      {
        system_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        system_status.message = "SYSTEM_STATE unavailable or stale";
      } else if (!protocol5_fault_code_known(system_state_snapshot.fault_code)) {
        system_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        system_status.message = "SYSTEM_STATE reports unsupported fault_code";
      } else if (system_state_snapshot.fault_code != 0U) {
        system_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        system_status.message = "SYSTEM_STATE reports a fault";
      } else {
        system_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        system_status.message = "system state available";
      }
      system_status.values.push_back(key_value(
          "state_age_s", std::to_string(system_state_age)));
      system_status.values.push_back(key_value(
          "boot_id", have_system_state ?
          std::to_string(system_state_snapshot.boot_id) : "not_available"));
      system_status.values.push_back(key_value(
          "session_id_echo", have_system_state ?
          std::to_string(system_state_snapshot.session_id_echo) :
          "not_available"));
      system_status.values.push_back(key_value(
          "mode", have_system_state ?
          std::to_string(static_cast<uint8_t>(system_state_snapshot.mode)) :
          "not_available"));
      system_status.values.push_back(key_value(
          "task_state", have_system_state ?
          std::to_string(static_cast<uint8_t>(system_state_snapshot.state)) :
          "not_available"));
      system_status.values.push_back(key_value(
          "camera_target", have_system_state ?
          std::to_string(static_cast<uint8_t>(
            system_state_snapshot.camera_target)) : "not_available"));
      system_status.values.push_back(key_value(
          "camera_state", have_system_state ?
          std::to_string(static_cast<uint8_t>(
            system_state_snapshot.camera_state)) : "not_available"));
      system_status.values.push_back(key_value(
          "fault_code", have_system_state ?
          hexadecimal(system_state_snapshot.fault_code) : "not_available"));
      system_status.values.push_back(key_value(
          "state_frames", std::to_string(system_state_frames_.load())));
      array.status.push_back(std::move(system_status));

      diagnostic_msgs::msg::DiagnosticStatus command_status;
      command_status.name = "washbot_base_driver/protocol5/mode_camera_echo";
      command_status.hardware_id =
        transport_ == "serial" ? serial_port_ : mcu_ip_;
      command_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      command_status.message = "mode and camera targets idle";
      if (have_protocol5_mode_snapshot) {
        const auto &mode = protocol5_mode_snapshot.mode;
        const auto &camera = protocol5_mode_snapshot.camera;
        if ((mode.has_request && !mode.echo_matches) ||
          (camera.has_request && !camera.echo_matches))
        {
          command_status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          command_status.message = "waiting for mode or camera echo";
        }
        if (mode.has_actual_mode &&
          (mode.task_state == washbot::protocol5::TaskState::Error ||
          mode.task_state == washbot::protocol5::TaskState::NotImplemented))
        {
          command_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          command_status.message = "mode task state rejects execution";
        }
        if (camera.has_request && camera.semantic_state ==
          washbot::Protocol5CameraSemanticState::AcceptedUnverified)
        {
          command_status.level = std::max<uint8_t>(
            command_status.level,
            diagnostic_msgs::msg::DiagnosticStatus::WARN);
          command_status.message = "camera target accepted without verification";
        }
        if (camera.has_request && camera.semantic_state ==
          washbot::Protocol5CameraSemanticState::Fault)
        {
          command_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          command_status.message = "camera target execution fault";
        }
        command_status.values.push_back(key_value(
            "mode_has_request", mode.has_request ? "true" : "false"));
        command_status.values.push_back(key_value(
            "mode_requested", mode.has_request ?
            std::to_string(static_cast<uint8_t>(mode.requested_mode)) :
            "not_requested"));
        command_status.values.push_back(key_value(
            "mode_actual", mode.has_actual_mode ?
            std::to_string(static_cast<uint8_t>(mode.actual_mode)) :
            "not_available"));
        command_status.values.push_back(key_value(
            "mode_echo_matches", mode.echo_matches ? "true" : "false"));
        command_status.values.push_back(key_value(
            "mode_acknowledged", mode.acknowledged ? "true" : "false"));
        command_status.values.push_back(key_value(
            "mode_causally_confirmed", p6_ || protocol5_mode_causality_.confirmed(
              protocol5_mode_snapshot.boot_id, protocol5_mode_snapshot.session_id,
              mode.request_generation) ? "true" : "false"));
        command_status.values.push_back(key_value(
            "mode_command_session", std::to_string(mode.command_session_id)));
        command_status.values.push_back(key_value(
            "camera_has_request", camera.has_request ? "true" : "false"));
        command_status.values.push_back(key_value(
            "camera_requested", camera.has_request ?
            std::to_string(static_cast<uint8_t>(camera.requested_target)) :
            "not_requested"));
        command_status.values.push_back(key_value(
            "camera_actual", camera.has_actual_target ?
            std::to_string(static_cast<uint8_t>(camera.actual_target)) :
            "not_available"));
        command_status.values.push_back(key_value(
            "camera_echo_matches", camera.echo_matches ? "true" : "false"));
        command_status.values.push_back(key_value(
            "camera_semantic_state",
            washbot::protocol5_camera_semantic_state_name(
              camera.semantic_state)));
      }
      command_status.values.push_back(key_value(
          "mode_command_tx_frames",
          std::to_string(mode_command_tx_frames_.load())));
      command_status.values.push_back(key_value(
          "camera_command_tx_frames",
          std::to_string(camera_command_tx_frames_.load())));
      array.status.push_back(std::move(command_status));

      diagnostic_msgs::msg::DiagnosticStatus error_status;
      error_status.name = "washbot_base_driver/protocol5/errors";
      error_status.hardware_id =
        transport_ == "serial" ? serial_port_ : mcu_ip_;
      const uint64_t duplicate_frames = duplicate_rx_frames_.load();
      const uint64_t old_frames = old_rx_frames_.load();
      const uint64_t discard_delta = protocol5_snapshot.discarded_frames -
        last_protocol5_diagnostic_discarded_frames_;
      const uint64_t duplicate_delta = duplicate_frames -
        last_protocol5_diagnostic_duplicate_frames_;
      const uint64_t old_delta = old_frames -
        last_protocol5_diagnostic_old_frames_;
      const bool new_error =
        discard_delta != 0U || duplicate_delta != 0U || old_delta != 0U;
      error_status.level = new_error ?
        diagnostic_msgs::msg::DiagnosticStatus::WARN :
        diagnostic_msgs::msg::DiagnosticStatus::OK;
      error_status.message = new_error ?
        "Protocol 5 receive errors increased" :
        "Protocol 5 receive counters stable";
      error_status.values.push_back(key_value(
          "discarded_frames",
          std::to_string(protocol5_snapshot.discarded_frames)));
      error_status.values.push_back(key_value(
          "discarded_since_last_report", std::to_string(discard_delta)));
      error_status.values.push_back(key_value(
          "crc_discarded_frames",
          std::to_string(protocol5_snapshot.crc_discarded_frames)));
      error_status.values.push_back(key_value(
          "length_discarded_frames",
          std::to_string(protocol5_snapshot.length_discarded_frames)));
      error_status.values.push_back(key_value(
          "semantic_invalid_frames",
          std::to_string(protocol5_snapshot.semantic_invalid_frames)));
      error_status.values.push_back(key_value(
          "unknown_type_frames",
          std::to_string(protocol5_snapshot.unknown_type_frames)));
      error_status.values.push_back(key_value(
          "unknown_enum_frames",
          std::to_string(protocol5_snapshot.unknown_enum_frames)));
      error_status.values.push_back(key_value(
          "duplicate_rx", std::to_string(duplicate_frames)));
      error_status.values.push_back(key_value(
          "old_rx", std::to_string(old_frames)));
      array.status.push_back(std::move(error_status));
      last_protocol5_diagnostic_discarded_frames_ =
        protocol5_snapshot.discarded_frames;
      last_protocol5_diagnostic_duplicate_frames_ = duplicate_frames;
      last_protocol5_diagnostic_old_frames_ = old_frames;
    }
    if (have_inertial_snapshot) {
      const auto append_sensor_status = [this, &array](
        const char *sensor_name,
        const washbot::Protocol5SensorDiagnostics &sensor,
        uint64_t published_frames)
        {
          diagnostic_msgs::msg::DiagnosticStatus sensor_status;
          sensor_status.name =
            std::string("washbot_base_driver/protocol5/") + sensor_name;
          sensor_status.hardware_id =
            transport_ == "serial" ? serial_port_ : mcu_ip_;
          if (sensor.availability ==
            washbot::Protocol5SensorAvailability::Fault)
          {
            sensor_status.level =
              diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            sensor_status.message = std::string(sensor_name) + " sensor fault";
          } else if (sensor.availability ==
            washbot::Protocol5SensorAvailability::Available)
          {
            sensor_status.level = sensor.last_saturated ?
              diagnostic_msgs::msg::DiagnosticStatus::WARN :
              diagnostic_msgs::msg::DiagnosticStatus::OK;
            sensor_status.message = sensor.last_saturated ?
              std::string(sensor_name) + " available but saturated" :
              std::string(sensor_name) + " available";
          } else {
            sensor_status.level =
              diagnostic_msgs::msg::DiagnosticStatus::WARN;
            sensor_status.message =
              std::string(sensor_name) + " " +
              availability_name(sensor.availability);
          }
          sensor_status.values.push_back(key_value(
              "availability", availability_name(sensor.availability)));
          sensor_status.values.push_back(key_value(
              "received_frames", std::to_string(sensor.received_frames)));
          sensor_status.values.push_back(key_value(
              "valid_frames", std::to_string(sensor.valid_frames)));
          sensor_status.values.push_back(key_value(
              "invalid_frames", std::to_string(sensor.invalid_frames)));
          sensor_status.values.push_back(key_value(
              "fault_frames", std::to_string(sensor.fault_frames)));
          sensor_status.values.push_back(key_value(
              "saturated_frames", std::to_string(sensor.saturated_frames)));
          sensor_status.values.push_back(key_value(
              "stale_events", std::to_string(sensor.stale_events)));
          sensor_status.values.push_back(key_value(
              "time_mapping_failures",
              std::to_string(sensor.time_mapping_failures)));
          sensor_status.values.push_back(key_value(
              "out_of_order_frames",
              std::to_string(sensor.out_of_order_frames)));
          sensor_status.values.push_back(key_value(
              "published_frames", std::to_string(published_frames)));
          sensor_status.values.push_back(key_value(
              "last_sequence",
              sensor.have_last_frame ?
              std::to_string(sensor.last_sequence) : "not_available"));
          sensor_status.values.push_back(key_value(
              "last_stamp_ms",
              sensor.have_last_frame ?
              std::to_string(sensor.last_stamp_ms) : "not_available"));
          sensor_status.values.push_back(key_value(
              "last_status",
              sensor.have_last_frame ?
              hexadecimal(sensor.last_status) : "not_available"));
          sensor_status.values.push_back(key_value(
              "last_calib_state",
              sensor.have_last_frame ?
              std::to_string(sensor.last_calib_state) : "not_available"));
          sensor_status.values.push_back(key_value(
              "last_calibrated",
              sensor.last_calibrated ? "true" : "false"));
          sensor_status.values.push_back(key_value(
              "last_saturated",
              sensor.last_saturated ? "true" : "false"));
          sensor_status.values.push_back(key_value(
              "last_temperature_c",
              sensor.last_temperature_available ?
              std::to_string(sensor.last_temperature_c) : "not_available"));
          sensor_status.values.push_back(key_value(
              "last_valid_age_ms",
              sensor.last_valid_age_ms >= 0 ?
              std::to_string(sensor.last_valid_age_ms) : "not_available"));
          array.status.push_back(std::move(sensor_status));
        };
      append_sensor_status(
        "imu", inertial_snapshot.imu,
        imu_combined_published_.load());
      auto &imu_status = array.status.back();
      imu_status.values.push_back(key_value(
          "raw_published", std::to_string(imu_raw_published_.load())));
      imu_status.values.push_back(key_value(
          "clock_anchored",
          inertial_snapshot.clock_anchored ? "true" : "false"));
      imu_status.values.push_back(key_value(
          "clock_boot_id", std::to_string(inertial_snapshot.boot_id)));
      imu_status.values.push_back(key_value(
          "boot_resets", std::to_string(inertial_snapshot.boot_resets)));
      imu_status.values.push_back(key_value(
          "transport_resets",
          std::to_string(inertial_snapshot.transport_resets)));
      imu_status.values.push_back(key_value(
          "clock_anomalies",
          std::to_string(inertial_snapshot.clock_anomalies)));
      imu_status.values.push_back(key_value(
          "reserved_status_frames",
          std::to_string(imu_reserved_status_frames_.load())));
    }
    if (spray_controller_) {
      std::lock_guard<std::mutex> lock(spray_mutex_);
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "base_driver/spray";
      status.level = spray_controller_->task_gate(SteadyClock::now()) ? 1 : 2;
      status.message = spray_controller_->reason;
      status.values.push_back(key_value("feedback_fresh", spray_controller_->fresh(SteadyClock::now()) ? "true" : "false"));
      status.values.push_back(key_value("task_gate", spray_controller_->task_gate(SteadyClock::now()) ? "true" : "false"));
      status.values.push_back(key_value("acknowledged", spray_controller_->acknowledged ? "true" : "false"));
      status.values.push_back(key_value("target_complete", "false"));
      status.values.push_back(key_value("completion_association", "unproven_no_wire_command_echo"));
      status.values.push_back(key_value("request_seq", std::to_string(spray_controller_->sequence)));
      status.values.push_back(key_value("attempts", std::to_string(spray_controller_->attempts)));
      status.values.push_back(key_value("result_code", std::to_string(spray_controller_->result)));
      status.values.push_back(key_value("detail", std::to_string(spray_controller_->detail)));
      status.values.push_back(key_value("reserved_samples", std::to_string(spray_controller_->reserved_samples)));
      const auto &gate = spray_controller_->gate();
      const auto target = spray_controller_->target();
      status.values.push_back(key_value("enabled", spray_config_.enabled ? "true" : "false"));
      status.values.push_back(key_value("calibrated", spray_config_.calibrated() ? "true" : "false"));
      status.values.push_back(key_value("pending", spray_controller_->pending ? "true" : "false"));
      status.values.push_back(key_value("authorized", spray_controller_->authorized ? "true" : "false"));
      status.values.push_back(key_value("post_ack_feedback", spray_controller_->post_ack_feedback ? "true" : "false"));
      status.values.push_back(key_value("have_feedback", spray_controller_->have_feedback ? "true" : "false"));
      status.values.push_back(key_value("have_target", target.has_value() ? "true" : "false"));
      status.values.push_back(key_value("context_ready", gate.ready ? "true" : "false"));
      status.values.push_back(key_value("capability", gate.capability ? "true" : "false"));
      status.values.push_back(key_value("stopped", gate.stopped ? "true" : "false"));
      status.values.push_back(key_value("task_allowed", gate.task_allowed ? "true" : "false"));
      status.values.push_back(key_value("inhibited", gate.inhibited ? "true" : "false"));
      status.values.push_back(key_value("session_id", std::to_string(gate.session)));
      status.values.push_back(key_value("boot_id", std::to_string(gate.boot)));
      status.values.push_back(key_value("mode", std::to_string(gate.mode)));
      status.values.push_back(key_value("state", std::to_string(gate.state)));
      status.values.push_back(key_value("fault_code", std::to_string(gate.fault)));
      status.values.push_back(key_value("feedback_seq", std::to_string(spray_controller_->feedback_sequence())));
      status.values.push_back(key_value("feedback_age_ms", std::to_string(spray_controller_->feedback_age_ms(SteadyClock::now()))));
      status.values.push_back(key_value("feedback_height_mm", std::to_string(spray_controller_->feedback.height_mm)));
      status.values.push_back(key_value("feedback_pitch_axis_mrad", std::to_string(spray_controller_->feedback.pitch_axis_mrad)));
      status.values.push_back(key_value("feedback_water_on", std::to_string(spray_controller_->feedback.water_on)));
      status.values.push_back(key_value("feedback_foam_on", std::to_string(spray_controller_->feedback.foam_on)));
      status.values.push_back(key_value("feedback_status", std::to_string(spray_controller_->feedback.status)));
      status.values.push_back(key_value("target_height_mm", std::to_string(target ? target->height_mm : -1)));
      status.values.push_back(key_value("target_pitch_axis_mrad", std::to_string(target ? target->pitch_axis_mrad : -1)));
      status.values.push_back(key_value("target_water_on", std::to_string(target ? target->water_on : -1)));
      status.values.push_back(key_value("target_foam_on", std::to_string(target ? target->foam_on : -1)));
      status.values.push_back(key_value("height_min_mm", std::to_string(spray_config_.height_min)));
      status.values.push_back(key_value("height_max_mm", std::to_string(spray_config_.height_max)));
      status.values.push_back(key_value("pitch_min_mrad", std::to_string(spray_config_.pitch_min)));
      status.values.push_back(key_value("pitch_max_mrad", std::to_string(spray_config_.pitch_max)));
      status.values.push_back(key_value("stopped_linear_mm_s", std::to_string(spray_config_.stopped_linear)));
      status.values.push_back(key_value("stopped_angular_mrad_s", std::to_string(spray_config_.stopped_angular)));
      status.values.push_back(key_value("stopped_samples", std::to_string(spray_config_.stopped_samples)));
      status.values.push_back(key_value("rejected_samples", std::to_string(spray_controller_->rejected_samples)));
      status.values.push_back(key_value("unexpected_responses", std::to_string(spray_controller_->unexpected_responses)));
      status.values.push_back(key_value("accepted_responses", std::to_string(spray_controller_->accepted_responses)));
      status.values.push_back(key_value("failed_responses", std::to_string(spray_controller_->failed_responses)));
      status.values.push_back(key_value("ack_timeouts", std::to_string(spray_controller_->ack_timeouts)));
      status.values.push_back(key_value("rejected_commands", std::to_string(spray_controller_->rejected_commands)));
      array.status.push_back(std::move(status));
    } else if (hardware_profile_ == "motion_only") {
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "base_driver/spray";
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "unavailable in motion_only (hardware absent)";
      status.values.push_back(key_value("present", "false"));
      status.values.push_back(key_value("enabled", "false"));
      status.values.push_back(key_value("feedback", "not_applicable"));
      array.status.push_back(std::move(status));
    }
    diagnostics_pub_->publish(array);
  }

private:
  std::mutex spray_mutex_;
  washbot::protocol5::SprayConfig spray_config_;
  std::unique_ptr<washbot::protocol5::SprayController> spray_controller_;
  uint64_t spray_base_generation_{0};
  uint16_t spray_stopped_session_{0};
  uint16_t spray_stopped_boot_{0};
  int spray_stopped_count_{0};
  rclcpp::Publisher<washbot_msgs::msg::SprayState>::SharedPtr spray_state_pub_;
  rclcpp::Subscription<washbot_msgs::msg::SprayCommand>::SharedPtr spray_command_sub_;
  std::atomic<int> p6_control_override_{0},p6_peer_profile_{0};
  std::atomic<bool> p6_motion_eligible_{false},p6_command_fresh_{false};
  bool p6_home_bound_{false};
  bool p6_{false},p6_have_echo_{false},p6_zero_valid_{false},p6_zero_pending_{false},p6_tracking_{false};
  uint16_t p6_boot_{0},p6_rx_seq_{0};uint32_t p6_epoch_{0},p6_stamp_{0};
  int p6_stopped_frames_{0};int64_t p6_echo_ns_{0};double p6_local_{0};std::mutex p6_mutex_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr p6_status_pub_;
  rclcpp::Publisher<washbot_msgs::msg::HeadingState>::SharedPtr p6_heading_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr p6_zero_srv_;
  std::string protocol_version_;
  washbot::ProtocolProfile profile_{
    washbot::ProtocolProfileKind::BasicProtocol42, "4.2",
    true, false, false, false, true,
    100, 500, 100, 20.0, 300};
  std::string transport_;
  std::string serial_port_;
  int baudrate_{115200};
  std::string local_ip_;
  std::string mcu_ip_;
  int mcu_port_{20001};
  int local_port_{20001};
  bool verify_udp_peer_{false};
  bool verify_mcu_ip_{true};
  bool verify_mcu_port_{false};

  std::string cmd_topic_;
  bool protocol44_base_acceptance_authorized_{false};
  std::string odom_topic_;
  std::string base_state_topic_;
  std::string safety_state_topic_;
  std::string ultrasonic_state_topic_;
  std::string diagnostics_topic_;
  std::string maintenance_status_topic_;
  std::string base_link_state_topic_;
  std::string device_info_topic_;
  std::string system_state_topic_;
  std::string mode_command_topic_;
  std::string camera_command_topic_;
  std::string communication_rearm_ack_topic_;
  std::string imu_topic_;
  std::string imu_raw_topic_;
  std::string imu_frame_;
  std::string set_parameter_service_name_;
  std::string get_parameter_service_name_;
  std::string clear_fault_service_name_;
  std::string set_control_mode_service_name_;
  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_{false};

  double command_send_rate_hz_{20.0};
  int cmd_timeout_ms_{300};
  int valid_ms_{100};
  int state_timeout_ms_{500};
  int startup_healthy_frames_{3};
  double stopped_linear_threshold_{0.02};
  double stopped_angular_threshold_{0.03};
  int stopped_confirm_frames_{3};
  washbot::OdometryValidatorConfig odometry_validator_config_;
  std::unique_ptr<washbot::Protocol42OdometryValidator> odometry_validator_;
  double fault_latch_timeout_s_{60.0};
  double odom_pose_covariance_xy_{0.05};
  double odom_pose_covariance_yaw_{0.10};
  double odom_twist_covariance_linear_{0.05};
  double odom_twist_covariance_angular_{0.10};
  double max_vx_{1.0};
  double max_wz_{0.6};
  double max_linear_accel_{0.8};
  double max_angular_accel_{1.5};
  double linear_y_warn_threshold_{0.001};
  bool autonomous_mode_{true};
  bool manual_ultrasonic_gate_{true};
  bool active_brake_on_stop_{true};
  bool debug_raw_frames_{false};
  int maintenance_response_timeout_ms_{250};
  int maintenance_retry_backoff_ms_{50};
  int maintenance_max_attempts_{3};
  int maintenance_initial_transaction_id_{1};
  int maintenance_state_confirm_timeout_ms_{1000};
  int maintenance_persist_reboot_timeout_ms_{30000};
  int maintenance_rearm_timeout_ms_{5000};
  std::vector<std::string> ultrasonic_frames_;
  double ultrasonic_field_of_view_{0.52};
  double ultrasonic_min_range_{0.02};
  double ultrasonic_max_range_{2.0};
  int ultrasonic_timeout_ms_{300};
  int ultrasonic_valid_frames_{3};
  std::vector<double> imu_orientation_covariance_;
  std::vector<double> imu_angular_velocity_covariance_;
  std::vector<double> imu_linear_acceleration_covariance_;
  int imu_stale_threshold_ms_{washbot::kDefaultImuStaleThresholdMs};
  int device_info_timeout_ms_{3000};
  std::string hardware_profile_{"full_product"};
  uint32_t device_info_required_capability_mask_{
    washbot::protocol5::kRequiredCapabilityMask};
  int device_info_required_firmware_major_{0};
  int device_info_required_firmware_minor_{0};
  int device_info_required_firmware_patch_{1};
  uint16_t device_info_required_hardware_revision_{0};
  int system_state_timeout_ms_{500};
  int mode_command_resend_ms_{1000};

  std::atomic<uint16_t> session_id_{1};
  washbot::TxSequenceRegistry tx_sequences_;
  washbot::protocol5::CommandEchoWindow protocol5_command_echo_window_;
  washbot::protocol5::ModeCausality protocol5_mode_causality_;
  std::atomic<uint16_t> last_tx_seq_{0};
  std::unique_ptr<washbot::Protocol44SessionController> protocol44_session_;
  std::unique_ptr<washbot::Protocol44ControlModeController>
    protocol44_control_mode_;
  std::unique_ptr<washbot::Protocol5RuntimeController>
    protocol5_runtime_;
  std::unique_ptr<washbot::Protocol5ModeState>
    protocol5_mode_state_;
  std::unique_ptr<washbot::Protocol5InertialBridge>
    protocol5_inertial_bridge_;

  SerialPort serial_;
  UdpPort udp_;
  std::mutex transport_mutex_;
  std::atomic<bool> transport_connected_{false};
  std::string last_transport_error_;
  SteadyClock::time_point next_reconnect_time_{};
  std::chrono::milliseconds reconnect_delay_{500};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<washbot_msgs::msg::AbsoluteHeadingCommand>::SharedPtr heading_command_sub_;
  rclcpp::Publisher<washbot_msgs::msg::AbsoluteHeadingStopReceipt>::SharedPtr heading_stop_receipt_pub_;
  std::mutex heading_pipeline_mutex_;
  washbot::protocol5::HeadingPipeline heading_pipeline_;
  std::atomic<bool> heading_pipeline_inhibited_{false};
  int64_t heading_owner_last_input_ns_{0};
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_command_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr camera_command_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr
    communication_rearm_ack_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<washbot_msgs::msg::BaseState>::SharedPtr base_state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr safety_state_pub_;
  rclcpp::Publisher<washbot_msgs::msg::UltrasonicState>::SharedPtr ultrasonic_state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<washbot_msgs::msg::BaseMaintenanceStatus>::SharedPtr
    maintenance_status_pub_;
  rclcpp::Publisher<washbot_msgs::msg::BaseLinkState>::SharedPtr
    base_link_state_pub_;
  rclcpp::Publisher<washbot_msgs::msg::DeviceInfo>::SharedPtr device_info_pub_;
  rclcpp::Publisher<washbot_msgs::msg::SystemState>::SharedPtr system_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_raw_pub_;
  rclcpp::Service<washbot_msgs::srv::SetBaseParameter>::SharedPtr
    set_parameter_service_;
  rclcpp::Service<washbot_msgs::srv::GetBaseParameter>::SharedPtr
    get_parameter_service_;
  rclcpp::Service<washbot_msgs::srv::ClearBaseFault>::SharedPtr
    clear_fault_service_;
  rclcpp::Service<washbot_msgs::srv::SetBaseControlMode>::SharedPtr
    set_control_mode_service_;
  rclcpp::CallbackGroup::SharedPtr maintenance_callback_group_;
  rclcpp::CallbackGroup::SharedPtr control_mode_callback_group_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr, 4> range_pubs_ {};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr send_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  std::mutex command_mutex_;
  double target_vx_{0.0};
  double target_wz_{0.0};
  double limited_vx_{0.0};
  double limited_wz_{0.0};
  bool have_command_{false};
  bool stop_latched_{false};
  SteadyClock::time_point last_command_time_{};
  SteadyClock::time_point last_send_time_{};

  std::mutex maintenance_gate_mutex_;
  std::atomic<bool> maintenance_operation_active_{false};

  std::mutex state_mutex_;
  bool have_boot_id_{false};
  uint16_t boot_id_{0};
  bool have_base_state_{false};
  bool have_base_stamp_{false};
  uint32_t base_stamp_ms_{0U};
  bool have_ultrasonic_state_{false};
  BaseState latest_base_state_;
  uint64_t base_state_generation_{0U};
  UltrasonicState latest_ultrasonic_state_;
  washbot::protocol5::DeviceInfo latest_device_info_;
  washbot::protocol5::SystemState latest_system_state_;
  bool have_device_info_{false};
  bool have_system_state_{false};
  bool have_system_stamp_{false};
  uint32_t system_stamp_ms_{0U};
  int64_t last_base_state_ns_{0};
  int64_t last_ultrasonic_state_ns_{0};
  int64_t last_device_info_ns_{0};
  int64_t last_system_state_ns_{0};
  int64_t first_ultrasonic_state_ns_{0};
  uint8_t latest_ultrasonic_valid_mask_{0};
  uint8_t latest_ultrasonic_fault_mask_{0};
  uint8_t latest_ultrasonic_stop_mask_{0};
  bool latest_protocol44_semantic_valid_{false};
  washbot::protocol4::Protocol44UltrasonicCoherenceMonitor
    protocol44_ultrasonic_coherence_monitor_;
  washbot::protocol4::Protocol44UltrasonicCoherenceSnapshot
    latest_protocol44_coherence_;
  washbot::Protocol43HostInterlock host_ultrasonic_interlock_;
  int ultrasonic_healthy_frame_count_{0};
  std::string latest_ultrasonic_error_{"not_received"};
  int64_t ultrasonic_fault_first_ns_{0};
  int64_t ultrasonic_fault_last_ns_{0};
  bool protocol_stage_mismatch_{false};
  washbot::OdometryDecision latest_odometry_decision_;
  bool fault_latched_{false};
  int64_t fault_first_ns_{0};
  int64_t fault_last_ns_{0};
  uint32_t latched_fault_flags_{0};
  uint8_t latched_fault_safety_state_{kSafetyNormal};
  int startup_health_count_{0};
  int stopped_frame_count_{0};
  washbot::RxSequenceRegistry rx_sequences_;
  std::mutex protocol5_sequence_mutex_;
  std::map<uint64_t, washbot::SequenceTracker> protocol5_rx_sequences_;
  std::map<uint64_t, std::vector<uint8_t>> protocol5_last_payloads_;
  std::atomic<bool> session_ready_{false};
  std::atomic<bool> protocol5_device_info_admitted_{false};
  RosLowerClockMapper lower_clock_;
  std::unique_ptr<washbot::MaintenanceTransactionManager> maintenance_manager_;
  std::mutex context_mutex_;
  std::condition_variable context_condition_;
  std::atomic<uint64_t> boot_generation_{0};
  std::atomic<bool> maintenance_waiting_reboot_{false};

  std::atomic<bool> running_{false};
  std::mutex link_state_publish_mutex_;
  washbot::LinkPublishOrder link_publish_order_;
  std::thread read_thread_;
  washbot::protocol4::StreamParser stream_parser_;
  std::mutex parser_mutex_;

  std::atomic<int64_t> last_valid_protocol_rx_ns_{0};
  std::atomic<uint64_t> tx_frames_{0};
  std::atomic<uint64_t> tx_failures_{0};
  std::atomic<uint64_t> base_state_frames_{0};
  std::atomic<uint64_t> ultrasonic_state_frames_{0};
  std::atomic<uint64_t> device_info_frames_{0};
  std::atomic<uint64_t> system_state_frames_{0};
  std::atomic<uint64_t> mode_command_tx_frames_{0};
  std::atomic<uint64_t> camera_command_tx_frames_{0};
  std::atomic<uint64_t> imu_raw_published_{0};
  std::atomic<uint64_t> imu_combined_published_{0};
  std::atomic<uint64_t> imu_reserved_status_frames_{0};
  std::atomic<uint64_t> host_ultrasonic_blocked_commands_{0};
  std::atomic<uint64_t> ultrasonic_reserved_mask_frames_{0};
  std::atomic<uint64_t> bench_trace_frames_{0};
  std::atomic<uint64_t> protocol5_base_source_behind_{0};
  std::atomic<uint64_t> protocol5_system_source_behind_{0};
  std::atomic<uint64_t> protocol5_base_reference_unavailable_{0};
  std::atomic<uint64_t> protocol5_base_echo_unverified_{0};
  std::atomic<uint64_t> protocol5_imu_source_rejected_{0};
  std::atomic<uint64_t> protocol5_ultrasonic_source_rejected_{0};
  std::atomic<uint64_t> invalid_datagrams_{0};
  std::atomic<uint64_t> udp_crc_errors_{0};
  std::atomic<uint64_t> udp_version_errors_{0};
  std::atomic<uint64_t> udp_length_errors_{0};
  std::atomic<uint64_t> invalid_payload_frames_{0};
  std::atomic<uint64_t> unknown_type_frames_{0};
  std::atomic<uint64_t> undefined_response_frames_{0};
  std::atomic<uint64_t> duplicate_rx_frames_{0};
  std::atomic<uint64_t> old_rx_frames_{0};
  std::atomic<uint64_t> seq_conflict_rx_frames_{0};
  std::atomic<uint64_t> maintenance_request_frames_{0};
  std::atomic<uint64_t> maintenance_response_frames_{0};
  std::atomic<uint64_t> unexpected_maintenance_responses_{0};
  std::atomic<uint64_t> unexpected_udp_sources_{0};
  std::atomic<uint64_t> reconnect_attempts_{0};
  std::atomic<uint64_t> reconnect_successes_{0};
  uint64_t last_protocol5_diagnostic_discarded_frames_{0U};
  uint64_t last_protocol5_diagnostic_duplicate_frames_{0U};
  uint64_t last_protocol5_diagnostic_old_frames_{0U};
};

}  // namespace

int main(int argc, char **argv)
{
#if defined(WASHBOT_ISOLATED_SIMULATOR)
  if (!washbot::protocol5::isolated_test::isolated_dds_environment()) {
    std::cerr << "isolated DDS environment before ROS initialization is required" << std::endl;
    return 1;
  }
#endif
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BaseDriverNode>();
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 4U);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    std::cerr << "base_driver_node error: " << error.what() << std::endl;
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
