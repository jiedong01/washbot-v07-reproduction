// ROS mapping for the sole P6 RC1 runtime. No legacy BaseDriverNode is linked.
#include "p6_owner_runtime.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "washbot_msgs/msg/p6_session_state.hpp"
#include "washbot_msgs/msg/p6_motion_intent.hpp"
#include "washbot_msgs/msg/p6_motion_state.hpp"
#include "washbot_msgs/msg/p6_device_state.hpp"
#include "washbot_msgs/msg/p6_device_result.hpp"
#include "washbot_msgs/srv/p6_session.hpp"
#include "washbot_msgs/srv/p6_device_submit.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace po = washbot_base_driver::p6_owner;
namespace ps = washbot_base_driver::p6_session;
namespace pm = washbot_base_driver::p6_motion;
namespace pw = washbot_base_driver::protocol6_rc1;
using SessionMsg = washbot_msgs::msg::P6SessionState;
using MotionMsg = washbot_msgs::msg::P6MotionState;
using IntentMsg = washbot_msgs::msg::P6MotionIntent;
using DeviceMsg = washbot_msgs::msg::P6DeviceState;
using ResultMsg = washbot_msgs::msg::P6DeviceResult;
using SessionSrv = washbot_msgs::srv::P6Session;
using DeviceSrv = washbot_msgs::srv::P6DeviceSubmit;

namespace {
constexpr uint64_t kMappingImuMaxHostAgeNs = 300'000'000;

template<typename T> std::string num(T n) { return std::to_string(n); }
diagnostic_msgs::msg::KeyValue kv(const std::string &key, const std::string &value) {
  diagnostic_msgs::msg::KeyValue v; v.key = key; v.value = value; return v;
}
uint64_t workflow_number(const std::string &s) {
  if (s == "washbot.phase1.manual.v1") return po::kManualWorkflow;
  if (s == "washbot.phase2.camera.v1") return po::kCameraWorkflow;
  return 0;
}
bool mcu_age_ok(uint32_t state, uint32_t sample, uint32_t limit) {
  const uint32_t age = state - sample;
  return age < 0x80000000U && age <= limit;
}
}

class P6Node final : public rclcpp::Node {
 public:
  P6Node();
 private:
  void diag(const std::string &, uint8_t, const std::string &,
            const std::vector<diagnostic_msgs::msg::KeyValue> & = {});
  void event(const ps::EventNotice &);
  void control_result(const ps::ControlResult &, const po::Goal &);
  void device_result(const ps::DeviceResult &);
  void telemetry(const pw::Frame &, uint64_t);
  void odom(const pw::Odom &, uint16_t, uint64_t, const rclcpp::Time &);
  void imu(const pw::Imu &, uint16_t, uint64_t, const rclcpp::Time &);
  void publish_state();
  void publish_diagnostic_evidence(const po::State &);
  void on_session(const std::shared_ptr<SessionSrv::Request>,
                  std::shared_ptr<SessionSrv::Response>);
  void on_device(const std::shared_ptr<DeviceSrv::Request>,
                 std::shared_ptr<DeviceSrv::Response>);
  uint64_t odom_boot_{}, imu_boot_{};
  uint64_t stop_evidence_dropped_{}, stop_diagnostic_publish_lost_{};
  uint32_t odom_epoch_{};
  uint16_t imu_epoch_{};
  bool odom_discontinuous_{}, imu_discontinuous_{};
  std::string odom_frame_, base_frame_;
  rclcpp::Publisher<SessionMsg>::SharedPtr session_pub_;
  rclcpp::Publisher<MotionMsg>::SharedPtr motion_pub_;
  rclcpp::Publisher<DeviceMsg>::SharedPtr device_pub_;
  rclcpp::Publisher<ResultMsg>::SharedPtr result_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_, mapping_imu_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_, stop_diag_pub_;
  rclcpp::Subscription<IntentMsg>::SharedPtr intent_sub_;
  rclcpp::Service<SessionSrv>::SharedPtr session_service_;
  rclcpp::Service<DeviceSrv>::SharedPtr device_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
  std::unique_ptr<po::Runtime> runtime_;
};

P6Node::P6Node() : Node("base_driver_node") {
  const std::vector<std::string> allowed{
      "protocol_version", "transport", "state_dir", "local_ip", "local_port",
      "mcu_ip", "mcu_port", "odom_frame", "base_frame", "use_sim_time"};
  for (const auto &item : get_node_parameters_interface()->get_parameter_overrides())
    if (std::find(allowed.begin(), allowed.end(), item.first) == allowed.end())
      throw std::invalid_argument("unsupported parameter: " + item.first);
  const auto version = declare_parameter<std::string>("protocol_version", "6.0-rc1");
  const auto transport = declare_parameter<std::string>("transport", "udp");
  po::Config c;
  c.state_dir = declare_parameter<std::string>("state_dir", "");
  c.local_ip = declare_parameter<std::string>("local_ip", "0.0.0.0");
  const auto local_port = declare_parameter<int64_t>("local_port", 20001);
  c.mcu_ip = declare_parameter<std::string>("mcu_ip", "192.168.10.5");
  const auto mcu_port = declare_parameter<int64_t>("mcu_port", 20001);
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  if (version != "6.0-rc1" || transport != "udp")
    throw std::invalid_argument("only protocol_version=6.0-rc1 and transport=udp are supported");
  if (has_parameter("use_sim_time") && get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("use_sim_time is unsupported");
  if (local_port < 1 || local_port > 65535 || mcu_port < 1 || mcu_port > 65535)
    throw std::invalid_argument("UDP ports must be between 1 and 65535");
  if (odom_frame_.empty() || base_frame_.empty()) throw std::invalid_argument("frame IDs cannot be empty");
  c.local_port = static_cast<uint16_t>(local_port); c.mcu_port = static_cast<uint16_t>(mcu_port);
  runtime_ = std::make_unique<po::Runtime>(c);

  const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
  session_pub_ = create_publisher<SessionMsg>("/base/p6/v1/session_state", state_qos);
  motion_pub_ = create_publisher<MotionMsg>("/base/p6/v1/motion_state", state_qos);
  device_pub_ = create_publisher<DeviceMsg>("/base/p6/v1/device_state", rclcpp::QoS(10));
  result_pub_ = create_publisher<ResultMsg>("/base/p6/v1/device_result", rclcpp::QoS(20));
  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/base/p6/v1/diagnostics", rclcpp::QoS(100));
  stop_diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "base/p6/v1/stop_diagnostics", rclcpp::QoS(32).best_effort());
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/wheel/odom", rclcpp::QoS(10));
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::QoS(10));
  mapping_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/base/p6/v1/mapping_imu", rclcpp::QoS(10).reliable());
  po::Callbacks cb;
  cb.event = [this](const ps::EventNotice &n) { event(n); };
  cb.control_result = [this](const ps::ControlResult &r, const po::Goal &g) { control_result(r, g); };
  cb.device_result = [this](const ps::DeviceResult &r) { device_result(r); };
  cb.telemetry = [this](const pw::Frame &f, uint64_t ns) { telemetry(f, ns); };
  cb.error = [this](const std::string &where, const std::string &what) {
    diag(where, diagnostic_msgs::msg::DiagnosticStatus::ERROR, what);
    RCLCPP_ERROR(get_logger(), "%s: %s", where.c_str(), what.c_str());
  };
  cb.input_rejected = [this](const po::InputRejection &r) {
    const auto age = r.issued_ns && r.issued_ns <= r.observed_ns
        ? std::to_string((r.observed_ns - r.issued_ns) / 1000000.0) : "unknown";
    const auto stop = r.stop_request_id ? std::to_string(r.stop_request_id) : "unassigned";
    const std::string message = std::string(r.reason) + " input_seq=" + std::to_string(r.sequence)
        + " valid_ms=" + std::to_string(r.valid_ms) + " input_age_ms=" + age + " stop_request_id=" + stop;
    diag("input_rejected", diagnostic_msgs::msg::DiagnosticStatus::ERROR, message,
         {kv("handle", std::to_string(r.handle)), kv("boot_id", std::to_string(r.boot_id)),
          kv("session_id", std::to_string(r.session_id)), kv("input_seq", std::to_string(r.sequence)),
          kv("valid_ms", std::to_string(r.valid_ms)), kv("input_age_ms", age),
          kv("reason", r.reason), kv("stop_request_id", stop)});
    RCLCPP_ERROR(get_logger(), "P6 input rejected: %s", message.c_str());
  };
  runtime_->set_callbacks(std::move(cb));
  intent_sub_ = create_subscription<IntentMsg>(
      "/base/p6/v1/motion_intent", rclcpp::QoS(1).reliable(),
      [this](IntentMsg::SharedPtr m) {
        if (m->api_version == IntentMsg::API_VERSION)
          runtime_->input(m->handle, m->input_seq, m->direction, m->valid_ms, m->issued_monotonic_ns);
      });
  session_service_ = create_service<SessionSrv>(
      "/base/p6/v1/session",
      [this](std::shared_ptr<SessionSrv::Request> q, std::shared_ptr<SessionSrv::Response> r) {
        on_session(std::move(q), std::move(r));
      });
  device_service_ = create_service<DeviceSrv>(
      "/base/p6/v1/device_submit",
      [this](std::shared_ptr<DeviceSrv::Request> q, std::shared_ptr<DeviceSrv::Response> r) {
        on_device(std::move(q), std::move(r));
      });
  parameter_guard_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &) {
    rcl_interfaces::msg::SetParametersResult r; r.successful = false;
    r.reason = "P6 owner parameters are immutable while running"; return r;
  });
  timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {
    runtime_->pump();
    static uint64_t next = 0;
    const uint64_t now_ms = po::monotonic_ns() / 1000000ULL;
    if (now_ms >= next) { publish_state(); next = now_ms + 50; }
  });
  RCLCPP_INFO(get_logger(), "P6 RC1 owner started with reserved identities");
}

void P6Node::diag(const std::string &name, uint8_t level, const std::string &text,
                  const std::vector<diagnostic_msgs::msg::KeyValue> &values) {
  diagnostic_msgs::msg::DiagnosticArray a; a.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus s;
  s.name = "washbot_p6/" + name; s.hardware_id = "p6_rc1"; s.level = level;
  s.message = text; s.values = values; a.status.push_back(std::move(s)); diag_pub_->publish(a);
}

void P6Node::event(const ps::EventNotice &n) {
  const auto &e = n.event;
  diag("event", diagnostic_msgs::msg::DiagnosticStatus::OK, "MCU event",
       {kv("boot_id",num(e.boot_id)), kv("session_id",num(e.session_id)),
        kv("event_id",num(e.event_id)), kv("request_id",num(e.request_id)),
        kv("action_id",num(e.action_id)), kv("revision",num(e.revision)),
        kv("event",num(static_cast<unsigned>(e.event))), kv("reason",num(static_cast<unsigned>(e.reason))),
        kv("mcu_stamp_ms",num(e.stamp_ms)), kv("host_rx_monotonic_ms",num(n.received_steady_ms)),
        kv("input_epoch",num(n.input_epoch)), kv("retired_input",n.retired_input ? "true" : "false"),
        kv("identity_uncertain",n.identity_uncertain ? "true" : "false"),
        kv("stop_match_rejection",n.stop_match_rejection ? n.stop_match_rejection : "")});
}
void P6Node::control_result(const ps::ControlResult &r, const po::Goal &) {
  diag("control_result", diagnostic_msgs::msg::DiagnosticStatus::OK, "correlated control evidence",
       {kv("handle",num(r.handle)), kv("boot_id",num(r.boot_id)), kv("session_id",num(r.session_id)),
        kv("request_id",num(r.request_id)), kv("operation",num(static_cast<unsigned>(r.operation))),
        kv("ref_seq",num(r.ref_seq)), kv("status",num(static_cast<unsigned>(r.status))),
        kv("response_received",r.response_received ? "true" : "false"),
        kv("response_status",num(static_cast<unsigned>(r.response_status))),
        kv("result",num(static_cast<unsigned>(r.result))),
        kv("stop_status",num(static_cast<unsigned>(r.stop_status)))});
}
void P6Node::device_result(const ps::DeviceResult &r) {
  ResultMsg m;
  m.api_version = ResultMsg::API_VERSION; m.handle = r.handle; m.boot_id = r.boot_id;
  m.session_id = r.session_id; m.type = static_cast<uint8_t>(r.type);
  m.request_id = r.request_id; m.ref_seq = r.ref_seq;
  if (r.status == ps::Status::TimedOut) m.stage = ResultMsg::LOCAL_TIMEOUT;
  else if (r.status == ps::Status::Invalidated) m.stage = ResultMsg::INVALIDATED;
  else m.stage = ResultMsg::MCU_RESPONSE;
  m.result = r.result;
  result_pub_->publish(m);
}
void P6Node::on_session(const std::shared_ptr<SessionSrv::Request> q,
                        std::shared_ptr<SessionSrv::Response> r) {
  r->status = SessionSrv::Response::REJECTED;
  if (q->api_version != SessionSrv::Request::API_VERSION) { r->reason = "unknown_api_version"; return; }
  const auto workflow = workflow_number(q->workflow_id);
  if (!workflow) { r->reason = "unknown_workflow"; return; }
  if (q->operation == SessionSrv::Request::ACQUIRE) {
    if (q->handle) { r->reason = "acquire_requires_zero_handle"; return; }
    const auto a = runtime_->acquire(workflow);
    if (a.code != ps::Submit::Ok) {
      r->status = a.code == ps::Submit::Busy ? SessionSrv::Response::BUSY : SessionSrv::Response::REJECTED;
      r->reason = "acquire_rejected_" + num(static_cast<unsigned>(a.code)); return;
    }
    r->status = SessionSrv::Response::OPENING;
    r->handle = a.handle; r->boot_id = a.boot; r->session_id = a.session;
    r->reason = "open_queued_not_mcu_accepted"; return;
  }
  if (q->operation == SessionSrv::Request::RELEASE) {
    const auto code = runtime_->release(q->handle, workflow);
    if (code != ps::Submit::Ok) {
      r->reason = "release_rejected_" + num(static_cast<unsigned>(code)); return;
    }
    const auto s = runtime_->state();
    r->status = SessionSrv::Response::CLOSING;
    r->handle = q->handle; r->boot_id = s.boot; r->session_id = s.session;
    r->reason = "stop_then_close_queued"; return;
  }
  r->reason = "unknown_operation";
}
void P6Node::on_device(const std::shared_ptr<DeviceSrv::Request> q,
                       std::shared_ptr<DeviceSrv::Response> r) {
  r->queued = false;
  if (q->api_version != DeviceSrv::Request::API_VERSION) { r->reason = "unknown_api_version"; return; }
  if (q->type != DeviceSrv::Request::TYPE_CAMERA) { r->reason = "device_not_authorized"; return; }
  const auto result = runtime_->submit_camera(q->handle, q->expected_boot_id, q->expected_session_id, q->body);
  if (result.code != ps::Submit::Ok || !result.request) {
    r->reason = "submit_rejected_" + num(static_cast<unsigned>(result.code)); return;
  }
  r->queued = true; r->request_id = result.request; r->reason = "queued_locally_only";
}

void P6Node::telemetry(const pw::Frame &f, uint64_t host_ns) {
  const auto processing_stamp = now();  // Host ROS processing time, not MCU/sample time.
  if (f.type == pw::Type::Odom) {
    pw::Odom sample{};
    if (pw::unpack(f, sample) == pw::Error::Ok) odom(sample, f.seq, host_ns, processing_stamp);
  } else if (f.type == pw::Type::Imu) {
    pw::Imu sample{};
    if (pw::unpack(f, sample) == pw::Error::Ok) imu(sample, f.seq, host_ns, processing_stamp);
  } else if (f.type == pw::Type::Camera && f.payload.size() == 32) {
    DeviceMsg m;
    m.api_version = DeviceMsg::API_VERSION; m.type = DeviceMsg::TYPE_CAMERA;
    for (unsigned i = 0; i < 8; ++i) m.boot_id |= uint64_t(f.payload[i]) << (8 * i);
    for (unsigned i = 0; i < 4; ++i) m.mcu_stamp_ms |= uint32_t(f.payload[8 + i]) << (8 * i);
    m.frame_seq = f.seq; m.host_rx_monotonic_ns = host_ns; m.payload = f.payload;
    device_pub_->publish(m);
  }
}
void P6Node::odom(const pw::Odom &o, uint16_t seq, uint64_t host_ns,
                  const rclcpp::Time &processing_stamp) {
  if (odom_boot_ && (odom_boot_ != o.boot_id ||
      (odom_epoch_ && odom_epoch_ != o.continuity_epoch)))
    odom_discontinuous_ = true;
  if (!odom_boot_) odom_boot_ = o.boot_id;
  if (!odom_epoch_ && o.continuity_epoch) odom_epoch_ = o.continuity_epoch;
  diag("odom_metadata", diagnostic_msgs::msg::DiagnosticStatus::OK, "wheel feedback provenance",
       {kv("boot_id",num(o.boot_id)), kv("frame_seq",num(seq)), kv("mcu_sample_ms",num(o.sample_ms)),
        kv("continuity_epoch",num(o.continuity_epoch)), kv("valid_flags",num(o.valid_flags)),
        kv("host_rx_monotonic_ns",num(host_ns)),
        kv("header_stamp", "host_ros_processing_time_not_sensor_sample"),
        kv("continuity_latched_invalid",odom_discontinuous_ ? "true" : "false")});
  if (odom_discontinuous_ || !o.continuity_epoch || (o.valid_flags & 3U) != 3U) return;
  nav_msgs::msg::Odometry m;
  m.header.stamp = processing_stamp; m.header.frame_id = odom_frame_; m.child_frame_id = base_frame_;
  m.pose.pose.position.x = static_cast<double>(o.x_mm) / 1000.0;
  m.pose.pose.position.y = static_cast<double>(o.y_mm) / 1000.0;
  const double yaw = static_cast<double>(o.yaw_mrad) / 1000.0;
  m.pose.pose.orientation.z = std::sin(yaw / 2.0); m.pose.pose.orientation.w = std::cos(yaw / 2.0);
  m.twist.twist.linear.x = static_cast<double>(o.vx_mm_s) / 1000.0;
  m.twist.twist.angular.z = static_cast<double>(o.wz_mrad_s) / 1000.0;
  // Explicit conservative placeholders, not a measured covariance.
  for (unsigned i = 0; i < 6; ++i) {
    m.pose.covariance[i * 6 + i] = 1000000.0;
    m.twist.covariance[i * 6 + i] = 1000000.0;
  }
  odom_pub_->publish(m);
}
void P6Node::imu(const pw::Imu &i, uint16_t seq, uint64_t host_ns,
                 const rclcpp::Time &processing_stamp) {
  if (imu_boot_ && (imu_boot_ != i.boot_id ||
      (imu_epoch_ && imu_epoch_ != i.reference_epoch)))
    imu_discontinuous_ = true;
  if (!imu_boot_) imu_boot_ = i.boot_id;
  if (!imu_epoch_ && i.reference_epoch) imu_epoch_ = i.reference_epoch;
  const bool sensor_ok = !(i.flags & 0x30U);
  const bool orientation = sensor_ok && !imu_discontinuous_ && i.reference_epoch &&
      (i.flags & 0x4cU) == 0x4cU && mcu_age_ok(i.state_ms, i.attitude_rx_ms, 200);
  const bool gyro = sensor_ok && (i.flags & 0x02U) && mcu_age_ok(i.state_ms, i.gyro_rx_ms, 200);
  const bool accel = sensor_ok && (i.flags & 0x01U) && mcu_age_ok(i.state_ms, i.accel_rx_ms, 200);
  diag("imu_metadata", diagnostic_msgs::msg::DiagnosticStatus::OK, "IMU feedback provenance",
       {kv("boot_id",num(i.boot_id)), kv("frame_seq",num(seq)), kv("mcu_state_ms",num(i.state_ms)),
        kv("attitude_rx_ms",num(i.attitude_rx_ms)), kv("gyro_rx_ms",num(i.gyro_rx_ms)),
        kv("accel_rx_ms",num(i.accel_rx_ms)), kv("flags",num(static_cast<unsigned>(i.flags))),
        kv("calibration",num(static_cast<unsigned>(i.calibration))), kv("reference_epoch",num(i.reference_epoch)),
        kv("host_rx_monotonic_ns",num(host_ns)),
        kv("header_stamp","host_ros_processing_time_not_sensor_sample"),
        kv("orientation_valid",orientation ? "true" : "false"),
        kv("gyro_valid",gyro ? "true" : "false"), kv("accel_valid",accel ? "true" : "false"),
        kv("reference_latched_invalid",imu_discontinuous_ ? "true" : "false")});
  if (!orientation && !gyro && !accel) return;
  sensor_msgs::msg::Imu m; m.header.stamp = processing_stamp; m.header.frame_id = base_frame_;
  if (orientation) {
    const double r = i.roll_mrad / 2000.0, p = i.pitch_mrad / 2000.0, y = i.yaw_mrad / 2000.0;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p);
    const double cy = std::cos(y), sy = std::sin(y);
    m.orientation.w = cr * cp * cy + sr * sp * sy;
    m.orientation.x = sr * cp * cy - cr * sp * sy;
    m.orientation.y = cr * sp * cy + sr * cp * sy;
    m.orientation.z = cr * cp * sy - sr * sp * cy;
  } else m.orientation_covariance[0] = -1.0;
  if (gyro) {
    m.angular_velocity.x = i.gyro_x_mrad_s / 1000.0;
    m.angular_velocity.y = i.gyro_y_mrad_s / 1000.0;
    m.angular_velocity.z = i.gyro_z_mrad_s / 1000.0;
  } else m.angular_velocity_covariance[0] = -1.0;
  if (accel) {
    m.linear_acceleration.x = i.accel_x_mm_s2 / 1000.0;
    m.linear_acceleration.y = i.accel_y_mm_s2 / 1000.0;
    m.linear_acceleration.z = i.accel_z_mm_s2 / 1000.0;
  } else m.linear_acceleration_covariance[0] = -1.0;
  imu_pub_->publish(m);
  // Admit the sample at its source, before it is separated from its P6 validity flags.
  const uint64_t publish_ns = po::monotonic_ns();
  if (gyro && i.reference_epoch && !imu_discontinuous_ && !odom_discontinuous_ &&
      publish_ns >= host_ns && publish_ns - host_ns <= kMappingImuMaxHostAgeNs) {
    mapping_imu_pub_->publish(m);
  }
}

void P6Node::publish_diagnostic_evidence(const po::State &s) {
  diagnostic_msgs::msg::DiagnosticArray batch;
  po::StopEvidence e{};
  const auto dropped = runtime_->dropped_stop_evidence() + stop_diagnostic_publish_lost_;
  if (dropped != stop_evidence_dropped_) {
    diagnostic_msgs::msg::DiagnosticStatus item;
    item.name = "washbot_p6/stop_transport";
    item.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    item.message = "bounded STOP transport evidence dropped";
    item.values = {kv("stage","dropped"), kv("dropped_total",num(dropped))};
    batch.status.push_back(std::move(item));
  }
  for (int i = 0; i < 16 && runtime_->take_stop_evidence(e); ++i) {
    diagnostic_msgs::msg::DiagnosticStatus item;
    item.name = "washbot_p6/stop_transport"; item.hardware_id = "p6_rc1";
    item.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    item.message = "STOP transport observation";
    const char *stage = "unknown";
    switch (e.stage) {
      case po::StopStage::IntentReceived: stage = "intent_received"; break;
      case po::StopStage::Queued: stage = "queued"; break;
      case po::StopStage::UdpSend: stage = "udp_send"; break;
      case po::StopStage::Response: stage = "response"; break;
      case po::StopStage::StopEvent: stage = "stop_event"; break;
      case po::StopStage::ReleaseQueued: stage = "release_queued"; break;
      case po::StopStage::IntentBound: stage = "intent_bound"; break;
    }
    item.values = {kv("stage",stage), kv("observed_monotonic_ns",num(e.observed_ns))};
    if (e.handle) item.values.push_back(kv("handle",num(e.handle)));
    if (e.boot) item.values.push_back(kv("boot_id",num(e.boot)));
    if (e.session) item.values.push_back(kv("session_id",num(e.session)));
    if (e.request) item.values.push_back(kv("request_id",num(e.request)));
    if (e.stage == po::StopStage::IntentReceived || e.stage == po::StopStage::IntentBound) {
      item.values.push_back(kv("input_seq",num(e.input_seq)));
    } else if (e.stage == po::StopStage::Queued && e.input_seq) {
      item.values.push_back(kv("input_seq",num(e.input_seq)));
    } else if (e.stage == po::StopStage::UdpSend) {
      item.values.push_back(kv("frame_seq",num(e.frame_seq)));
      item.values.push_back(kv("sendto_ok",e.outcome ? "true" : "false"));
      if (e.code) item.values.push_back(kv("errno",num(e.code)));
    } else if (e.stage == po::StopStage::Response || e.stage == po::StopStage::StopEvent) {
      item.values.push_back(kv("wire_code",num(e.code)));
      item.values.push_back(kv("session_processed",e.outcome ? "true" : "false"));
      if (e.stage == po::StopStage::Response) {
        item.values.push_back(kv("ref_seq",num(e.frame_seq)));
        item.values.push_back(kv("wire_kind",e.code == 0 ? "ACCEPTED" : "NON_ACCEPTED_RESPONSE"));
      } else {
        item.values.push_back(kv("frame_seq",num(e.frame_seq)));
        item.values.push_back(kv("event_id",num(e.event_id)));
        item.values.push_back(kv("wire_kind",e.code == static_cast<int>(pw::EventKind::Stopped)
            ? "STOPPED" : "STOP_UNCONFIRMED"));
        item.values.push_back(kv("mcu_stamp_ms",num(e.mcu_stamp_ms)));
      }
    }
    batch.status.push_back(std::move(item));
  }
  diagnostic_msgs::msg::DiagnosticStatus link;
  link.name = "washbot_p6/link_evidence"; link.hardware_id = "p6_rc1";
  link.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  link.message = "owner LINK observation";
  link.values = {kv("boot_id",num(s.boot)), kv("session_id",num(s.session)),
                 kv("link_published",s.have_link ? "true" : "false"),
                 kv("link_withheld_reason",s.link_withheld_reason)};
  if (s.last_link_rx_ns) {
    link.values.push_back(kv("last_link_rx_monotonic_ns",num(s.last_link_rx_ns)));
    link.values.push_back(kv("last_link_boot_id",num(s.last_link.boot_id)));
    link.values.push_back(kv("last_link_session_id",num(s.last_link.active_session)));
    link.values.push_back(kv("last_link_state",num(static_cast<unsigned>(s.last_link.state))));
    link.values.push_back(kv("last_link_flags",num(static_cast<unsigned>(s.last_link.flags))));
    link.values.push_back(kv("last_link_fault_class",num(static_cast<unsigned>(s.last_link.fault_class))));
    link.values.push_back(kv("last_link_mcu_stamp_ms",num(s.last_link.stamp_ms)));
  }
  batch.status.push_back(std::move(link));
  {
    batch.header.stamp = now();
    try {
      stop_diag_pub_->publish(batch);
      stop_evidence_dropped_ = dropped;
    } catch (const rclcpp::exceptions::RCLError &) {
      stop_diagnostic_publish_lost_ += static_cast<uint64_t>(batch.status.size() - 1);
    }
  }
}

void P6Node::publish_state() {
  const auto s = runtime_->state();
  SessionMsg a;
  a.api_version = SessionMsg::API_VERSION;
  a.handle = s.handle; a.boot_id = s.boot; a.session_id = s.session;
  switch (s.phase) {
    case ps::Phase::NoLink: a.state = SessionMsg::INACTIVE; a.reason = "waiting_for_link"; break;
    case ps::Phase::Ready:
      a.state = SessionMsg::INACTIVE; a.handle = 0; a.session_id = 0; a.reason = "ready"; break;
    case ps::Phase::Opening: a.state = SessionMsg::OPENING; a.reason = "open_queued_or_sent"; break;
    case ps::Phase::Active:
      a.state = SessionMsg::ACTIVE; a.reason = s.motion_locked ? "active_motion_locked" : "active"; break;
    case ps::Phase::Closing: a.state = SessionMsg::CLOSING; a.reason = "closing"; break;
    case ps::Phase::Lost: a.state = SessionMsg::INVALIDATED; a.reason = "session_invalidated"; break;
  }
  if (s.awaiting_active_link) {
    a.state = SessionMsg::OPENING;
    a.reason = s.release_required ? "awaiting_current_link_release_required" : "awaiting_current_link";
  } else if (s.phase == ps::Phase::Active && s.release_required) {
    a.reason = s.release_stop_pending ? "awaiting_stop_confirmation_or_health" : "awaiting_release";
  }
  if (s.sequence_exhausted) a.reason = "sequence_exhausted_reacquire_required";
  if (s.release_status == ps::ReleaseStatus::Stopping ||
      s.release_status == ps::ReleaseStatus::Closing) {
    a.state = SessionMsg::CLOSING; a.reason = "release_stopping_then_close";
  } else if (s.release_status == ps::ReleaseStatus::Complete) {
    a.state = SessionMsg::INACTIVE; a.handle = 0; a.session_id = 0; a.reason = "release_complete";
  } else if (s.release_status == ps::ReleaseStatus::Unknown) {
    a.state = SessionMsg::INVALIDATED; a.reason = "release_outcome_unknown";
  }
  if (s.owner_invalidated) a.reason = "owner_fail_closed_restart_required";
  if (s.evidence_fault) a.reason = "evidence_overflow_motion_locked";
  if (s.have_link) {
    a.mcu_stamp_ms = s.link.stamp_ms; a.health_flags = s.link.flags;
    a.host_rx_monotonic_ns = s.link_rx_ns;
  }
  session_pub_->publish(a);

  MotionMsg m;
  m.api_version = MotionMsg::API_VERSION;
  m.handle = s.handle; m.boot_id = s.boot; m.session_id = s.session;
  m.phase = MotionMsg::PHASE_UNKNOWN; m.stop_state = MotionMsg::STOP_UNKNOWN;
  if (s.have_motion) {
    const auto &x = s.motion;
    m.reason = x.reason ? x.reason : "unknown";
    switch (x.phase) {
      case pm::Phase::Idle: m.phase = MotionMsg::PHASE_IDLE; break;
      case pm::Phase::Running: m.phase = MotionMsg::PHASE_RUNNING; break;
      case pm::Phase::Stopping: m.phase = MotionMsg::PHASE_STOPPING; break;
      case pm::Phase::Reached: m.phase = MotionMsg::PHASE_TERMINAL_PENDING; break;
      case pm::Phase::Fault: m.phase = MotionMsg::PHASE_FAULT; break;
    }
    const auto &g = s.accepted_goal;
    if (g.request && g.handle == s.handle && g.boot == s.boot && g.session == s.session &&
        g.action == x.action_id && g.revision == x.revision && g.request == x.request_id) {
      m.action_id = g.action; m.revision = g.revision; m.request_id = g.request;
      m.direction = g.direction; m.target = g.target; m.result = s.goal_result;
      m.unit = g.operation == static_cast<uint8_t>(pw::ControlOperation::DriveGoal)
                   ? MotionMsg::UNIT_MM : MotionMsg::UNIT_MRAD;
      if (x.request_id == g.request && x.progress_valid) {
        m.progress = x.progress; m.progress_valid = true; m.mcu_progress_ms = x.mcu_progress_ms;
        if (x.host_rx_steady_ms == s.action_rx_ms) m.host_rx_monotonic_ns = s.action_rx_ns;
      }
    } else if (x.phase == pm::Phase::Running) {
      m.phase = MotionMsg::PHASE_UNKNOWN;
      m.reason = "goal_queued_awaiting_mcu_acceptance";
    }
  } else {
    m.reason = "no_motion_authority";
  }
  if (s.awaiting_active_link || s.release_required) {
    m.phase = MotionMsg::PHASE_UNKNOWN;
    m.reason = s.awaiting_active_link ? "awaiting_current_link" : "awaiting_release";
  }
  m.stop_request_id = s.stop_request_id;
  switch (s.stop_status) {
    case ps::StopStatus::None: m.stop_state = MotionMsg::STOP_NONE; break;
    case ps::StopStatus::Pending:
    case ps::StopStatus::Accepted: m.stop_state = MotionMsg::STOP_PENDING; break;
    case ps::StopStatus::Stopped: m.stop_state = MotionMsg::STOP_CONFIRMED; break;
    case ps::StopStatus::Unconfirmed:
    case ps::StopStatus::TimedOut:
    case ps::StopStatus::Rejected: m.stop_state = MotionMsg::STOP_UNCONFIRMED; break;
  }
  motion_pub_->publish(m);
  publish_diagnostic_evidence(s);
}

int main(int argc, char **argv) {
  if (argc == 3 && std::string(argv[1]) == "--p6-provision") {
    try {
      po::provision(argv[2]);
      std::cout << "P6 allocator provisioned; never reset existing state automatically\n";
      return 0;
    } catch (const std::exception &e) {
      std::cerr << "P6 provisioning failed: " << e.what() << '\n';
      return 2;
    }
  }
  for (int i = 1; i < argc; ++i) if (std::string(argv[i]) == "--p6-provision") {
    std::cerr << "usage: base_driver_node --p6-provision /absolute/existing/empty_0700_dir\n";
    return 2;
  }
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<P6Node>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "P6 RC1 owner startup/runtime failed: " << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
