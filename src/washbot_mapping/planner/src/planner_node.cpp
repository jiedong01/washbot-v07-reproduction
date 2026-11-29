// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstdint>
#include <ctime>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "washbot_planner/polygon_planner.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace washbot_planner {
namespace {

std::string expand_user_path(const std::string &path) {
  if (path.empty() || path.front() != '~') {
    return path;
  }
  const char *home = std::getenv("HOME");
  if (home == nullptr) {
    return path;
  }
  if (path.size() == 1U) {
    return std::string(home);
  }
  if (path[1] == '/') {
    return std::string(home) + path.substr(1);
  }
  return path;
}

std::string stamp_filename() {
  const std::time_t now = std::time(nullptr);
  std::tm local_tm{};
  localtime_r(&now, &local_tm);
  std::ostringstream name;
  name << std::put_time(&local_tm, "%Y%m%d_%H%M%S") << "_path.yaml";
  return name.str();
}

}  // namespace

class PlannerNode : public rclcpp::Node {
public:
  PlannerNode() : Node("washbot_planner") {
    frame_id_ = declare_parameter<std::string>("frame_id", "odom");
    polygon_topic_ = declare_parameter<std::string>(
        "polygon_topic", "/washbot_planner/vehicle_polygon");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    path_topic_ =
        declare_parameter<std::string>("path_topic", "/washbot_planner/path");
    speed_profile_topic_ = declare_parameter<std::string>(
        "speed_profile_topic", "/washbot_planner/speed_profile");
    status_topic_ = declare_parameter<std::string>("status_topic",
                                                   "/washbot_planner/status");
    vehicle_marker_topic_ = declare_parameter<std::string>(
        "vehicle_marker_topic", "/washbot_planner/vehicle_marker");
    offset_marker_topic_ = declare_parameter<std::string>(
        "offset_marker_topic", "/washbot_planner/offset_marker");
    path_marker_topic_ = declare_parameter<std::string>(
        "path_marker_topic", "/washbot_planner/path_marker");
    robot_marker_topic_ = declare_parameter<std::string>(
        "robot_marker_topic", "/washbot_planner/robot_marker");

    declare_parameter<double>("wash_distance", 0.6);
    declare_parameter<double>("waypoint_spacing", 0.1);
    declare_parameter<double>("corner_radius", 0.3);
    declare_parameter<double>("corner_speed", 0.1);
    declare_parameter<double>("cruise_speed", 0.25);
    declare_parameter<std::string>("path_direction", "clockwise");
    declare_parameter<bool>("use_prescribed_start", false);
    declare_parameter<double>("start_x", 0.0);
    declare_parameter<double>("start_y", 0.0);
    declare_parameter<bool>("auto_export", true);
    declare_parameter<std::string>(
        "export_directory", "~/ros2_ws/maps/mapping");

    const auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_publisher_ =
        create_publisher<nav_msgs::msg::Path>(path_topic_, latched_qos);
    speed_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
        speed_profile_topic_, latched_qos);
    status_publisher_ =
        create_publisher<std_msgs::msg::String>(status_topic_, latched_qos);
    vehicle_marker_publisher_ =
        create_publisher<visualization_msgs::msg::Marker>(vehicle_marker_topic_,
                                                          latched_qos);
    offset_marker_publisher_ =
        create_publisher<visualization_msgs::msg::Marker>(offset_marker_topic_,
                                                          latched_qos);
    path_marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
        path_marker_topic_, latched_qos);
    robot_marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
        robot_marker_topic_, latched_qos);

    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&PlannerNode::on_odom, this, std::placeholders::_1));
    polygon_subscription_ =
        create_subscription<geometry_msgs::msg::PolygonStamped>(
            polygon_topic_, rclcpp::QoS(10).reliable(),
            std::bind(&PlannerNode::on_polygon, this, std::placeholders::_1));
    export_service_ = create_service<std_srvs::srv::Trigger>(
        "/washbot_planner/export_path",
        std::bind(&PlannerNode::on_export, this, std::placeholders::_1,
                  std::placeholders::_2));

    publish_status("WAITING_FOR_ODOM_AND_POLYGON");
    RCLCPP_INFO(get_logger(),
                "washbot_planner ready: frame=%s polygon=%s odom=%s path=%s; "
                "publishes no cmd_vel",
                frame_id_.c_str(), polygon_topic_.c_str(), odom_topic_.c_str(),
                path_topic_.c_str());
  }

private:
  PlannerOptions read_options() const {
    PlannerOptions options;
    options.wash_distance = get_parameter("wash_distance").as_double();
    options.waypoint_spacing = get_parameter("waypoint_spacing").as_double();
    options.corner_radius = get_parameter("corner_radius").as_double();
    options.corner_speed = get_parameter("corner_speed").as_double();
    options.cruise_speed = get_parameter("cruise_speed").as_double();
    options.direction =
        parse_path_direction(get_parameter("path_direction").as_string());
    return options;
  }

  bool use_prescribed_start() const {
    return get_parameter("use_prescribed_start").as_bool();
  }

  Point2 start_reference() const {
    if (use_prescribed_start()) {
      return Point2{
          get_parameter("start_x").as_double(),
          get_parameter("start_y").as_double(),
      };
    }
    return Point2{
        latest_odom_.pose.pose.position.x,
        latest_odom_.pose.pose.position.y,
    };
  }

  bool ready_to_plan() const {
    if (!has_polygon_) {
      return false;
    }
    if (use_prescribed_start()) {
      return true;
    }
    return has_odom_ && latest_odom_.header.frame_id == frame_id_;
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr message) {
    if (!std::isfinite(message->pose.pose.position.x) ||
        !std::isfinite(message->pose.pose.position.y)) {
      publish_status("ERROR_ODOM_NON_FINITE_POSE");
      has_odom_ = false;
      return;
    }

    latest_odom_ = *message;
    has_odom_ = true;
    if (message->header.frame_id == frame_id_) {
      publish_robot_marker();
    }
    if (ready_to_plan() && !has_published_for_latest_polygon_) {
      create_plan();
    } else if (!use_prescribed_start() &&
               message->header.frame_id != frame_id_) {
      publish_status("ERROR_ODOM_FRAME expected=" + frame_id_ +
                     " actual=" + message->header.frame_id);
    }
  }

  void on_polygon(const geometry_msgs::msg::PolygonStamped::SharedPtr message) {
    latest_polygon_ = *message;
    has_polygon_ = true;
    has_published_for_latest_polygon_ = false;
    if (message->header.frame_id != frame_id_) {
      publish_failure("polygon_frame_mismatch expected=" + frame_id_ +
                      " actual=" + message->header.frame_id);
      return;
    }
    publish_vehicle_marker();
    if (!ready_to_plan()) {
      if (use_prescribed_start()) {
        publish_status("WAITING_FOR_VALID_POLYGON");
      } else {
        publish_status("WAITING_FOR_ODOM polygon_received=true");
      }
      return;
    }
    create_plan();
  }

  void on_export(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!has_cached_path_) {
      response->success = false;
      response->message = "no_path_to_export";
      return;
    }
    std::string path;
    if (!export_cached_path(&path)) {
      response->success = false;
      response->message = "export_failed";
      return;
    }
    response->success = true;
    response->message = path;
  }

  void create_plan() {
    if (latest_polygon_.header.frame_id != frame_id_) {
      publish_failure("frame_contract_not_satisfied");
      return;
    }
    if (!use_prescribed_start() &&
        (!has_odom_ || latest_odom_.header.frame_id != frame_id_)) {
      publish_failure("odom_required_without_prescribed_start");
      return;
    }

    std::vector<Point2> polygon;
    polygon.reserve(latest_polygon_.polygon.points.size());
    for (const auto &point : latest_polygon_.polygon.points) {
      polygon.push_back({point.x, point.y});
    }

    PlannerOptions options;
    try {
      options = read_options();
    } catch (const std::exception &exception) {
      publish_failure(std::string("invalid_parameter: ") + exception.what());
      return;
    }

    const Point2 reference = start_reference();
    const PlanResult result = plan_washing_path(polygon, reference, options);
    if (!result.ok) {
      publish_failure(result.error);
      return;
    }

    const auto stamp = now();
    nav_msgs::msg::Path path_message;
    path_message.header.frame_id = frame_id_;
    path_message.header.stamp = stamp;
    path_message.poses.reserve(result.path.waypoints.size());

    std_msgs::msg::Float32MultiArray speed_message;
    speed_message.layout.dim.resize(1U);
    speed_message.layout.dim.front().label = "path_pose_index";
    speed_message.layout.dim.front().size =
        static_cast<std::uint32_t>(result.path.waypoints.size());
    speed_message.layout.dim.front().stride =
        static_cast<std::uint32_t>(result.path.waypoints.size());
    speed_message.data.reserve(result.path.waypoints.size());

    cached_waypoints_ = result.path.waypoints;
    cached_options_ = options;
    cached_start_ = reference;
    has_cached_path_ = true;

    for (const auto &waypoint : result.path.waypoints) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_message.header;
      pose.pose.position.x = waypoint.position.x;
      pose.pose.position.y = waypoint.position.y;
      pose.pose.orientation.z = std::sin(waypoint.yaw * 0.5);
      pose.pose.orientation.w = std::cos(waypoint.yaw * 0.5);
      path_message.poses.push_back(pose);
      speed_message.data.push_back(
          static_cast<float>(waypoint.recommended_speed));
    }
    cached_path_ = path_message;

    path_publisher_->publish(path_message);
    speed_publisher_->publish(speed_message);
    publish_offset_marker(result.path.offset_polygon, stamp);
    publish_path_marker(result.path.waypoints, stamp);
    has_published_for_latest_polygon_ = true;

    std::string export_path;
    if (get_parameter("auto_export").as_bool()) {
      export_cached_path(&export_path);
    }

    std::ostringstream status;
    status << "OK frame=" << frame_id_
           << " direction=" << to_string(options.direction)
           << " vehicle_vertices=" << result.path.vehicle_polygon.size()
           << " path_poses=" << result.path.waypoints.size()
           << " nearest_source_index=" << result.path.nearest_source_index
           << " start_x=" << reference.x << " start_y=" << reference.y
           << " prescribed_start="
           << (use_prescribed_start() ? "true" : "false")
           << " wash_distance=" << options.wash_distance
           << " waypoint_spacing_max=" << options.waypoint_spacing
           << " corner_radius=" << options.corner_radius
           << " corner_speed_profile=" << options.corner_speed;
    if (!export_path.empty()) {
      status << " export=" << export_path;
    }
    publish_status(status.str());
    RCLCPP_INFO(get_logger(), "%s", status.str().c_str());
  }

  bool export_cached_path(std::string *written_path) {
    if (!has_cached_path_) {
      return false;
    }
    const std::string directory = expand_user_path(
        get_parameter("export_directory").as_string());
    const std::string mkdir_cmd = "mkdir -p '" + directory + "'";
    if (std::system(mkdir_cmd.c_str()) != 0) {
      RCLCPP_WARN(get_logger(), "export mkdir failed: %s", directory.c_str());
      return false;
    }
    const std::string full_path = directory + "/" + stamp_filename();
    std::ofstream stream(full_path);
    if (!stream.is_open()) {
      RCLCPP_WARN(get_logger(), "export open failed: %s", full_path.c_str());
      return false;
    }
    stream << std::setprecision(9);
    stream << "frame_id: " << frame_id_ << "\n";
    stream << "wash_distance: " << cached_options_.wash_distance << "\n";
    stream << "waypoint_spacing: " << cached_options_.waypoint_spacing << "\n";
    stream << "corner_radius: " << cached_options_.corner_radius << "\n";
    stream << "path_direction: " << to_string(cached_options_.direction) << "\n";
    stream << "prescribed_start: "
           << (use_prescribed_start() ? "true" : "false") << "\n";
    stream << "start_x: " << cached_start_.x << "\n";
    stream << "start_y: " << cached_start_.y << "\n";
    stream << "waypoints:\n";
    for (std::size_t index = 0; index < cached_waypoints_.size(); ++index) {
      const auto &waypoint = cached_waypoints_[index];
      stream << "  - index: " << index << "\n";
      stream << "    x: " << waypoint.position.x << "\n";
      stream << "    y: " << waypoint.position.y << "\n";
      stream << "    yaw: " << waypoint.yaw << "\n";
      stream << "    recommended_speed: " << waypoint.recommended_speed << "\n";
      stream << "    is_corner: " << (waypoint.is_corner ? "true" : "false")
             << "\n";
    }
    stream.close();
    last_export_path_ = full_path;
    if (written_path != nullptr) {
      *written_path = full_path;
    }
    RCLCPP_INFO(get_logger(), "exported path: %s", full_path.c_str());
    return true;
  }

  visualization_msgs::msg::Marker
  line_marker(const std::string &marker_namespace, const int id,
              const float red, const float green, const float blue,
              const rclcpp::Time &stamp) const {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = stamp;
    marker.ns = marker_namespace;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.04;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = 1.0;
    return marker;
  }

  static geometry_msgs::msg::Point marker_point(const Point2 &point) {
    geometry_msgs::msg::Point result;
    result.x = point.x;
    result.y = point.y;
    return result;
  }

  void publish_vehicle_marker() {
    auto marker = line_marker("vehicle_polygon", 0, 1.0F, 0.75F, 0.0F, now());
    for (const auto &point : latest_polygon_.polygon.points) {
      geometry_msgs::msg::Point marker_value;
      marker_value.x = point.x;
      marker_value.y = point.y;
      marker.points.push_back(marker_value);
    }
    if (!marker.points.empty()) {
      marker.points.push_back(marker.points.front());
    }
    vehicle_marker_publisher_->publish(marker);
  }

  void publish_offset_marker(const std::vector<Point2> &polygon,
                             const rclcpp::Time &stamp) {
    auto marker = line_marker("offset_polygon", 0, 0.0F, 0.9F, 0.2F, stamp);
    for (const auto &point : polygon) {
      marker.points.push_back(marker_point(point));
    }
    if (!marker.points.empty()) {
      marker.points.push_back(marker.points.front());
    }
    offset_marker_publisher_->publish(marker);
  }

  void publish_path_marker(const std::vector<Waypoint> &path,
                           const rclcpp::Time &stamp) {
    auto marker = line_marker("washing_path", 0, 0.1F, 0.45F, 1.0F, stamp);
    marker.scale.x = 0.025;
    for (const auto &waypoint : path) {
      marker.points.push_back(marker_point(waypoint.position));
    }
    path_marker_publisher_->publish(marker);
  }

  void publish_robot_marker() {
    visualization_msgs::msg::Marker marker;
    marker.header = latest_odom_.header;
    marker.header.stamp = now();
    marker.ns = "robot_pose";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = latest_odom_.pose.pose;
    marker.scale.x = 0.45;
    marker.scale.y = 0.12;
    marker.scale.z = 0.12;
    marker.color.r = 0.85F;
    marker.color.g = 0.1F;
    marker.color.b = 0.85F;
    marker.color.a = 1.0F;
    robot_marker_publisher_->publish(marker);
  }

  void publish_failure(const std::string &reason) {
    has_published_for_latest_polygon_ = true;
    nav_msgs::msg::Path empty_path;
    empty_path.header.frame_id = frame_id_;
    empty_path.header.stamp = now();
    path_publisher_->publish(empty_path);
    std_msgs::msg::Float32MultiArray empty_profile;
    speed_publisher_->publish(empty_profile);
    publish_status("ERROR " + reason);
    RCLCPP_WARN(get_logger(), "Planning rejected safely: %s", reason.c_str());
  }

  void publish_status(const std::string &value) {
    std_msgs::msg::String message;
    message.data = value;
    status_publisher_->publish(message);
  }

  std::string frame_id_;
  std::string polygon_topic_;
  std::string odom_topic_;
  std::string path_topic_;
  std::string speed_profile_topic_;
  std::string status_topic_;
  std::string vehicle_marker_topic_;
  std::string offset_marker_topic_;
  std::string path_marker_topic_;
  std::string robot_marker_topic_;

  bool has_odom_{false};
  bool has_polygon_{false};
  bool has_published_for_latest_polygon_{false};
  bool has_cached_path_{false};
  nav_msgs::msg::Odometry latest_odom_;
  geometry_msgs::msg::PolygonStamped latest_polygon_;
  nav_msgs::msg::Path cached_path_;
  std::vector<Waypoint> cached_waypoints_;
  PlannerOptions cached_options_;
  Point2 cached_start_;
  std::string last_export_path_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
      speed_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      vehicle_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      offset_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      path_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      robot_marker_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr
      polygon_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr export_service_;
};

}  // namespace washbot_planner

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<washbot_planner::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
