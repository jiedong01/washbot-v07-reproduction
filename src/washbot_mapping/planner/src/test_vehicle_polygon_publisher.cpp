// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

namespace washbot_planner {

class TestVehiclePolygonPublisher : public rclcpp::Node {
public:
  TestVehiclePolygonPublisher() : Node("test_vehicle_polygon_publisher") {
    frame_id_ = declare_parameter<std::string>("frame_id", "odom");
    scenario_ = declare_parameter<std::string>("scenario", "rectangle");
    polygon_topic_ = declare_parameter<std::string>(
        "polygon_topic", "/washbot_planner/vehicle_polygon");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    robot_x_ = declare_parameter<double>("robot_x", -0.7);
    robot_y_ = declare_parameter<double>("robot_y", 0.2);
    robot_yaw_ = declare_parameter<double>("robot_yaw", 0.0);

    const auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    polygon_publisher_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
        polygon_topic_, latched_qos);
    odom_publisher_ =
        create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    timer_ = create_wall_timer(
        500ms, std::bind(&TestVehiclePolygonPublisher::publish_scenario, this));
    RCLCPP_INFO(get_logger(),
                "Artificial polygon test publisher ready: scenario=%s frame=%s",
                scenario_.c_str(), frame_id_.c_str());
  }

private:
  std::vector<std::pair<double, double>> scenario_points() const {
    if (scenario_ == "rectangle") {
      return {{0.0, 0.0}, {4.8, 0.0}, {4.8, 2.0}, {0.0, 2.0}};
    }
    if (scenario_ == "trapezoid") {
      return {{0.0, 0.0}, {4.8, 0.2}, {4.35, 2.15}, {0.3, 2.0}};
    }
    throw std::invalid_argument("scenario must be rectangle or trapezoid");
  }

  void publish_scenario() {
    const auto stamp = now();
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = frame_id_;
    odom.header.stamp = stamp;
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = robot_x_;
    odom.pose.pose.position.y = robot_y_;
    odom.pose.pose.orientation.z = std::sin(robot_yaw_ * 0.5);
    odom.pose.pose.orientation.w = std::cos(robot_yaw_ * 0.5);
    odom_publisher_->publish(odom);

    if (polygon_published_) {
      return;
    }

    geometry_msgs::msg::PolygonStamped polygon;
    polygon.header.frame_id = frame_id_;
    polygon.header.stamp = stamp;
    try {
      for (const auto &point : scenario_points()) {
        geometry_msgs::msg::Point32 message_point;
        message_point.x = static_cast<float>(point.first);
        message_point.y = static_cast<float>(point.second);
        polygon.polygon.points.push_back(message_point);
      }
    } catch (const std::exception &exception) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s",
                            exception.what());
      return;
    }
    polygon_publisher_->publish(polygon);
    polygon_published_ = true;
  }

  std::string frame_id_;
  std::string scenario_;
  std::string polygon_topic_;
  std::string odom_topic_;
  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_yaw_{0.0};
  bool polygon_published_{false};
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
      polygon_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace washbot_planner

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(
      std::make_shared<washbot_planner::TestVehiclePolygonPublisher>());
  rclcpp::shutdown();
  return 0;
}
