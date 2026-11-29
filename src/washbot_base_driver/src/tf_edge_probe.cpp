#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rmw/types.h"
#include "tf2_msgs/msg/tf_message.hpp"

using namespace std::chrono_literals;

namespace
{

std::string without_leading_slash(const std::string &frame)
{
  const auto first = frame.find_first_not_of('/');
  return first == std::string::npos ? std::string{} : frame.substr(first);
}

std::string gid_hex(const rmw_gid_t &gid)
{
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (const uint8_t byte : gid.data) {
    stream << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return stream.str();
}

class TfEdgeProbe : public rclcpp::Node
{
public:
  TfEdgeProbe(std::string parent, std::string child)
  : Node(
      "washbot_tf_edge_probe",
      rclcpp::NodeOptions()
      .enable_rosout(false)
      .start_parameter_services(false)
      .start_parameter_event_publisher(false)),
    parent_(without_leading_slash(parent)),
    child_(without_leading_slash(child))
  {
    dynamic_subscription_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).best_effort(),
      [this](
        tf2_msgs::msg::TFMessage::ConstSharedPtr message,
        const rclcpp::MessageInfo &info)
      {
        observe("/tf", *message, info);
      });
    static_subscription_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](
        tf2_msgs::msg::TFMessage::ConstSharedPtr message,
        const rclcpp::MessageInfo &info)
      {
        observe("/tf_static", *message, info);
      });
  }

  void print_result() const
  {
    std::set<std::string> topics;
    for (const auto &source : sources_) {
      topics.insert(source.first);
    }
    std::cout << sources_.size() << "|";
    bool first = true;
    for (const auto &topic : topics) {
      if (!first) {
        std::cout << ",";
      }
      std::cout << topic;
      first = false;
    }
    std::cout << std::endl;
  }

private:
  void observe(
    const std::string &topic, const tf2_msgs::msg::TFMessage &message,
    const rclcpp::MessageInfo &info)
  {
    for (const auto &transform : message.transforms) {
      if (without_leading_slash(transform.header.frame_id) == parent_ &&
          without_leading_slash(transform.child_frame_id) == child_)
      {
        sources_.insert({
          topic, gid_hex(info.get_rmw_message_info().publisher_gid)});
      }
    }
  }

  std::string parent_;
  std::string child_;
  std::set<std::pair<std::string, std::string>> sources_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_subscription_;
};

}  // namespace

int main(int argc, char **argv)
{
  if (argc != 3) {
    std::cerr << "usage: tf_edge_probe PARENT CHILD" << std::endl;
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfEdgeProbe>(argv[1], argv[2]);
  // Fresh ROS CLI processes need time for DDS discovery on the robot host.
  // A 1.5 s window intermittently missed healthy 50 Hz EKF and SLAM TF
  // publishers, which caused false safety-preflight rejections.
  const auto deadline = std::chrono::steady_clock::now() + 3500ms;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  node->print_result();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
