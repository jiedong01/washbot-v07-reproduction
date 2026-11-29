// Match each transform *message* to its DDS writer. A node advertising /tf
// without sending a particular edge is not an authority for that edge.
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using namespace std::chrono_literals;
using TransformBatch = tf2_msgs::msg::TFMessage;
using Edge = std::pair<std::string, std::string>;

std::string writer_id(const uint8_t * bytes)
{
  std::ostringstream out;
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    out << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(bytes[i]);
  }
  return out.str();
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("site_tf_audit");
  std::map<Edge, std::set<std::string>> edges;
  auto observe = [&edges](const TransformBatch::ConstSharedPtr msg, const rclcpp::MessageInfo &info) {
    auto id = writer_id(info.get_rmw_message_info().publisher_gid.data);
    for (const auto &tf : msg->transforms) {
      edges[{tf.header.frame_id, tf.child_frame_id}].insert(id);
    }
  };
  auto live = node->create_subscription<TransformBatch>("/tf", rclcpp::QoS(100), observe);
  auto fixed = node->create_subscription<TransformBatch>("/tf_static",
    rclcpp::QoS(10).transient_local(), observe);
  const auto end = std::chrono::steady_clock::now() + 4s;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(5ms);
  }
  std::map<std::string, std::string> writers;
  for (const auto topic : {"/tf", "/tf_static"}) {
    for (const auto &endpoint : node->get_publishers_info_by_topic(topic)) {
      writers[writer_id(endpoint.endpoint_gid().data())] = endpoint.node_name();
    }
  }
  for (const auto &edge : edges) {
    for (const auto &writer : edge.second) {
      std::cout << edge.first.first << '\t' << edge.first.second << '\t'
                << writers[writer] << '\t' << writer << '\n';
    }
  }
  rclcpp::shutdown();
  return edges.empty() ? 1 : 0;
}
