// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

namespace washbot_planner {

class PathFollowerAdapter : public rclcpp::Node {
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;

  PathFollowerAdapter() : Node("washbot_path_follower_adapter") {
    path_topic_ =
        declare_parameter<std::string>("path_topic", "/washbot_planner/path");
    action_name_ =
        declare_parameter<std::string>("follow_path_action", "/follow_path");
    status_topic_ = declare_parameter<std::string>(
        "status_topic", "/washbot_planner/execution_status");
    execute_service_name_ = declare_parameter<std::string>(
        "execute_service", "/washbot_planner/execute_path");
    cancel_service_name_ = declare_parameter<std::string>(
        "cancel_service", "/washbot_planner/cancel_path");
    controller_id_ =
        declare_parameter<std::string>("controller_id", "FollowPath");
    goal_checker_id_ = declare_parameter<std::string>("goal_checker_id",
                                                      "general_goal_checker");
    closed_path_tolerance_ =
        declare_parameter<double>("closed_path_tolerance", 0.05);
    execution_enabled_ = declare_parameter<bool>("execution_enabled", false);
    auto_execute_ = declare_parameter<bool>("auto_execute", false);

    const auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_publisher_ =
        create_publisher<std_msgs::msg::String>(status_topic_, latched_qos);
    path_subscription_ = create_subscription<nav_msgs::msg::Path>(
        path_topic_, latched_qos,
        std::bind(&PathFollowerAdapter::on_path, this, std::placeholders::_1));
    action_client_ =
        rclcpp_action::create_client<FollowPath>(this, action_name_);
    execute_service_ = create_service<std_srvs::srv::Trigger>(
        execute_service_name_,
        std::bind(&PathFollowerAdapter::on_execute, this, std::placeholders::_1,
                  std::placeholders::_2));
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
        cancel_service_name_,
        std::bind(&PathFollowerAdapter::on_cancel, this, std::placeholders::_1,
                  std::placeholders::_2));

    publish_status(execution_enabled_ ? "IDLE execution_enabled=true"
                                      : "LOCKED execution_enabled=false");
    RCLCPP_INFO(get_logger(),
                "FollowPath adapter ready: path=%s action=%s "
                "execution_enabled=%s; publishes no cmd_vel",
                path_topic_.c_str(), action_name_.c_str(),
                execution_enabled_ ? "true" : "false");
  }

private:
  void on_path(const nav_msgs::msg::Path::SharedPtr message) {
    if (message->poses.empty()) {
      std::lock_guard<std::mutex> lock(mutex_);
      has_path_ = false;
      publish_status("NO_VALID_PATH empty_path_received");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_path_ = *message;
      has_path_ = true;
    }
    std::ostringstream status;
    status << "PATH_READY poses=" << message->poses.size()
           << " frame=" << message->header.frame_id;
    publish_status(status.str());
    if (execution_enabled_ && auto_execute_) {
      std::string reason;
      if (!send_latest_path(reason)) {
        publish_status("EXECUTE_REJECTED " + reason);
      }
    }
  }

  void on_execute(const std_srvs::srv::Trigger::Request::SharedPtr,
                  std_srvs::srv::Trigger::Response::SharedPtr response) {
    std::string reason;
    response->success = send_latest_path(reason);
    response->message = reason;
  }

  bool send_latest_path(std::string &reason) {
    if (!execution_enabled_) {
      reason = "execution_enabled=false";
      publish_status("EXECUTE_REJECTED " + reason);
      return false;
    }

    nav_msgs::msg::Path path;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_path_ || latest_path_.poses.empty()) {
        reason = "no_path_available";
        publish_status("EXECUTE_REJECTED " + reason);
        return false;
      }
      if (goal_active_) {
        reason = "goal_already_active";
        publish_status("EXECUTE_REJECTED " + reason);
        return false;
      }
      path = latest_path_;
      pending_segments_ = split_closed_path(path);
      total_segments_ = pending_segments_.size();
      current_segment_ = 0U;
    }

    if (!action_client_->wait_for_action_server(500ms)) {
      reason = "follow_path_action_unavailable";
      {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_segments_.clear();
      }
      publish_status("EXECUTE_REJECTED " + reason);
      return false;
    }

    return send_next_segment(reason);
  }

  std::deque<nav_msgs::msg::Path>
  split_closed_path(const nav_msgs::msg::Path &path) const {
    std::deque<nav_msgs::msg::Path> segments;
    if (path.poses.size() < 4U) {
      segments.push_back(path);
      return segments;
    }

    const auto &first = path.poses.front().pose.position;
    const auto &last = path.poses.back().pose.position;
    const double closure_distance = std::hypot(first.x - last.x, first.y - last.y);
    if (!std::isfinite(closure_distance) ||
        closure_distance > closed_path_tolerance_) {
      segments.push_back(path);
      return segments;
    }

    const std::size_t split_index = (path.poses.size() - 1U) / 2U;
    nav_msgs::msg::Path first_half;
    first_half.header = path.header;
    first_half.poses.assign(
        path.poses.begin(),
        path.poses.begin() + static_cast<std::ptrdiff_t>(split_index + 1U));
    nav_msgs::msg::Path second_half;
    second_half.header = path.header;
    second_half.poses.assign(
        path.poses.begin() + static_cast<std::ptrdiff_t>(split_index),
        path.poses.end());
    segments.push_back(std::move(first_half));
    segments.push_back(std::move(second_half));
    return segments;
  }

  bool send_next_segment(std::string &reason) {
    nav_msgs::msg::Path path;
    std::size_t segment_number = 0U;
    std::size_t segment_total = 0U;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (goal_active_) {
        reason = "goal_already_active";
        return false;
      }
      if (pending_segments_.empty()) {
        reason = "no_pending_path_segment";
        return false;
      }
      path = pending_segments_.front();
      pending_segments_.pop_front();
      ++current_segment_;
      segment_number = current_segment_;
      segment_total = total_segments_;
      goal_active_ = true;
    }

    FollowPath::Goal goal;
    goal.path = path;
    goal.controller_id = controller_id_;
    goal.goal_checker_id = goal_checker_id_;

    rclcpp_action::Client<FollowPath>::SendGoalOptions options;
    options.goal_response_callback =
        [this, segment_number,
         segment_total](const GoalHandleFollowPath::SharedPtr &goal_handle) {
          if (!goal_handle) {
            {
              std::lock_guard<std::mutex> lock(mutex_);
              goal_active_ = false;
              pending_segments_.clear();
            }
            publish_status("GOAL_REJECTED segment=" +
                           std::to_string(segment_number) + "/" +
                           std::to_string(segment_total));
            return;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            active_goal_ = goal_handle;
          }
          publish_status("GOAL_ACCEPTED segment=" +
                         std::to_string(segment_number) + "/" +
                         std::to_string(segment_total));
        };
    options.feedback_callback =
        [this](GoalHandleFollowPath::SharedPtr,
               const std::shared_ptr<const FollowPath::Feedback> feedback) {
          std::ostringstream status;
          status << "FOLLOWING distance_to_goal=" << feedback->distance_to_goal
                 << " speed=" << feedback->speed;
          publish_status(status.str());
        };
    options.result_callback = [this, segment_number, segment_total](
                                  const GoalHandleFollowPath::WrappedResult
                                      &result) {
      bool send_next = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        goal_active_ = false;
        active_goal_.reset();
        send_next = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                    !pending_segments_.empty();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          pending_segments_.clear();
        }
      }
      if (send_next) {
        publish_status("SEGMENT_SUCCEEDED segment=" +
                       std::to_string(segment_number) + "/" +
                       std::to_string(segment_total));
        std::string next_reason;
        if (!send_next_segment(next_reason)) {
          publish_status("NEXT_SEGMENT_REJECTED " + next_reason);
        }
        return;
      }

      switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        publish_status("SUCCEEDED segments=" +
                       std::to_string(segment_total));
        break;
      case rclcpp_action::ResultCode::ABORTED:
        publish_status("ABORTED segment=" +
                       std::to_string(segment_number));
        break;
      case rclcpp_action::ResultCode::CANCELED:
        publish_status("CANCELED segment=" +
                       std::to_string(segment_number));
        break;
      default:
        publish_status("UNKNOWN_RESULT segment=" +
                       std::to_string(segment_number));
        break;
      }
    };

    action_client_->async_send_goal(goal, options);
    reason = "goal_request_sent";
    publish_status("GOAL_REQUESTED segment=" +
                   std::to_string(segment_number) + "/" +
                   std::to_string(segment_total) + " poses=" +
                   std::to_string(path.poses.size()));
    return true;
  }

  void on_cancel(const std_srvs::srv::Trigger::Request::SharedPtr,
                 std_srvs::srv::Trigger::Response::SharedPtr response) {
    if (!execution_enabled_) {
      response->success = false;
      response->message = "execution_enabled=false";
      return;
    }

    GoalHandleFollowPath::SharedPtr goal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!goal_active_ || !active_goal_) {
        response->success = false;
        response->message = "no_active_goal";
        return;
      }
      goal = active_goal_;
      pending_segments_.clear();
    }
    action_client_->async_cancel_goal(goal);
    response->success = true;
    response->message = "cancel_request_sent";
    publish_status("CANCEL_REQUESTED");
  }

  void publish_status(const std::string &value) {
    std_msgs::msg::String message;
    message.data = value;
    status_publisher_->publish(message);
  }

  std::string path_topic_;
  std::string action_name_;
  std::string status_topic_;
  std::string execute_service_name_;
  std::string cancel_service_name_;
  std::string controller_id_;
  std::string goal_checker_id_;
  bool execution_enabled_{false};
  bool auto_execute_{false};
  double closed_path_tolerance_{0.05};

  std::mutex mutex_;
  bool has_path_{false};
  bool goal_active_{false};
  nav_msgs::msg::Path latest_path_;
  std::deque<nav_msgs::msg::Path> pending_segments_;
  std::size_t total_segments_{0U};
  std::size_t current_segment_{0U};
  GoalHandleFollowPath::SharedPtr active_goal_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  rclcpp_action::Client<FollowPath>::SharedPtr action_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr execute_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
};

}  // namespace washbot_planner

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<washbot_planner::PathFollowerAdapter>());
  rclcpp::shutdown();
  return 0;
}
