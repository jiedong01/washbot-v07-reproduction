#include <algorithm>
#include <mutex>
#include "washbot_mode48_interfaces/vehicle_side_policy.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "washbot_mode48_interfaces/action/follow_vehicle_side.hpp"
#include "washbot_mode48_interfaces/msg/vehicle_observation.hpp"

namespace washbot_nav2_behaviors {
using Action = washbot_mode48_interfaces::action::FollowVehicleSide;
using Observation = washbot_mode48_interfaces::msg::VehicleObservation;
using nav2_behaviors::Status;

class FollowVehicleSide : public nav2_behaviors::TimedBehavior<Action> {
  std::mutex mutex_;
  Observation observation_;
  rclcpp::Subscription<Observation>::SharedPtr subscription_;
  std::chrono::steady_clock::time_point received_{};
  uint64_t generation_ = 0;
  bool running_=false, closing_=false;
  geometry_msgs::msg::Point closing_start_;
  int distance_count_=0;
  int64_t last_stamp_=0;
  std::shared_ptr<Action::Result> event_;
  void capture(const Observation & o) {
    const int64_t stamp=int64_t(o.header.stamp.sec)*1000000000+o.header.stamp.nanosec;
    const double age=(clock_->now()-rclcpp::Time(o.header.stamp)).seconds();
    if(!running_ || event_ || stamp<=last_stamp_ || o.generation!=generation_ ||
       age<-.02 || age>.3 || !o.synchronized || !o.scan_valid || o.collision ||
       !o.lateral_valid || !std::isfinite(o.lateral)) return;
    last_stamp_=stamp;
    using namespace mode48;
    distance_count_=side_trigger(o.lateral)?distance_count_+1:0;
    const double h=o.scan_pose.theta+o.surface_heading;
    SideObservation side{o.lateral,o.surface_heading,
      (o.endpoint.x-o.scan_pose.x)*std::cos(h)+(o.endpoint.y-o.scan_pose.y)*std::sin(h),
      true,o.lateral_valid,o.heading_valid,!closing_&&o.edge_candidate&&o.endpoint_valid,!closing_&&o.edge_confirmed&&o.endpoint_valid};
    const auto decision=decide_vehicle_side_intent(side,false,distance_count_);
    auto result=std::make_shared<Action::Result>();
    if(decision.intent==SideIntent::ADJUST || decision.intent==SideIntent::PRE_CORNER) {
      result->exit_reason=decision.intent==SideIntent::ADJUST?Action::Result::ADJUST:Action::Result::PRE_CORNER;
      result->adjust_trigger=o;
    } else if(decision.intent==SideIntent::CORNER) {
      result->exit_reason=Action::Result::CORNER;
      auto & s=result->corner_snapshot;
      s.endpoint=o.endpoint; s.endpoint_heading=o.scan_pose.theta+o.surface_heading;
      s.lateral=o.lateral; s.scan_stamp=o.header.stamp;
      s.observation_generation=o.generation; s.edge_generation=o.generation; s.scan_pose=o.scan_pose;
    } else if(closing_ && std::hypot(o.scan_pose.x-closing_start_.x,o.scan_pose.y-closing_start_.y)<=.5) {
      result->exit_reason=Action::Result::CLOSING;
    } else return;
    event_=result;
    stopRobot(); // Freeze from this exact observation before publishing zero.
  }
  void executeEvent() {
    auto result=std::make_shared<Action::Result>();
    const auto start=clock_->now();
    if(!enabled_ || onRun(action_server_->get_current_goal())!=Status::SUCCEEDED) {
      stopRobot(); action_server_->terminate_current(result); return;
    }
    rclcpp::WallRate rate(cycle_frequency_);
    while(rclcpp::ok()) {
      if(action_server_->is_cancel_requested() || action_server_->is_preempt_requested()) {
        {std::lock_guard<std::mutex> lock(mutex_); running_=false; stopRobot();}
        result->total_elapsed_time=clock_->now()-start;
        if(action_server_->is_cancel_requested()) action_server_->terminate_all(result);
        else {action_server_->terminate_pending_goal(); action_server_->terminate_current(result);}
        return;
      }
      auto status=onCycleUpdate();
      if(status!=Status::RUNNING) {
        {std::lock_guard<std::mutex> lock(mutex_); running_=false; stopRobot(); if(event_)result=event_;}
        result->total_elapsed_time=clock_->now()-start;
        if(status==Status::SUCCEEDED)action_server_->succeeded_current(result);
        else action_server_->terminate_current(result);
        return;
      }
      rate.sleep();
    }
    std::lock_guard<std::mutex> lock(mutex_); running_=false; stopRobot();
  }
  double speed_ = 0., heading_target_ = 0.;
  rclcpp::Time next_heading_{0, 0, RCL_ROS_TIME};
public:
  void onConfigure() override {
    // Humble TimedBehavior creates a default empty Result in its nonvirtual
    // execute(). Keep its Nav2 server/collision helpers, supply the typed Result.
    action_server_=std::make_shared<ActionServer>(node_.lock(),behavior_name_,
      std::bind(&FollowVehicleSide::executeEvent,this));
    subscription_ = node_.lock()->create_subscription<Observation>(
      "/workbay_mapping/observation", rclcpp::QoS(1).best_effort(),
      [this](Observation::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(rclcpp::Time(m->header.stamp)<=rclcpp::Time(observation_.header.stamp))return;
        observation_ = *m;
        capture(observation_);
        received_ = std::chrono::steady_clock::now();
      });
  }
  Status onRun(const std::shared_ptr<const Action::Goal> goal) override {
    stopRobot();
    if (!std::isfinite(goal->speed) || goal->speed <= 0 || goal->speed > .0251) {
      return Status::FAILED;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    running_=false; event_.reset(); distance_count_=0; last_stamp_=0;
    closing_=goal->closing; closing_start_=goal->closing_start;
    speed_ = goal->speed;
    generation_ = goal->generation;
    next_heading_ = clock_->now();
    geometry_msgs::msg::PoseStamped pose;
    if (!nav2_util::getCurrentPose(pose, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      return Status::FAILED;
    }
    heading_target_ = tf2::getYaw(pose.pose.orientation);
    running_=true;
    return Status::SUCCEEDED;
  }
  Status onCycleUpdate() override {
    Observation obs;
    double receipt_age;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(event_) {stopRobot(); return Status::SUCCEEDED;}
      obs = observation_;
      receipt_age = std::chrono::duration<double>(std::chrono::steady_clock::now()-received_).count();
    }
    const double age = (clock_->now()-rclcpp::Time(obs.header.stamp)).seconds();
    if (receipt_age > .3 || age < -.02 || age > .3 || !obs.synchronized || !obs.scan_valid ||
        !obs.lateral_valid || !std::isfinite(obs.lateral) || obs.collision || obs.generation != generation_) {
      stopRobot();
      return Status::FAILED;
    }
    geometry_msgs::msg::PoseStamped pose;
    if (!nav2_util::getCurrentPose(pose, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      stopRobot(); return Status::FAILED;
    }
    const double yaw = tf2::getYaw(pose.pose.orientation);
    if (clock_->now() >= next_heading_) {
      heading_target_ = yaw;
      if (obs.heading_valid && std::isfinite(obs.surface_heading) && std::abs(obs.surface_heading) > 5*M_PI/180) {
        heading_target_ += std::clamp(obs.surface_heading, -2*M_PI/180, 2*M_PI/180);
      }
      next_heading_ = clock_->now()+rclcpp::Duration::from_seconds(2.);
    }
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = speed_;
    cmd.angular.z = std::clamp(std::atan2(std::sin(heading_target_-yaw), std::cos(heading_target_-yaw)), -.12, .12);
    // The 2 s swept footprint uses the same Nav2 collision checker as Spin/Drive.
    geometry_msgs::msg::Pose2D predicted;
    predicted.x = pose.pose.position.x; predicted.y = pose.pose.position.y; predicted.theta = yaw;
    try {
      for (int i=0; i<=20; ++i) {
        if (!collision_checker_->isCollisionFree(predicted, i==0)) {stopRobot(); return Status::FAILED;}
        predicted.x += .1*cmd.linear.x*std::cos(predicted.theta);
        predicted.y += .1*cmd.linear.x*std::sin(predicted.theta);
        predicted.theta += .1*cmd.angular.z;
      }
    } catch (const std::exception &) {stopRobot(); return Status::FAILED;}
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(event_) {stopRobot(); return Status::SUCCEEDED;}
      // A pending event cannot race a final nonzero publish.
      vel_pub_->publish(cmd);
    }
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->lateral = obs.lateral; feedback->heading = obs.surface_heading;
    action_server_->publish_feedback(feedback);
    return Status::RUNNING;
  }
  void onActionCompletion() override {stopRobot();}
  void onCleanup() override {subscription_.reset();}
};
}
PLUGINLIB_EXPORT_CLASS(washbot_nav2_behaviors::FollowVehicleSide, nav2_core::Behavior)
