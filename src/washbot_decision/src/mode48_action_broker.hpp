#pragma once
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "action_msgs/msg/goal_status_array.hpp"

namespace mode48 {
inline double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline bool zero(const geometry_msgs::msg::Twist & v) {
  return v.linear.x==0 && v.linear.y==0 && v.linear.z==0 && v.angular.x==0 && v.angular.y==0 && v.angular.z==0;
}

// A single lease covers goal acceptance, execution, cancel, terminal result and
// an observed zero on the final output. No action node can skip this barrier.
class Broker {
public:
  struct Flight {
    std::string action, source;
    rclcpp_action::GoalUUID id{};
    bool accepted=false, terminal=false, revoked=false;
    rclcpp_action::ResultCode result=rclcpp_action::ResultCode::UNKNOWN;
    std::function<void()> cancel;
    double revoked_at=0., sent_at=0.;
  };
  using Ticket=std::shared_ptr<Flight>;
  explicit Broker(rclcpp_lifecycle::LifecycleNode::SharedPtr node, const std::string & output)
  : output_(output) {
    publisher_=node->create_publisher<geometry_msgs::msg::Twist>(output, 1);
    observe_zero_=node->create_subscription<geometry_msgs::msg::Twist>(output, 1,
      [this](geometry_msgs::msg::Twist::SharedPtr v) {if(zero(*v)) zero_observed_=monotonic();});
    for (const auto & source : {"behavior", "controller"}) {
      inputs_.push_back(node->create_subscription<geometry_msgs::msg::Twist>(
        "/mode48/nav2/"+std::string(source)+"_cmd", 1,
        [this, source](geometry_msgs::msg::Twist::SharedPtr v) {
          if (flight_ && flight_->accepted && !flight_->terminal && !flight_->revoked &&
              flight_->source==source && permitted_ && !conflict()) {
            const bool finite = std::isfinite(v->linear.x) && std::isfinite(v->angular.z);
            if (finite && std::abs(v->linear.x)<=.0251 && std::abs(v->angular.z)<=(flight_->action=="spin"?.1501:.1201) &&
                v->linear.y==0 && v->linear.z==0 && v->angular.x==0 && v->angular.y==0) {
              publisher_->publish(*v); last_command_=monotonic(); return;
            }
          }
          stop();
        }));
    }
    for (const std::string name : {"spin", "drive_on_heading", "follow_path", "follow_vehicle_side",
         "backup", "assisted_teleop", "navigate_to_pose", "navigate_through_poses", "follow_waypoints"}) {
      statuses_.push_back(node->create_subscription<action_msgs::msg::GoalStatusArray>(
        "/"+name+"/_action/status", rclcpp::QoS(1).transient_local().reliable(),
        [this,name](action_msgs::msg::GoalStatusArray::SharedPtr m) {
          live_[name]=*m;
          if(conflict()) {cancel(); stop();}
        }));
    }
  }
  void activate() {publisher_->on_activate(); stop();}
  void deactivate() {cancel(); stop(); publisher_->on_deactivate();}
  void permission(bool allowed) {
    permitted_=allowed;
    if(!allowed) {cancel(); stop();}
  }
  void pump() {
    if(!permitted_ || !flight_ || flight_->revoked || flight_->terminal || conflict() || monotonic()-last_command_>.2) stop();
    // A goal response that never arrives cannot open the gate or be forgotten.
    if(flight_ && !flight_->accepted && monotonic()-flight_->sent_at>5.) cancel();
  }
  void stop() {
    if(publisher_->is_activated()) publisher_->publish(geometry_msgs::msg::Twist());
  }
  void cancel() {
    if(!flight_) return;
    if(!flight_->revoked) {flight_->revoked=true; flight_->revoked_at=monotonic();}
    if(flight_->accepted && !flight_->terminal && flight_->cancel) {
      auto fn=std::move(flight_->cancel); fn();
    }
    stop();
  }
  bool drained() const {
    if(!flight_) return true;
    if(!flight_->terminal || !flight_->revoked || zero_observed_<=flight_->revoked_at || monotonic()-flight_->revoked_at<.15) return false;
    for(const auto & entry:live_) for(const auto & s:entry.second.status_list)
      if(s.status>=1 && s.status<=3) return false;
    return true;
  }
  bool conflict() const {
    for (const auto & entry : live_) for(const auto & s:entry.second.status_list) {
      if(s.status<1 || s.status>3) continue;
      // Status and goal acceptance use independent DDS channels. While awaiting
      // acceptance no command is forwarded; validate UUID once it is known.
      if(flight_ && entry.first==flight_->action && !flight_->accepted) continue;
      if(!flight_ || entry.first!=flight_->action || s.goal_info.goal_id.uuid!=flight_->id) return true;
    }
    return false;
  }
  std::string active() const {return flight_ && !flight_->terminal ? flight_->action : "NONE";}
  bool cancellation_stuck() const {
    return flight_ && flight_->revoked && !flight_->terminal && monotonic()-flight_->revoked_at>5.;
  }
  std::string status() const {
    if(!flight_)return "IDLE";
    if(!flight_->terminal)return flight_->revoked?"CANCELING":flight_->accepted?"RUNNING":"PENDING";
    if(flight_->result==rclcpp_action::ResultCode::SUCCEEDED)return "SUCCESS";
    if(flight_->result==rclcpp_action::ResultCode::CANCELED)return "CANCELED";
    return "FAILURE";
  }

  template<class Action>
  Ticket send(typename rclcpp_action::Client<Action>::SharedPtr client,
              const typename Action::Goal & goal, const std::string & name, const std::string & source,
              std::function<void(const typename Action::Feedback &)> feedback={}) {
    if(!drained() || !permitted_ || conflict() || !client->action_server_is_ready()) return {};
    auto ticket=std::make_shared<Flight>(); ticket->action=name; ticket->source=source; ticket->sent_at=monotonic();
    flight_=ticket;
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback=[this,ticket,client](typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr h) {
      if(!h) {
        ticket->terminal=true; ticket->revoked=true; ticket->revoked_at=monotonic(); stop(); return;
      }
      ticket->accepted=true; ticket->id=h->get_goal_id();
      ticket->cancel=[client,h] {client->async_cancel_goal(h);};
      if(ticket->revoked || !permitted_) cancel();
    };
    options.result_callback=[this,ticket](const typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult & r) {
      ticket->result=r.code; ticket->terminal=true;
      ticket->cancel={};  // Release the completed goal handle and its callbacks.
      ticket->revoked=true; ticket->revoked_at=monotonic(); stop();
    };
    options.feedback_callback=[ticket,feedback](auto, auto f) {if(!ticket->revoked && feedback) feedback(*f);};
    client->async_send_goal(goal,options);
    return ticket;
  }
private:
  std::string output_;
  Ticket flight_;
  bool permitted_=false;
  double zero_observed_=0., last_command_=0.;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr observe_zero_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> inputs_;
  std::vector<rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr> statuses_;
  std::map<std::string,action_msgs::msg::GoalStatusArray> live_;
};
}
