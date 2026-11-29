#include <cmath>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "washbot_msgs/msg/base_link_state.hpp"
#include "washbot_mode48_interfaces/msg/vehicle_observation.hpp"

// Independent fail-closed PASS/ZERO filter. No action or business knowledge.
class SafetyGate : public rclcpp::Node {
  using Twist=geometry_msgs::msg::Twist;
  using Link=washbot_msgs::msg::BaseLinkState;
  using Obs=washbot_mode48_interfaces::msg::VehicleObservation;
  bool allow=false,permit=false,odom_valid=false;
  double allow_at=0,permit_at=0,link_at=0,odom_at=0,obs_at=0,cmd_at=0;
  int64_t link_stamp=0,odom_stamp=0,obs_stamp=0;
  Link link;
  Obs obs;
  std::string last_reason;
  bool unsafe_active=false;
  uint64_t zero_count=0,output_count=0,summary_outputs=0;
  double summary_at=0;
  rclcpp::Publisher<Twist>::SharedPtr output;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  rclcpp::TimerBase::SharedPtr timer;
  static double now() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  static int64_t ns(const builtin_interfaces::msg::Time & t) {return int64_t(t.sec)*1000000000+t.nanosec;}
  bool fresh(const builtin_interfaces::msg::Time & t,double limit) {
    double age=(get_clock()->now().nanoseconds()-ns(t))*1e-9;return age>=-.02 && age<=limit;
  }
  void report(const std::string & reason) {
    if(reason!=last_reason) {last_reason=reason;std_msgs::msg::String m;m.data=reason;status->publish(m);}
  }
  std::ofstream diagnostic;
  void trace_output(const Twist & m,const std::string & reason) {
    diagnostic<<std::setprecision(17)<<"{\"timestamp_ns\":"<<get_clock()->now().nanoseconds()
      <<",\"vx\":"<<m.linear.x<<",\"wz\":"<<m.angular.z<<",\"permit\":"<<permit
      <<",\"reason\":"<<std::quoted(reason)<<"}\n";
  }
  void zero(const std::string & reason,bool heartbeat=false) {
    const bool edge=!unsafe_active,changed=reason!=last_reason;
    unsafe_active=true;
    // Input callbacks still evaluate every update, but only an unsafe edge emits.
    // Continued faults (including reason changes) are sustained by the 20ms timer.
    if(edge || heartbeat) {output->publish(Twist());++zero_count;++output_count;}
    report(reason);
    if(edge || changed) {
      diagnostic<<"{\"event\":\"unsafe\",\"timestamp_ns\":"<<get_clock()->now().nanoseconds()
        <<",\"reason\":"<<std::quoted(reason)<<",\"immediate_zero\":"<<(edge?"true":"false")<<"}\n";
    }
  }
  void summary() {
    const double t=now(),elapsed=t-summary_at;
    if(elapsed<1.0)return;
    diagnostic<<std::setprecision(17)<<"{\"event\":\"summary\",\"timestamp_ns\":"<<get_clock()->now().nanoseconds()
      <<",\"zero_count\":"<<zero_count<<",\"output_count\":"<<output_count
      <<",\"output_rate\":"<<(output_count-summary_outputs)/elapsed
      <<",\"current_reason\":"<<std::quoted(last_reason)<<"}\n";
    diagnostic.flush();summary_at=t;summary_outputs=output_count;
  }
  std::string unsafe() {
    const double t=now();
    if(!permit || t-permit_at>.15)return "permit_unavailable";
    if(!allow || t-allow_at>.35)return "motion_authorization_unavailable";
    if(t-link_at>.25 || !fresh(link.header.stamp,.25))return "link_delayed";
    if(!link.communication_ready || link.communication_rearm_required || link.motion_inhibited ||
       link.motion_inhibit_reasons || !link.transport_connected || !link.base_state_fresh ||
       !link.ultrasonic_state_fresh || !link.motion_allowed || link.fresh_twist_required ||
       link.safety_state!=0 || (link.status_flags&8) || link.odom_availability!=1 ||
       link.imu_availability!=1 || link.ultrasonic_availability!=1)return "base_safety";
    if(!odom_valid || t-odom_at>.2)return "odom_delayed";
    if(t-obs_at>.3 || !fresh(obs.header.stamp,.3))return "scan_delayed";
    if(!obs.scan_valid || !obs.synchronized)return "scan_invalid";
    if(obs.collision)return "collision";
    return "";
  }
  void check(bool heartbeat=false) {
    auto reason=unsafe();
    if(reason.empty() && now()-cmd_at>.2)reason="command_timeout";
    if(!reason.empty())zero(reason,heartbeat);
    else unsafe_active=false;
  }
public:
  SafetyGate():Node("mode48_safety_gate") {
    diagnostic.open("/tmp/mode48_gate_trace_"+std::to_string(get_clock()->now().nanoseconds())+".jsonl");
    output=create_publisher<Twist>(declare_parameter("output_topic",std::string("/cmd_vel_real_test")),1);
    status=create_publisher<std_msgs::msg::String>("/mode48/safety/status",rclcpp::QoS(1).transient_local());
    subscriptions.push_back(create_subscription<std_msgs::msg::Bool>("/mode48/safety/permit",1,[this](std_msgs::msg::Bool::SharedPtr m){permit=m->data;permit_at=now();check();}));
    subscriptions.push_back(create_subscription<std_msgs::msg::Bool>("/washbot/follow/allow_motion",1,[this](std_msgs::msg::Bool::SharedPtr m){allow=m->data;allow_at=now();check();}));
    subscriptions.push_back(create_subscription<Link>("/base/link_state",1,[this](Link::SharedPtr m){
      if(ns(m->header.stamp)<=link_stamp || !fresh(m->header.stamp,.25)) {link_at=0;check();return;}
      link=*m;link_stamp=ns(m->header.stamp);link_at=now();check();
    }));
    subscriptions.push_back(create_subscription<nav_msgs::msg::Odometry>("/odom",1,[this](nav_msgs::msg::Odometry::SharedPtr m){
      const auto & q=m->pose.pose.orientation;const auto & p=m->pose.pose.position;
      odom_valid=ns(m->header.stamp)>odom_stamp && fresh(m->header.stamp,.2) && m->header.frame_id=="odom" &&
        std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(q.x) && std::isfinite(q.y) &&
        std::isfinite(q.z) && std::isfinite(q.w) && std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<=.02 &&
        std::isfinite(m->twist.twist.linear.x) && std::isfinite(m->twist.twist.angular.z);
      if(odom_valid) {odom_stamp=ns(m->header.stamp);odom_at=now();}check();
    }));
    subscriptions.push_back(create_subscription<Obs>("/workbay_mapping/observation",rclcpp::QoS(1).best_effort(),[this](Obs::SharedPtr m){
      if(ns(m->header.stamp)<=obs_stamp || !fresh(m->header.stamp,.3))return;
      obs=*m;obs_stamp=ns(m->header.stamp);obs_at=now();check();
    }));
    subscriptions.push_back(create_subscription<Twist>("/mode48/nav2/cmd_vel",1,[this](Twist::SharedPtr m){
      auto reason=unsafe();
      if(!reason.empty()) {zero(reason);return;}
      if(!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z) ||
         std::abs(m->linear.x)>.0251 || std::abs(m->angular.z)>.1501 ||
         m->linear.y!=0 || m->linear.z!=0 || m->angular.x!=0 || m->angular.y!=0) {zero("command_bounds");return;}
      cmd_at=now();unsafe_active=false;output->publish(*m);++output_count;report("PASS");trace_output(*m,"PASS");
    }));
    summary_at=now();
    timer=create_wall_timer(std::chrono::milliseconds(20),[this]{check(true);summary();});zero("startup");
  }
};
int main(int argc,char ** argv) {rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<SafetyGate>());rclcpp::shutdown();}
