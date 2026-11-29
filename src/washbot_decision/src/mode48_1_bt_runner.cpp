#include <algorithm>
#include <set>
#include "mode48_data_pause.hpp"
#include <cmath>
#include <sstream>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/plugins/control/recovery_node.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "washbot_mode48_interfaces/action/follow_vehicle_side.hpp"
#include "washbot_mode48_interfaces/msg/vehicle_observation.hpp"
#include "washbot_msgs/msg/base_link_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include <fstream>
#include <iomanip>
#include <functional>
#include "washbot_msgs/msg/base_state.hpp"
#include "mode48_adjust_policy.hpp"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "washbot_mode48_interfaces/msg/corner_snapshot.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
namespace mode48 {
using Status=BT::NodeStatus;
using Spin=nav2_msgs::action::Spin;
using Drive=nav2_msgs::action::DriveOnHeading;
using Path=nav2_msgs::action::FollowPath;
using Follow=washbot_mode48_interfaces::action::FollowVehicleSide;
using Obs=washbot_mode48_interfaces::msg::VehicleObservation;
using Link=washbot_msgs::msg::BaseLinkState;
using Trigger=std_srvs::srv::Trigger;
using GetState=lifecycle_msgs::srv::GetState;
double wrap(double x) {return std::atan2(std::sin(x),std::cos(x));}
int64_t ns(const builtin_interfaces::msg::Time & t) {return int64_t(t.sec)*1000000000+t.nanosec;}

inline double monotonic() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
// RMW receive timestamps are system-clock timestamps, including when ROS time
// is simulated. Convert receipt to this host's monotonic domain, not callback time.
inline double receipt_monotonic(const rclcpp::MessageInfo &info) {
  const auto received=info.get_rmw_message_info().received_timestamp;
  if(received<=0)return 0; // Missing transport receipt is not recovery evidence.
  timespec wall{};clock_gettime(CLOCK_REALTIME,&wall);
  const int64_t now=int64_t(wall.tv_sec)*1000000000+wall.tv_nsec;
  return monotonic()-std::max<int64_t>(0,now-received)*1e-9;
}
using Snapshot=washbot_mode48_interfaces::msg::CornerSnapshot;
using CornerIntent=std::shared_ptr<const Snapshot>;
using AdjustIntent=std::shared_ptr<const Obs>;
// Opt-in, fixed-size binary diagnostics. No control decisions depend on this data.
struct TimingTrace {
  enum {ODOM=1,OBS=2,BASE=3,LINK=4,TIMER=5,BT=6,ACTION=7,SETTLE=8,
    ACTION_TICK=9,ACTION_FEEDBACK=10,ACTION_SUCCESS=11,ACTION_ABORT=12,ACTION_CANCEL=13,
    ALLOW=14,NFC=15,GATE=16,LIFECYCLE=17,START_SERVICE=18,ABORT_SERVICE=19,RESUME_SERVICE=20,GRAPH=21,READY=22,PERMISSION=23,SPIN_READY=24,DRIVE_READY=25,PATH_READY=26,FOLLOW_READY=27,EVENT=28,SAFETY=29,STATUS=30,FLUSH=31,INPUT_REFRESH=32};
  enum {ACCEPT=0,FUTURE=1,STALE=2,DUPLICATE=3,BACKWARDS=4,OTHER=5,GENERATION=6,JUMP=7};
  struct Stream {int64_t stamp=0,callback=0,accepted=0;std::array<int64_t,8> counts{};};
  struct Data {
    FILE *file=nullptr;std::array<char,262144> buffer{};std::array<Stream,22> streams{};
    rclcpp::Clock::SharedPtr clock;int64_t last_flush=0,bt_start=0,bt_duration=0;std::string last_failure;
    ~Data(){if(file)std::fclose(file);}
  };
  std::shared_ptr<Data> d=std::make_shared<Data>();
  static int64_t mono(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  void open(rclcpp::Clock::SharedPtr clock){
    d->clock=clock;const char*dir=std::getenv("MODE48_TIMING_DIR");if(!dir)return;
    d->file=std::fopen((std::string(dir)+"/runner-"+std::to_string(getpid())+".bin").c_str(),"wb");
    if(d->file)std::setvbuf(d->file,d->buffer.data(),_IOFBF,d->buffer.size());
  }
  void put(std::array<int64_t,24> r){if(d->file)std::fwrite(r.data(),sizeof(int64_t),r.size(),d->file);}
  static int64_t thread_cpu(){timespec ts{};clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts);return int64_t(ts.tv_sec)*1000000000+ts.tv_nsec;}
  void mark(int type,int id,int64_t begin=0,int64_t cpu_begin=0){
    if(!d->file){return;}auto t=mono();std::array<int64_t,24> r{};r[0]=type;r[1]=id;r[2]=t;r[3]=d->clock->now().nanoseconds();r[4]=begin;r[5]=begin?t-begin:0;r[6]=cpu_begin;r[7]=thread_cpu();put(r);
    if(id==BT){if(type==1)d->bt_start=t;else d->bt_duration=t-begin;}
  }
  struct Scope {
    TimingTrace &trace;int id;int64_t begin,cpu_begin;
    Scope(TimingTrace&t,int i):trace(t),id(i),begin(t.d->file?mono():0),cpu_begin(t.d->file?thread_cpu():0){trace.mark(1,id,0,cpu_begin);}
    ~Scope(){trace.mark(2,id,begin,cpu_begin);}
  };
  int64_t receive(int id){auto t=mono();d->streams[id].callback=t;return t;}
  void decision(int id,int decision,int64_t enter,int64_t wall,int64_t stamp,int64_t previous,
                int64_t accepted,int64_t accepted_mono,int64_t generation=0,int64_t expected=0,
                int64_t source=0,int64_t received=0,int64_t flags=0){
    if(!d->file){return;}auto&s=d->streams[id];++s.counts[decision];if(decision==ACCEPT){s.stamp=accepted;s.accepted=accepted_mono;}
    std::array<int64_t,24> r{};r[0]=3;r[1]=id;r[2]=enter;r[3]=wall;r[4]=stamp;r[5]=previous;r[6]=decision;r[7]=accepted;r[8]=s.callback;r[9]=s.accepted;
    for(int i=0;i<8;++i){r[10+i]=s.counts[i];}r[18]=generation;r[19]=expected;r[20]=source;r[21]=received;r[22]=flags;r[23]=mono();put(r);
  }
  void snapshot(const std::string&reason,const std::string&phase,const std::string&action,int64_t odom,int64_t obs,double odom_at,double obs_at){
    if(!d->file)return;
    if(reason!= "odom_delayed" && reason!="scan_delayed"){d->last_failure.clear();return;}
    if(d->last_failure==reason){return;}d->last_failure=reason;
    for(int id:{ODOM,OBS,BASE}){auto&s=d->streams[id];std::array<int64_t,24>r{};
      r[0]=4;r[1]=id;r[2]=mono();r[3]=d->clock->now().nanoseconds();r[4]=odom;r[5]=obs;r[6]=reason=="odom_delayed"?1:2;r[7]=s.stamp;r[8]=s.callback;r[9]=s.accepted;
      for(int i=0;i<8;++i){r[10+i]=s.counts[i];}r[18]=int64_t(odom_at*1e9);r[19]=int64_t(obs_at*1e9);r[20]=d->bt_start;r[21]=d->bt_duration;put(r);}
    // Low-frequency text only on a new delayed condition, after recording all counters.
    const char*dir=std::getenv("MODE48_TIMING_DIR");if(dir){std::ofstream f(std::string(dir)+"/guard-"+std::to_string(getpid())+".jsonl",std::ios::app);
      f<<"{\"wall_ns\":"<<d->clock->now().nanoseconds()<<",\"mono_ns\":"<<mono()<<",\"reason\":"<<std::quoted(reason)<<",\"phase\":"<<std::quoted(phase)<<",\"action\":"<<std::quoted(action)<<",\"context\":"<<std::quoted(std::to_string(reinterpret_cast<uintptr_t>(this)))<<"}\n";}
    std::fflush(d->file);
  }
  void flush(){if(d->file && mono()-d->last_flush>1000000000){std::fflush(d->file);d->last_flush=mono();}}
};

struct Context {
  TimingTrace timing;
  DataResumeWindow data_resume;
  std::set<std::string> data_blockers, safety_blockers;
  std::string execution_state="RUNNING", resume_phase;
  double pause_since=0, last_permit_at=0;
  bool last_permit=false, replan_adjust=false, replan_new_face=false, replan_corner=false, adjust_plan_pending=false;
  uint64_t input_fault_serial=0;
  int64_t last_good_scan_stamp=0;
  bool pre_requested=false, pre_active=false;
  Obs edge_hint;
  double edge_hint_time=0;
  SideObservation side() const {
    const bool candidate=obs.edge_candidate&&obs.endpoint_valid;
    const bool remembered=!obs.heading_valid && monotonic()-edge_hint_time<=sc::reacquire_timeout && edge_hint.endpoint_valid;
    const auto & e=candidate?obs:edge_hint;
    const double h=e.scan_pose.theta+e.surface_heading;
    return {obs.lateral,obs.surface_heading,(e.endpoint.x-x)*std::cos(h)+(e.endpoint.y-y)*std::sin(h),
      fresh()&&obs.scan_valid&&obs.synchronized&&!obs.collision,obs.lateral_valid,obs.heading_valid,
      candidate||remembered,candidate&&obs.edge_confirmed,adjust.max_step*adjust.scale};
  }
  bool needs_pre_corner() const {
    const auto d=decide_vehicle_side_intent(side(),true);
    return d.intent==SideIntent::PRE_CORNER || d.intent==SideIntent::CORNER;
  }
  bool heading_needed() const {
    return phase=="ADJUST" && !needs_pre_corner() && (execution_state!="RUNNING" ||
      detail=="ACQUIRE_FRESH_GEOMETRY" || detail=="VERIFY_ADJUST");
  }
  std::string blockers_json() const {
    std::ostringstream out;out<<"[";bool comma=false;
    for(const auto & group:{data_blockers,safety_blockers})for(const auto & value:group){
      if(comma){out<<",";}out<<std::quoted(value);comma=true;
    }
    out<<"]";return out.str();
  }
  std::function<void()> refresh_inputs;
  std::ofstream session;
  std::string action="NONE", action_status="IDLE";
  bool uncertain=false;
  SettlePolicy settle_policy;
  IncrementalAdjust adjust;
  washbot_msgs::msg::BaseState base;
  int64_t base_stamp=0, terminal_ns=0;
  double base_received=0, actual_v=0, actual_w=0, wheel_left=0, wheel_right=0;
  double face_yaw=0, step_delta=0, step_x=0, step_y=0, step_yaw=0;
  double geometry_timeout=5., max_settle_time=0;
  bool align_only=false;
  std::string last_action="NONE", last_result="IDLE", recovery_reason, verify="INVALID_GEOMETRY";
  bool base_fresh() const {
    const double age=(clock->now().nanoseconds()-base_stamp)*1e-9;
    return base_stamp>0 && monotonic()-base_received<=.25 && age>=-.02 && age<=.25 &&
      base.session_id_echo==link.session_id && base.boot_id==link.boot_id;
  }
  void terminal_record(const std::string & name,const std::string & result) {
    last_action=name;last_result=result;terminal_ns=clock->now().nanoseconds();
    event("Physical terminal",",\"terminal_action\":\""+name+"\",\"terminal_result\":\""+result+"\"");
  }

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr permit_pub;
  std::vector<std::function<bool()>> terminal_checks;
  bool terminal() {bool ok=true; for(auto & check:terminal_checks)ok=check() && ok; return ok && !uncertain;}
  void permission(bool permit) {
    TimingTrace::Scope scope(timing,TimingTrace::PERMISSION);
    const double now=monotonic();
    // PASS must renew the existing 150ms gate lease. ZERO is edge + 2Hz.
    if(permit==last_permit && now-last_permit_at<(permit?.05:.5))return;
    std_msgs::msg::Bool m;m.data=permit;
    if(permit_pub && permit_pub->is_activated()){permit_pub->publish(m);last_permit=permit;last_permit_at=now;}
  }
  void event(const std::string & name,const std::string & fields="") {TimingTrace::Scope scope(timing,TimingTrace::EVENT);
    if(session.is_open()) {
      session<<"{\"timestamp_ns\":"<<clock->now().nanoseconds()<<",\"phase\":"<<std::quoted(phase)
             <<",\"execution_state\":"<<std::quoted(execution_state)<<",\"event\":"<<std::quoted(name)<<fields
             <<std::setprecision(17)<<",\"generation\":"<<generation<<",\"observation_generation\":"<<obs.generation
             <<",\"scan_stamp_ns\":"<<ns(obs.header.stamp)<<",\"lateral\":"<<obs.lateral
             <<",\"lateral_valid\":"<<obs.lateral_valid<<",\"heading\":"<<obs.surface_heading<<",\"heading_valid\":"<<obs.heading_valid
             <<",\"odom_stamp_ns\":"<<odom_stamp<<",\"x\":"<<x<<",\"y\":"<<y<<",\"yaw\":"<<yaw
             <<",\"vx\":"<<v<<",\"wz\":"<<w<<",\"alpha\":"<<alpha<<",\"drive_distance\":"<<distance
             <<",\"actual_vx\":"<<actual_v<<",\"actual_wz\":"<<actual_w
             <<",\"wheel_left\":"<<wheel_left<<",\"wheel_right\":"<<wheel_right
             <<",\"base_stamp_ns\":"<<base_stamp<<",\"iteration\":"<<adjust.iteration
             <<",\"terminal_time_ns\":"<<terminal_ns<<",\"lateral_history\":"<<history_json()
             <<",\"step_delta\":"<<step_delta<<",\"step_scale\":"<<adjust.scale
             <<",\"overshoot_count\":"<<adjust.crossings<<",\"face_yaw\":"<<face_yaw
             <<",\"first_spin_target\":"<<first_spin<<",\"spin_back_target\":"<<-alpha<<",\"target\":"<<target<<"}\n";session.flush();
      if(!session) {abort=true; reason="session_write_failed";permission(false);}
    }
  }
  std::string history_json() const {
    std::ostringstream out;out<<std::setprecision(17)<<"[";
    for(size_t i=0;i<adjust.lateral_history.size();++i) {if(i)out<<",";out<<adjust.lateral_history[i];}
    out<<"]";return out.str();
  }
  std::string snapshot_json(const Snapshot & s) {
    std::ostringstream out;out<<std::setprecision(17)<<",\"endpoint\":["<<s.endpoint.x<<","<<s.endpoint.y
      <<"],\"heading\":"<<s.endpoint_heading<<",\"lateral\":"<<s.lateral
      <<",\"generation\":"<<s.observation_generation<<",\"edge_generation\":"<<s.edge_generation
      <<",\"scan_stamp_ns\":"<<ns(s.scan_stamp);return out.str();
  }
  Obs obs;
  Link link;
  double observation_time=0, odom_time=0, link_time=0, allow_time=0;
  double x=0,y=0,yaw=0,v=0,w=0,travel=0,total_yaw=0;
  int64_t odom_stamp=0, link_stamp=0;
  bool allow=false, estop=false, manual_required=false, manual_confirmed=false, nfc=false;
  bool started=false, active=false, initialized=false, abort=false;
  bool geometry_fault=false;
  bool branch_failed=false;
  uint64_t generation=0;
  int corners=0;
  int64_t distance_stamp=0;
  double start_x=0,start_y=0,corner_yaw_start=0,corner_signed=0,closing_since=0,closing_travel=0;
  double alpha=0,first_spin=0,distance=0,feedback=0,target=0;
  double geometry_reset_stamp=0;
  std::string phase="WAIT_VEHICLE", reason, detail="NONE", link_writer;
  rclcpp::Clock::SharedPtr clock;
  rclcpp_action::Client<Spin>::SharedPtr spin;
  rclcpp_action::Client<Drive>::SharedPtr drive;
  rclcpp_action::Client<Path>::SharedPtr path;
  rclcpp_action::Client<Follow>::SharedPtr follow;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt64>::SharedPtr generation_pub;
  nav_msgs::msg::Path corner_path;

  bool fresh() const {
    const double now=monotonic();
    return now-observation_time<=.3 && now-odom_time<=.2 && obs.synchronized && obs.scan_valid &&
      obs.generation==generation && !geometry_fault &&
      (clock->now().nanoseconds()-ns(obs.header.stamp))*1e-9<=.3;
  }
  bool safety() {
    TimingTrace::Scope scope(timing,TimingTrace::SAFETY);
    if(abort)return false;
    const double now=monotonic();
    reason.clear();data_blockers.clear();safety_blockers.clear();
    const auto wall=clock->now().nanoseconds();
    if(now-odom_time>.2 || (wall-odom_stamp)*1e-9>.2)data_blockers.insert("odom_delayed");
    if(now-observation_time>.3 || (wall-ns(obs.header.stamp))*1e-9>.3 ||
       (wall-ns(obs.header.stamp))*1e-9<-.02)data_blockers.insert("scan_delayed");
    if(!obs.synchronized || geometry_fault)data_blockers.insert("scan_odom_unsynchronized");
    if(!obs.scan_valid)data_blockers.insert("observation_invalid");
    if(heading_needed() && !obs.heading_valid)data_blockers.insert("heading_unavailable");
    if(estop)safety_blockers.insert("emergency_manual_resume");
    if(obs.collision)safety_blockers.insert("collision");
    if(now-link_time>.25)safety_blockers.insert("link_delayed");
    if(now-allow_time>.35 || !allow)safety_blockers.insert("motion_authorization_unavailable");
    if(!link.communication_ready || link.communication_rearm_required || link.motion_inhibited ||
       link.motion_inhibit_reasons || !link.transport_connected || !link.base_state_fresh ||
       !link.ultrasonic_state_fresh || !link.motion_allowed || link.fresh_twist_required ||
       link.safety_state!=0 || link.odom_availability!=1 || link.imu_availability!=1 || link.ultrasonic_availability!=1)
      safety_blockers.insert("protocol5_safety_inhibit");
    if(started && initialized && !safety_blockers.empty()) {manual_required=true;manual_confirmed=false;}
    if(manual_required && !manual_confirmed)safety_blockers.insert("manual_resume_required");
    if(!safety_blockers.empty())reason=*safety_blockers.begin();
    else if(!data_blockers.empty())reason=*data_blockers.begin();
    if(started)timing.snapshot(reason,phase,action,odom_stamp,ns(obs.header.stamp),odom_time,observation_time);
    return reason.empty();
  }
  bool stopped() const {return monotonic()-odom_time<=.2 && std::abs(v)<=.005 && std::abs(w)<=.015;}
  void reacquire() {
    ++generation;
    geometry_reset_stamp=clock->now().nanoseconds();
    std_msgs::msg::UInt64 msg; msg.data=generation; generation_pub->publish(msg);
  }
  bool lap_complete() const {
    return corners==4 && std::abs(corner_signed-2*M_PI)<=M_PI/6 && std::hypot(x-start_x,y-start_y)<=.5;
  }
};

// Each leaf represents one condition, bounded computation, wait, or ROS Action.
// It never closes a TURN/MOVE/ARC control loop.
class Leaf : public BT::StatefulActionNode {
  Context & c;
  std::string op;

  double entered=0, dwell=0;
  int confirmations=0;
  int odom_confirmations=0, link_confirmations=0;
  int64_t recovery_odom=0,recovery_link=0;
  int64_t last_stamp=0;
  bool began=false;
  SettlePolicy physical;
public:
  Leaf(const std::string & name,const BT::NodeConfiguration & config,Context & context,const std::string & operation)
    :BT::StatefulActionNode(name,config),c(context),op(operation) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<CornerIntent>("corner_intent"), BT::InputPort<AdjustIntent>("adjust_trigger"), BT::InputPort<std::string>("after", "ACTION")};}
  Status onStart() override {entered=monotonic(); dwell=0; confirmations=0; odom_confirmations=0; link_confirmations=0; recovery_odom=c.odom_stamp; recovery_link=c.link_stamp; last_stamp=ns(c.obs.header.stamp); began=false; physical=c.settle_policy; physical.reset(entered); return onRunning();}
  void onHalted() override {}
  Status onRunning() override {
    const auto result=runOriginal();
    if(op=="ComputeAdjustGeometry" || op=="VerifyLateral" || result==Status::FAILURE) {
      std::string why;
      if(result==Status::FAILURE) why=c.reason.empty()?"condition_failed":c.reason;
      c.event("Leaf result",",\"node\":\""+op+"\",\"result\":\""+
        (result==Status::SUCCESS?"SUCCESS":result==Status::FAILURE?"FAILURE":"RUNNING")+
        "\",\"failure_reason\":\""+why+"\",\"target_d\":"+std::to_string(sc::target)+",\"delta\":"+std::to_string(c.obs.lateral-sc::target)+
        ",\"fresh\":"+(c.fresh()?"true":"false")+",\"geometry_reset_stamp_ns\":"+std::to_string(c.geometry_reset_stamp));
    }
    return result;
  }
  Status runOriginal() {
    if(op=="WaitNFC") {c.phase="WAIT_NFC"; return c.nfc?Status::SUCCESS:Status::RUNNING;}
    if(op=="WaitVehicleSurface" || op=="AcquireFreshGeometry") {
      if(op=="AcquireFreshGeometry" && !began) {c.reacquire(); began=true;}
      if(op=="WaitVehicleSurface")c.phase="WAIT_VEHICLE";
      else {c.permission(false);c.detail="ACQUIRE_FRESH_GEOMETRY";c.action_status="IDLE";}
      if(c.fresh() && c.obs.lateral_valid && c.obs.heading_valid && ns(c.obs.header.stamp)>c.geometry_reset_stamp)
        return Status::SUCCESS;
      if(op=="AcquireFreshGeometry" && monotonic()-entered>c.geometry_timeout) {
        c.reason="adjust_geometry_timeout";return Status::FAILURE;
      }
      return Status::RUNNING;
    }
    if(op=="InitializeVehicleFace") {
      c.phase="INITIALIZE"; c.start_x=c.x; c.start_y=c.y; c.corners=0; c.corner_signed=0; c.initialized=true; return Status::SUCCESS;
    }
    if(op=="SafetyRecoveryGuard") {
      if(c.refresh_inputs)c.refresh_inputs();
      return c.safety()?Status::SUCCESS:Status::RUNNING;
    }
    if(op=="EnterRecovery") {
      c.adjust_plan_pending=false;
      if(c.reason=="settle_timeout" || c.reason=="adjust_convergence_failed" || c.reason=="adjust_geometry_timeout")c.manual_required=true;
      c.permission(false); c.recovery_reason=c.reason; c.phase="RECOVERY"; c.detail="WAIT_RECOVERY"; c.action_status=c.action=="NONE"?"IDLE":c.action_status; c.branch_failed=false;
      config().blackboard->set<CornerIntent>("corner_intent",{});
      config().blackboard->set<AdjustIntent>("adjust_trigger",{});
      c.event("Recovery entered",",\"reason\":"+std::string("\""+c.reason+"\""));
      c.event("Transaction invalidated");return Status::SUCCESS;
    }
    if(op=="ResumeNewFace")return c.replan_new_face?Status::SUCCESS:Status::FAILURE;
    if(op=="ValidateCornerIntent") {
      CornerIntent intent; if(!getInput("corner_intent",intent) || !intent || intent->observation_generation!=c.generation)return Status::FAILURE;
      c.phase="CORNER_PREP";return Status::SUCCESS;
    }
    if(op=="ValidateAdjustIntent") {
      AdjustIntent intent; if(!getInput("adjust_trigger",intent) || !intent || intent->generation!=c.generation)return Status::FAILURE;
      c.phase="ADJUST";if(!c.replan_adjust){c.adjust.reset();c.adjust_plan_pending=false;}c.replan_adjust=false;c.verify="INVALID_GEOMETRY";return Status::SUCCESS;
    }
    if(op=="ValidateClosing")return c.lap_complete()?Status::SUCCESS:Status::FAILURE;
    if(op=="ClosingGuard") {
      if(c.corners==4 && (monotonic()-c.closing_since>60 || c.travel-c.closing_travel>1.5)) {
        c.reason="closing_limit"; c.abort=true; return Status::FAILURE;
      }
      return Status::SUCCESS;
    }
    if(op=="WaitStopped") {
      c.permission(false);
      return c.terminal() && c.stopped()?Status::SUCCESS:Status::RUNNING;
    }
    if(op=="WaitForRecovery") {
      c.phase="RECOVERY";
      if(c.safety() && c.stopped() && c.terminal()) {
        if(ns(c.obs.header.stamp)!=last_stamp) {last_stamp=ns(c.obs.header.stamp); ++confirmations;}
        if(c.odom_stamp!=recovery_odom) {recovery_odom=c.odom_stamp; ++odom_confirmations;}
        if(c.link_stamp!=recovery_link) {recovery_link=c.link_stamp; ++link_confirmations;}
        if(confirmations>=2 && odom_confirmations>=3 && link_confirmations>=5) {c.manual_required=false; c.manual_confirmed=false; return Status::SUCCESS;}
      } else {confirmations=0; odom_confirmations=0; link_confirmations=0;}
      return Status::RUNNING;
    }
    if(op=="WaitPhysicallySettled") {
      c.permission(false);c.action_status="IDLE";
      std::string after;getInput("after",after);c.detail="SETTLING_AFTER_"+after;
      const auto result=physical.update(monotonic(),c.base_stamp,c.base_fresh() && c.terminal(),
          c.actual_v,c.actual_w,c.wheel_left,c.wheel_right,c.stopped());
      if(result==SettlePolicy::WAIT)return Status::RUNNING;
      const double elapsed=monotonic()-entered;
      c.max_settle_time=std::max(c.max_settle_time,elapsed);
      const double since_terminal=c.terminal_ns?(c.clock->now().nanoseconds()-c.terminal_ns)*1e-6:0;
      c.event("Physical settle",",\"after\":\""+after+"\",\"settled\":"+(result==SettlePolicy::SETTLED?"true":"false")+
        ",\"settle_duration_ms\":"+std::to_string(since_terminal)+",\"wait_elapsed\":"+std::to_string(elapsed)+
        ",\"max_residual_vx\":"+std::to_string(physical.max_v)+",\"max_residual_wz\":"+std::to_string(physical.max_w));
      if(result==SettlePolicy::TIMEOUT) {c.reason="settle_timeout";return Status::FAILURE;}
      return Status::SUCCESS;
    }
    if(op=="PlanPreCorner") {
      const auto plan=plan_pre_corner(c.side());
      if(!plan.valid){c.reason="pre_corner_insufficient_safe_geometry";return Status::FAILURE;}
      c.face_yaw=wrap(c.obs.scan_pose.theta+c.obs.surface_heading);
      c.alpha=plan.alpha;c.step_delta=plan.delta;c.distance=plan.distance;
      c.first_spin=wrap(c.face_yaw-c.yaw+c.alpha);c.align_only=plan.distance==0;
      c.step_x=c.x;c.step_y=c.y;c.step_yaw=c.yaw;
      if(std::abs(c.first_spin)>65*M_PI/180){c.reason="pre_corner_heading_bounds";return Status::FAILURE;}
      c.event("Pre-corner plan",",\"available_length\":"+std::to_string(c.side().ahead)+",\"longitudinal\":"+std::to_string(plan.longitudinal));
      return Status::SUCCESS;
    }
    if(op=="ComputeAdjustGeometry") {
      c.phase="ADJUST";
      if(!c.fresh() || !c.obs.lateral_valid || !c.obs.heading_valid) {c.reason="adjust_geometry_invalid";return Status::FAILURE;}
      c.adjust.observe(c.obs.lateral);
      c.align_only=IncrementalAdjust::in_band(c.obs.lateral);
      if(c.adjust.iteration>=c.adjust.max_iterations) {c.reason="adjust_convergence_failed";return Status::FAILURE;}
      ++c.adjust.iteration;c.adjust_plan_pending=true;c.detail="ADJUST_ITER_"+std::to_string(c.adjust.iteration);
      c.step_delta=c.align_only?0.:c.adjust.step(c.obs.lateral);
      c.alpha=std::atan2(c.step_delta,sc::adjust_forward);c.distance=c.align_only?0.:std::hypot(sc::adjust_forward,c.step_delta);
      // Freeze the world-parallel heading for this mini-transaction. SpinBack
      // targets this orientation from actual settled odometry, not nominal -alpha.
      c.face_yaw=wrap(c.obs.scan_pose.theta+c.obs.surface_heading);
      c.first_spin=wrap(c.face_yaw-c.yaw+c.alpha);
      c.step_x=c.x;c.step_y=c.y;c.step_yaw=c.yaw;
      if(std::abs(c.obs.lateral-sc::target)>.35 || std::abs(c.first_spin)>65*M_PI/180) {
        c.reason="adjust_geometry_bounds";return Status::FAILURE;
      }
      c.event("Adjust plan");return Status::SUCCESS;
    }
    if(op=="VerifyLateral") {
      c.detail="VERIFY_ADJUST";c.action_status="IDLE";
      if(!c.fresh() || !c.obs.lateral_valid || !c.obs.heading_valid || ns(c.obs.header.stamp)<=c.geometry_reset_stamp) {
        c.verify="INVALID_GEOMETRY";c.reason="adjust_geometry_invalid";return Status::FAILURE;
      }
      c.adjust_plan_pending=false;
      c.verify=IncrementalAdjust::in_band(c.obs.lateral)?"IN_BAND":"NEEDS_MORE_ADJUST";
      c.event("Verify adjust",",\"verify\":\""+c.verify+"\",\"odom_dx\":"+std::to_string(c.x-c.step_x)+
        ",\"odom_dy\":"+std::to_string(c.y-c.step_y)+",\"odom_dyaw\":"+std::to_string(wrap(c.yaw-c.step_yaw)));
      return Status::SUCCESS;
    }
    if(op=="ComputeCornerPath") {
      c.phase="CORNER_PREP";
      CornerIntent intent;
      if(!getInput("corner_intent",intent) || !intent || intent->observation_generation!=c.generation || c.corners>=4)return Status::FAILURE;
      const auto & snapshot=*intent;
      const double dx=snapshot.endpoint.x-c.x, dy=snapshot.endpoint.y-c.y;
      const double face_heading=snapshot.endpoint_heading;
      c.event("ComputeCornerPath",c.snapshot_json(snapshot));
      const double ahead=dx*std::cos(face_heading)+dy*std::sin(face_heading);
      const double radius=-dx*std::sin(face_heading)+dy*std::cos(face_heading);
      if(ahead<-.05 || ahead>.95 || !side_radius_safe(radius)) return Status::FAILURE;
      c.corner_path=nav_msgs::msg::Path(); c.corner_path.header.frame_id="odom"; c.corner_path.header.stamp=c.clock->now();
      auto append=[&](double x,double y,double yaw) {
        geometry_msgs::msg::PoseStamped p; p.header=c.corner_path.header;
        p.pose.position.x=x; p.pose.position.y=y; p.pose.orientation.z=std::sin(yaw/2); p.pose.orientation.w=std::cos(yaw/2);
        c.corner_path.poses.push_back(p);
      };
      const double approach=std::max(0.,ahead);
      const double ax=c.x+approach*std::cos(face_heading), ay=c.y+approach*std::sin(face_heading);
      int steps=std::max(1,int(std::ceil(approach/.025)));
      for(int i=0;i<steps;++i) append(c.x+approach*i/steps*std::cos(face_heading),c.y+approach*i/steps*std::sin(face_heading),face_heading);
      const double cx=ax-radius*std::sin(face_heading), cy=ay+radius*std::cos(face_heading);
      steps=std::max(2,int(std::ceil(M_PI*radius/2/.025)));
      for(int i=0;i<=steps;++i) {
        double angle=face_heading+M_PI*i/(2*steps);
        append(cx+radius*std::sin(angle),cy-radius*std::cos(angle),angle);
      }
      // Finish beyond the corner so both +/-5 cm heading windows have fresh
      // support on the new face when the robot stops and reacquires the scan.
      const double end_yaw=face_heading+M_PI/2;
      const double ex=cx+radius*std::sin(end_yaw), ey=cy-radius*std::cos(end_yaw);
      for(int i=1;i<=4;++i) append(ex+.025*i*std::cos(end_yaw),ey+.025*i*std::sin(end_yaw),end_yaw);
      c.event("Corner path generated",",\"poses\":"+std::to_string(c.corner_path.poses.size())+",\"radius\":"+std::to_string(radius));
      if(!c.replan_corner)c.corner_yaw_start=c.total_yaw;
      c.replan_corner=false;
      return Status::SUCCESS;
    }
    if(op=="WaitFreshPostStopScan") {
      c.phase="NEW_FACE";
      if(!began) {c.reacquire(); began=true;}
      return c.fresh() && ns(c.obs.header.stamp)>c.geometry_reset_stamp?Status::SUCCESS:Status::RUNNING;
    }
    if(op=="ConfirmNewFace") {
      if(c.fresh() && c.obs.new_face_valid && ns(c.obs.header.stamp)>c.geometry_reset_stamp && c.stopped()) {
        if(ns(c.obs.header.stamp)!=last_stamp) {last_stamp=ns(c.obs.header.stamp); ++confirmations;}
        if(confirmations>=2) {c.event("NEW_FACE confirmed"); return Status::SUCCESS;}
      } else confirmations=0;
      return monotonic()-entered>5?Status::FAILURE:Status::RUNNING;
    }
    if(op=="CommitCorner") {
      double angle=c.total_yaw-c.corner_yaw_start;
      if(c.corners>=4 || std::abs(angle-M_PI/2)>8*M_PI/180) return Status::FAILURE;
      c.event("CommitCorner",",\"corner_count\":"+std::to_string(c.corners+1));
      c.replan_new_face=false;
      ++c.corners; c.corner_signed+=angle; c.phase=c.corners==4?"CLOSING":"FOLLOW";
      if(c.corners==4) {c.closing_since=monotonic(); c.closing_travel=c.travel;}
      c.reacquire(); return Status::SUCCESS;
    }
    if(op=="Complete") {c.phase="COMPLETED"; c.event("Complete"); return Status::SUCCESS;}

    throw std::runtime_error("Unknown BT operation: "+op);
  }
};

// Native ROS Action leaves are defined here, with no shared motion ownership.
// Nav2's BtActionNode owns each goal/handle/result. Additional futures below
// retain an interrupted native request until its terminal Result is known.
// They are local to the leaf and used only for fault halts, not normal handoff.
template<class Action>
class NativeAction : public nav2_behavior_tree::BtActionNode<Action> {
  using Base=nav2_behavior_tree::BtActionNode<Action>;
  using Handle=rclcpp_action::ClientGoalHandle<Action>;
  Context & c;
  std::string op;
  bool halted=false, active_logged=false;
  std::shared_future<typename Handle::WrappedResult> terminal_future;
  std::shared_future<typename rclcpp_action::Client<Action>::CancelResponse::SharedPtr> cancel_future;
public:
  NativeAction(const std::string & n,const BT::NodeConfiguration & cfg,Context & context,
               const std::string & operation,const std::string & action)
    :Base(n,action,cfg),c(context),op(operation) {
    renew_client();
    c.terminal_checks.push_back([this]{return settle();});
  }
  static BT::PortsList providedPorts() {
    return Base::providedBasicPorts({BT::OutputPort<std::string>("exit_reason"),
      BT::OutputPort<CornerIntent>("corner_intent"),BT::OutputPort<AdjustIntent>("adjust_trigger")});
  }
  void renew_client() {
    auto options=rcl_action_client_get_default_options();
    // Feedback/status are latest state. Goal/cancel/result service queues retain
    // their event semantics and are never dropped to fabricate a terminal.
    options.feedback_topic_qos.depth=1;options.status_topic_qos.depth=1;
    this->action_client_=rclcpp_action::create_client<Action>(
      this->node_,this->action_name_,this->callback_group_,options);
  }
  void poll_action_callbacks() {
    // Humble's action waitable chooses feedback before Result. One spin_some
    // per 50ms tick can starve Result under 50Hz feedback. A shallow reader plus
    // a bounded set of ready rounds services Result without replaying a FIFO.
    const double deadline=monotonic()+.003;
    for(int round=0;round<8 && monotonic()<deadline;++round)
      this->callback_group_executor_.spin_some(std::chrono::milliseconds(1));
  }
  bool settle() {
    TimingTrace::Scope timing(c.timing,TimingTrace::SETTLE);
    if(!halted)return true;
    poll_action_callbacks();
    if(this->future_goal_handle_) {
      if(this->future_goal_handle_->wait_for(std::chrono::seconds(0))!=std::future_status::ready)return false;
      this->goal_handle_=this->future_goal_handle_->get();this->future_goal_handle_.reset();
    }
    if(this->goal_handle_) {
      int terminal_code=0;
      // Result processing removes the goal from Humble's client map. If halt
      // polls that Result first, use its matching UUID instead of requesting it
      // again from a client that correctly no longer owns a pending goal.
      if(this->goal_result_available_ && this->result_.goal_id==this->goal_handle_->get_goal_id()) {
        terminal_code=int(this->result_.code);
      } else {
        if(!terminal_future.valid())terminal_future=this->action_client_->async_get_result(this->goal_handle_);
        if(terminal_future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        auto status=this->goal_handle_->get_status();
        if(!cancel_future.valid() && (status==1 || status==2)) {
          cancel_future=this->action_client_->async_cancel_goal(this->goal_handle_);
          c.event("Action cancel requested",",\"action\":\""+this->action_name_+"\"");
        }
          return false;
        }
        terminal_code=int(terminal_future.get().code);
      }
      c.terminal_record(op,terminal_code==4?"SUCCESS":terminal_code==5?"CANCELED":"ABORTED");
      c.event("Action terminal after halt",",\"action\":\""+this->action_name_+"\",\"code\":"+std::to_string(terminal_code));
    }
    // A terminal Result (or explicit rejection), not cancel acknowledgement,
    // closes this native request. A missing Result keeps recovery blocked.
    this->feedback_.reset();this->goal_result_available_=false;
    this->goal_handle_.reset();terminal_future={};cancel_future={};
    renew_client();
    c.event("Action client epoch retired",",\"action\":\""+this->action_name_+"\"");
    halted=false;c.action="NONE";c.action_status="TERMINAL";
    return true;
  }
  void halt() override {
    if(this->status()==Status::RUNNING) {
      c.permission(false);halted=true;c.action_status="CANCELING";settle();
    }
    this->setStatus(Status::IDLE);
  }
  Status tick() override {
    if(!halted)poll_action_callbacks();
    if(halted && !settle())return Status::RUNNING;
    if(c.uncertain || c.abort)return Status::FAILURE;
    if(this->status()==Status::IDLE) {
      if constexpr(std::is_same_v<Action,Follow>) {
        if(c.pre_requested || c.resume_phase=="PRE_CORNER") {
          this->setOutput("exit_reason",std::string("PRE_CORNER"));
          c.pre_requested=false;c.resume_phase.clear();return Status::SUCCESS;
        }
        if(c.resume_phase=="ADJUST") {
          if(c.needs_pre_corner()){c.pre_requested=true;c.resume_phase="PRE_CORNER";return Status::RUNNING;}
          if(!c.fresh() || !c.obs.lateral_valid || !c.obs.heading_valid)return Status::RUNNING;
          this->setOutput("adjust_trigger",AdjustIntent(std::make_shared<const Obs>(c.obs)));
          this->setOutput("exit_reason",std::string("ADJUST"));
          c.replan_adjust=true;c.resume_phase.clear();return Status::SUCCESS;
        }
        if(c.resume_phase=="CORNER_PREP" || c.resume_phase=="CORNER_EXEC" || c.resume_phase=="NEW_FACE") {
          CornerIntent intent;
          this->config().blackboard->template get<CornerIntent>("corner_intent",intent);
          const bool new_face=c.resume_phase=="NEW_FACE";
          bool trustworthy=intent && (new_face || intent->observation_generation==c.generation);
          if(trustworthy && !new_face) {
            const double dx=intent->endpoint.x-c.x,dy=intent->endpoint.y-c.y,h=intent->endpoint_heading;
            const double ahead=dx*std::cos(h)+dy*std::sin(h),radius=-dx*std::sin(h)+dy*std::cos(h);
            trustworthy=ahead>=-.05 && ahead<=.95 && side_radius_safe(radius) && std::abs(wrap(c.yaw-h))<=8*M_PI/180;
          }
          if(trustworthy) {
            c.replan_new_face=new_face;c.replan_corner=!new_face;this->setOutput("exit_reason",std::string("CORNER"));
            c.resume_phase.clear();return Status::SUCCESS;
          }
          c.event("Corner intent requires fresh EDGE");
          this->setOutput("corner_intent",CornerIntent{});c.reacquire();
          c.resume_phase.clear();return Status::RUNNING;
        }
        c.resume_phase.clear();
      }
      if(!this->action_client_->action_server_is_ready())return Status::RUNNING;
      this->feedback_.reset();terminal_future={};cancel_future={};active_logged=false;
      if constexpr(std::is_same_v<Action,Drive>) {if(c.align_only)return Status::SUCCESS;}
      if constexpr(std::is_same_v<Action,Spin>) {
        if(op=="Nav2SpinOut" && c.align_only && std::abs(c.first_spin)<.01)return Status::SUCCESS;
        if(op=="Nav2SpinBack" && std::abs(wrap(c.face_yaw-c.yaw))<.01)return Status::SUCCESS;
      }
      if constexpr(std::is_same_v<Action,Spin>) {
        if(op=="Nav2AlignVehicleHeading") {
          c.phase="ADJUST";
          if(!c.fresh() || !c.obs.heading_valid)return Status::FAILURE;
          if(std::abs(c.obs.surface_heading)<=5*M_PI/180)return Status::SUCCESS;
        }
      }
      if constexpr(std::is_same_v<Action,Follow>) {
        if(!c.fresh() || !c.obs.lateral_valid)return Status::RUNNING;
      }
    }
    // Humble drops an unanswered goal future at its timeout. Retain it instead;
    // an uncertain executor may never be followed by a new goal.
    if(this->future_goal_handle_ && (this->node_->now()-this->time_goal_sent_).seconds()>4.) {
      c.abort=true;c.reason="goal_response_unconfirmed";halt();return Status::RUNNING;
    }
    auto result=[&]{TimingTrace::Scope timing(c.timing,TimingTrace::ACTION);return Base::tick();}();
    if(result==Status::FAILURE && !this->goal_result_available_) {
      c.terminal_record(op,"REJECTED");c.reason="native_action_rejected";
      c.action="NONE";c.action_status="REJECTED";
      c.event("Action rejected",",\"action\":\""+this->action_name_+"\"");
    }
    return result;
  }
  void on_tick() override {
    TimingTrace::Scope timing(c.timing,TimingTrace::ACTION_TICK);
    c.feedback=0;
    if constexpr(std::is_same_v<Action,Follow>) {
      c.phase=c.corners==4?"CLOSING":"FOLLOW";c.detail="FOLLOW_SIDE";
      this->goal_.speed=.025;this->goal_.generation=c.generation;
      this->goal_.closing=c.corners==4;
      this->goal_.closing_start.x=c.start_x;this->goal_.closing_start.y=c.start_y;
    } else if constexpr(std::is_same_v<Action,Spin>) {
      c.phase=c.pre_active?"PRE_CORNER":"ADJUST";c.detail="SPIN";
      this->goal_.target_yaw=op=="Nav2AlignVehicleHeading"?c.obs.surface_heading:op=="Nav2SpinOut"?c.first_spin:wrap(c.face_yaw-c.yaw);
      this->goal_.time_allowance.sec=int(std::ceil(std::abs(this->goal_.target_yaw)/.03+15));
      c.target=this->goal_.target_yaw;
    } else if constexpr(std::is_same_v<Action,Drive>) {
      c.phase=c.pre_active?"PRE_CORNER":"ADJUST";c.detail="DRIVE";
      this->goal_.target.x=c.distance;this->goal_.speed=.020;
      this->goal_.time_allowance.sec=int(std::ceil(c.distance/.020+15));c.target=c.distance;
    } else {
      c.phase="CORNER_EXEC";c.detail="FOLLOW_PATH";
      this->goal_.path=c.corner_path;this->goal_.controller_id="FollowPath";this->goal_.goal_checker_id="general_goal_checker";
    }
    c.feedback=0;c.action=this->action_name_;c.action_status="PENDING";
    c.event("Action goal sent",",\"node\":\""+op+"\""+",\"action\":\""+this->action_name_+"\"");
  }
  void on_wait_for_result(std::shared_ptr<const typename Action::Feedback> f) override {
    TimingTrace::Scope timing(c.timing,TimingTrace::ACTION_FEEDBACK);
    c.action_status="RUNNING";
    if(!active_logged) {active_logged=true;c.event("Action active",",\"action\":\""+this->action_name_+"\"");}
    if(f) {
      if constexpr(std::is_same_v<Action,Spin>)c.feedback=f->angular_distance_traveled;
      else if constexpr(std::is_same_v<Action,Drive>)c.feedback=f->distance_traveled;
      else if constexpr(std::is_same_v<Action,Path>)c.feedback=f->distance_to_goal;
    }
  }
  Status on_success() override {
    TimingTrace::Scope timing(c.timing,TimingTrace::ACTION_SUCCESS);
    c.event("Action terminal",",\"node\":\""+op+"\""+",\"action\":\""+this->action_name_+"\",\"code\":4");
    c.terminal_record(op,"SUCCESS");c.action="NONE";c.action_status="IDLE";
    if constexpr(std::is_same_v<Action,Follow>) {
      const auto & result=*this->result_.result;
      c.event("Follow exit_reason",",\"exit_reason\":"+std::to_string(result.exit_reason));
      if(result.exit_reason==Follow::Result::CORNER) {
        const auto & s=result.corner_snapshot;
        if(s.observation_generation!=c.generation || !std::isfinite(s.endpoint.x) ||
           !std::isfinite(s.endpoint.y) || !std::isfinite(s.endpoint_heading) || !std::isfinite(s.lateral))return Status::FAILURE;
        CornerIntent intent=std::make_shared<const Snapshot>(s);
        this->setOutput("corner_intent",intent);this->setOutput("exit_reason",std::string("CORNER"));
        c.phase="CORNER_PREP";c.event("CornerSnapshot captured",c.snapshot_json(s));
      } else if(result.exit_reason==Follow::Result::PRE_CORNER) {
        if(result.adjust_trigger.generation!=c.generation)return Status::FAILURE;
        this->setOutput("exit_reason",std::string("PRE_CORNER"));
        c.phase="PRE_CORNER";c.event("Pre-corner intent");
      } else if(result.exit_reason==Follow::Result::ADJUST) {
        if(result.adjust_trigger.generation!=c.generation)return Status::FAILURE;
        AdjustIntent intent=std::make_shared<const Obs>(result.adjust_trigger);
        this->setOutput("adjust_trigger",intent);this->setOutput("exit_reason",std::string("ADJUST"));
        c.phase="ADJUST";c.event("Adjust intent",",\"scan_stamp_ns\":"+std::to_string(ns(intent->header.stamp))+",\"lateral\":"+std::to_string(intent->lateral));
      } else if(result.exit_reason==Follow::Result::CLOSING) {
        c.phase="CLOSING";this->setOutput("exit_reason",std::string("CLOSING"));
      } else return Status::FAILURE;
    }
    return Status::SUCCESS;
  }
  Status on_aborted() override {
    TimingTrace::Scope timing(c.timing,TimingTrace::ACTION_ABORT);
    c.terminal_record(op,"ABORTED");c.reason="native_action_aborted";c.action="NONE";c.action_status="FAILURE";
    c.event("Action terminal",",\"node\":\""+op+"\""+",\"action\":\""+this->action_name_+"\",\"code\":6");return Status::FAILURE;
  }
  Status on_cancelled() override {
    TimingTrace::Scope timing(c.timing,TimingTrace::ACTION_CANCEL);
    c.terminal_record(op,"CANCELED");c.reason="native_action_canceled";c.action="NONE";c.action_status="CANCELED";
    c.event("Action terminal",",\"node\":\""+op+"\""+",\"action\":\""+this->action_name_+"\",\"code\":5");return Status::FAILURE;
  }
};
void registerActions(BT::BehaviorTreeFactory & factory,Context & c) {
  for(const std::string op:{"Nav2SpinOut","Nav2SpinBack","Nav2AlignVehicleHeading"})
    factory.registerBuilder<NativeAction<Spin>>(op,[&c,op](auto n,auto cfg){return std::make_unique<NativeAction<Spin>>(n,cfg,c,op,"spin");});
  factory.registerBuilder<NativeAction<Drive>>("Nav2DriveOnHeading",[&c](auto n,auto cfg){return std::make_unique<NativeAction<Drive>>(n,cfg,c,"Nav2DriveOnHeading","drive_on_heading");});
  factory.registerBuilder<NativeAction<Path>>("ExecuteCorner",[&c](auto n,auto cfg){return std::make_unique<NativeAction<Path>>(n,cfg,c,"ExecuteCorner","follow_path");});
  factory.registerBuilder<NativeAction<Follow>>("FollowVehicleSide",[&c](auto n,auto cfg){return std::make_unique<NativeAction<Follow>>(n,cfg,c,"FollowVehicleSide","follow_vehicle_side");});
}


class LapLoop : public BT::DecoratorNode {
  Context & c;
public:
  LapLoop(const std::string & n,const BT::NodeConfiguration & cfg,Context & context):BT::DecoratorNode(n,cfg),c(context) {}
  static BT::PortsList providedPorts() {return {};}
  Status tick() override {
    setStatus(Status::RUNNING);

    auto status=child_node_->executeTick();
    if(status==Status::SUCCESS) {haltChild(); return c.lap_complete()?Status::SUCCESS:Status::RUNNING;}
    return status;
  }
};

// Business-intent interruption is separate from input-health pausing.
// Stop exactly once, wait for the matching terminal and physical settle, then
// let the outer BT route to a new PRE_CORNER transaction.
class AdjustFeasibilityGuard : public BT::DecoratorNode {
  Context &c;bool stopping=false;
public:
  AdjustFeasibilityGuard(const std::string&n,const BT::NodeConfiguration&cfg,Context&v):BT::DecoratorNode(n,cfg),c(v){}
  static BT::PortsList providedPorts(){return {};}
  Status tick() override {
    if(status()==Status::IDLE)stopping=false;
    setStatus(Status::RUNNING);
    if(!stopping&&c.needs_pre_corner()){
      c.permission(false);haltChild();stopping=true;c.pre_requested=true;
      const auto d=decide_vehicle_side_intent(c.side(),true);
      c.event("Adjust preempted for edge",",\"available_length\":"+std::to_string(d.available)+",\"required_length\":"+std::to_string(d.required));
    }
    if(stopping){c.permission(false);return c.terminal()&&c.stopped()?Status::SUCCESS:Status::RUNNING;}
    return child_node_->executeTick();
  }
};

class PreCornerLoop : public BT::DecoratorNode {
  Context &c;double waiting=0;int iterations=0;int64_t fresh_after=0;
public:
  PreCornerLoop(const std::string&n,const BT::NodeConfiguration&cfg,Context&v):BT::DecoratorNode(n,cfg),c(v){}
  static BT::PortsList providedPorts(){return {BT::OutputPort<std::string>("pre_result"),BT::OutputPort<CornerIntent>("corner_intent")};}
  void halt() override {c.pre_active=false;BT::DecoratorNode::halt();}
  Status tick() override {
    if(status()==Status::IDLE){waiting=monotonic();iterations=0;fresh_after=0;c.pre_active=true;c.phase="PRE_CORNER";c.event("Pre-corner entered");}
    setStatus(Status::RUNNING);
    if(child_node_->status()!=Status::RUNNING){
      c.permission(false);c.phase="PRE_CORNER";c.detail="PRE_CORNER_REACQUIRE";
      const auto o=c.side();const auto d=decide_vehicle_side_intent(o);
      if(!c.terminal()||!c.stopped()||!o.healthy||!o.heading_valid||!o.lateral_valid||ns(c.obs.header.stamp)<=fresh_after){
        if(monotonic()-waiting>sc::reacquire_timeout){c.reason="pre_corner_reacquire_timeout";c.pre_active=false;return Status::FAILURE;}
        return Status::RUNNING;
      }
      if(d.intent==SideIntent::CORNER){
        Snapshot snap;snap.endpoint=c.obs.endpoint;snap.endpoint_heading=c.obs.scan_pose.theta+c.obs.surface_heading;
        snap.lateral=c.obs.lateral;snap.scan_stamp=c.obs.header.stamp;snap.scan_pose=c.obs.scan_pose;
        snap.observation_generation=c.generation;snap.edge_generation=c.generation;
        setOutput("corner_intent",CornerIntent(std::make_shared<const Snapshot>(snap)));
        setOutput("pre_result",std::string("CORNER"));c.pre_active=false;c.event("CornerSnapshot captured",c.snapshot_json(snap));return Status::SUCCESS;
      }
      if(!o.candidate){setOutput("pre_result",std::string("FOLLOW"));c.pre_active=false;c.event("Pre-corner candidate lost");return Status::SUCCESS;}
      if(++iterations>8){c.reason="pre_corner_correction_limit";c.pre_active=false;return Status::FAILURE;}
    }
    const auto result=child_node_->executeTick();
    if(result==Status::FAILURE){c.pre_active=false;return result;}
    if(result==Status::SUCCESS){haltChild();fresh_after=ns(c.obs.header.stamp);waiting=monotonic();}
    return Status::RUNNING;
  }
};

class AdjustLoop : public BT::DecoratorNode {
  Context & c;
public:
  AdjustLoop(const std::string & n,const BT::NodeConfiguration & cfg,Context & context):BT::DecoratorNode(n,cfg),c(context) {}
  static BT::PortsList providedPorts() {return {};}
  Status tick() override {
    setStatus(Status::RUNNING);
    auto result=child_node_->executeTick();
    if(result!=Status::SUCCESS)return result;
    haltChild();
    if(c.verify=="IN_BAND" && std::abs(c.obs.surface_heading)<=5*M_PI/180) {
      c.event("Adjust converged");return Status::SUCCESS;
    }
    if(c.adjust.iteration>=c.adjust.max_iterations) {
      c.reason="adjust_convergence_failed";c.event("Adjust convergence failed");return Status::FAILURE;
    }
    return Status::RUNNING;
  }
};

class PauseTransaction : public BT::DecoratorNode {
  Context &c;
  uint64_t observed_fault=0;
public:
  PauseTransaction(const std::string&n,const BT::NodeConfiguration&cfg,Context&context)
    :BT::DecoratorNode(n,cfg),c(context){}
  static BT::PortsList providedPorts(){return {};}
  Status tick() override {
    if(status()==Status::IDLE && c.execution_state=="RUNNING")observed_fault=c.input_fault_serial;
    setStatus(Status::RUNNING);
    if(c.refresh_inputs)c.refresh_inputs();
    const bool safe=c.safety();
    const bool fault=c.input_fault_serial!=observed_fault;
    observed_fault=c.input_fault_serial;
    if(!safe || fault) {
      if(c.execution_state=="RUNNING") {
        c.resume_phase=c.phase;c.pause_since=monotonic();c.data_resume.begin(c.pause_since,c.odom_stamp,c.last_good_scan_stamp,c.clock->now().nanoseconds());
        // A canceled mini-transaction never reached Verify; release its plan
        // reservation so data interruptions cannot exhaust convergence retries.
        // Keep measured lateral history, overshoot policy and completed work.
        if(c.phase=="ADJUST" && c.adjust_plan_pending){
          c.adjust.iteration=std::max(0,c.adjust.iteration-1);c.adjust_plan_pending=false;
        }
        c.execution_state=c.safety_blockers.empty()?"PAUSED_DATA":"PAUSED_SAFETY";
        c.permission(false);haltChild();
        c.event("Pause entered",",\"blockers\":"+c.blockers_json()+",\"pause_generation\":"+std::to_string(c.data_resume.generation)+",\"pause_enter_monotonic\":"+std::to_string(c.pause_since)+",\"last_good_odom_stamp\":"+std::to_string(c.data_resume.odom_cutoff)+",\"last_good_scan_stamp\":"+std::to_string(c.data_resume.scan_cutoff));
      } else if(!c.safety_blockers.empty() && c.execution_state!="PAUSED_SAFETY") {
        c.execution_state="PAUSED_SAFETY";
        c.event("Pause upgraded",",\"blockers\":"+c.blockers_json());
      }
      c.data_resume.reset();
    }
    if(c.execution_state!="RUNNING") {
      c.permission(false);c.detail=monotonic()-c.pause_since>=8?"PAUSED_DATA_LONG":"WAIT_HEALTHY_DATA";
      if(c.execution_state=="PAUSED_SAFETY")c.detail="MANUAL_RESUME_REQUIRED";
      if(!c.data_resume.ready(monotonic(),safe && !fault) || !c.terminal() || !c.stopped() || !c.base_fresh() ||
          std::abs(c.actual_v)>c.settle_policy.linear || std::abs(c.actual_w)>c.settle_policy.angular)return Status::RUNNING;
      c.manual_required=false;c.manual_confirmed=false;
      // Paused wall time is not business motion time for the closing limit.
      if(c.corners==4)c.closing_since+=monotonic()-c.pause_since;
      c.execution_state="RUNNING";c.detail="REPLAN";
      c.event("Data recovery replan",",\"pause_duration\":"+std::to_string(monotonic()-c.pause_since));
      // The halted subtree starts fresh. Follow's routing leaf freezes a fresh
      // Adjust intent or validates the existing immutable Corner intent.
      return Status::RUNNING;
    }
    return child_node_->executeTick();
  }
};

class Runner : public nav2_util::LifecycleNode {
  Context c;
  rclcpp::Node::SharedPtr action_node;
  // Pump safety inputs on this same thread before safety evaluation. Never add
  // this group to the outer executor: overdue timers must not bypass queued input.
  rclcpp::CallbackGroup::SharedPtr input_group;
  rclcpp::executors::SingleThreadedExecutor input_executor;
  bool refreshing_inputs=false;
  void refresh_inputs() {
    if(!input_group || refreshing_inputs)return;
    TimingTrace::Scope timing(c.timing,TimingTrace::INPUT_REFRESH);
    refreshing_inputs=true;
    struct Reset {bool &flag;~Reset(){flag=false;}} reset{refreshing_inputs};
    const double deadline=monotonic()+.005;
    // Keep validation unchanged. Collect more than one shallow ready set
    // to reach current data behind stale samples, without an unbounded drain.
    for(int round=0;round<16 && monotonic()<deadline;++round)
      input_executor.spin_some(std::chrono::milliseconds(2));
  }
  std::string logged_phase,logged_execution_state;
  std::unique_ptr<BT::BehaviorTreeFactory> factory;
  BT::Tree tree;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub,state_pub,legacy_status_pub;
  rclcpp::TimerBase::SharedPtr timer;
  std::map<std::string,rclcpp::Client<GetState>::SharedPtr> lifecycle_clients;
  std::map<std::string,std::pair<bool,double>> lifecycle_ready;
  double last_poll=0,last_status=0;
  bool ownership_ok=false;
  int ticks=0;
public:
  Runner():nav2_util::LifecycleNode("mode48_1_bt_runner", "", rclcpp::NodeOptions()) {
    declare_parameter("settle_linear_threshold",.007);declare_parameter("settle_angular_threshold",.015);
    declare_parameter("settle_wheel_threshold",.007);declare_parameter("settle_hold_time",.4);
    declare_parameter("settle_timeout",4.);declare_parameter("settle_max_sample_gap",.10);declare_parameter("adjust_max_lateral_step",sc::max_step);
    declare_parameter("adjust_max_iterations",5);declare_parameter("adjust_geometry_timeout",5.);
    declare_parameter("data_resume_odom_count",5);declare_parameter("data_resume_scan_count",3);declare_parameter("data_resume_hold_time",.2);
    declare_parameter("tree_file",std::string(""));
    declare_parameter("output_topic",std::string("/cmd_vel_real_test"));
  }
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    factory=std::make_unique<BT::BehaviorTreeFactory>();
    auto self=std::dynamic_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
    c.clock=get_clock();c.timing.open(c.clock);
    input_group=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    input_executor.add_callback_group(input_group,get_node_base_interface());
    rclcpp::SubscriptionOptions sensor_options;sensor_options.callback_group=input_group;
    c.refresh_inputs=[this]{refresh_inputs();};
    c.settle_policy.linear=get_parameter("settle_linear_threshold").as_double();
    c.settle_policy.angular=get_parameter("settle_angular_threshold").as_double();
    c.settle_policy.wheel=get_parameter("settle_wheel_threshold").as_double();
    c.settle_policy.hold=get_parameter("settle_hold_time").as_double();
    c.settle_policy.max_sample_gap=get_parameter("settle_max_sample_gap").as_double();
    c.settle_policy.timeout=get_parameter("settle_timeout").as_double();
    c.adjust.max_step=get_parameter("adjust_max_lateral_step").as_double();
    c.adjust.max_iterations=get_parameter("adjust_max_iterations").as_int();
    c.geometry_timeout=get_parameter("adjust_geometry_timeout").as_double();
    c.data_resume.required_odom=get_parameter("data_resume_odom_count").as_int();
    c.data_resume.required_scan=get_parameter("data_resume_scan_count").as_int();
    c.data_resume.hold=get_parameter("data_resume_hold_time").as_double();
    if(c.data_resume.required_odom<3 || c.data_resume.required_scan<2 || c.data_resume.hold<.1 || c.data_resume.hold>1.)return nav2_util::CallbackReturn::FAILURE;
    if(!(c.settle_policy.linear>0 && c.settle_policy.linear<=.01 && c.settle_policy.angular>0 && c.settle_policy.angular<=.02 &&
         c.settle_policy.wheel>0 && c.settle_policy.wheel<=.01 && c.settle_policy.hold>=.3 && c.settle_policy.hold<=1. &&
         c.settle_policy.max_sample_gap>=.05 && c.settle_policy.max_sample_gap<=.25 && c.settle_policy.timeout>c.settle_policy.hold && c.settle_policy.timeout<=10. &&
         c.adjust.max_step>0 && c.adjust.max_step<=.05 && c.adjust.max_iterations>=1 && c.adjust.max_iterations<=5 &&
         c.geometry_timeout>0 && c.geometry_timeout<=10.)) {
      RCLCPP_ERROR(get_logger(),"Invalid robust adjust bounds");return nav2_util::CallbackReturn::FAILURE;
    }
    subscriptions.push_back(create_subscription<washbot_msgs::msg::BaseState>("/base/state",10,[this](washbot_msgs::msg::BaseState::SharedPtr m) {
      TimingTrace::Scope scope(c.timing,TimingTrace::BASE);auto entered=c.timing.receive(TimingTrace::BASE);
      const auto stamp=ns(m->header.stamp);const auto wall=c.clock->now().nanoseconds();const double age=(wall-stamp)*1e-9;
      auto previous=c.base_stamp;
      auto record=[&](int result){c.timing.decision(TimingTrace::BASE,result,entered,wall,stamp,previous,c.base_stamp,int64_t(c.base_received*1e9));};
      if(stamp<=c.base_stamp || age<-.02 || age>.25){record(stamp==c.base_stamp?TimingTrace::DUPLICATE:stamp<c.base_stamp?TimingTrace::BACKWARDS:age<-.02?TimingTrace::FUTURE:TimingTrace::STALE);return;}
      c.base=*m;c.base_stamp=stamp;c.base_received=monotonic();
      c.actual_v=m->vx_actual_mm_s*.001;c.actual_w=m->wz_actual_mrad_s*.001;
      c.wheel_left=m->left_velocity_mm_s*.001;c.wheel_right=m->right_velocity_mm_s*.001;record(TimingTrace::ACCEPT);
    },sensor_options));
    c.permit_pub=create_publisher<std_msgs::msg::Bool>("/mode48/safety/permit",1);
    action_node=std::make_shared<rclcpp::Node>("mode48_native_actions");
    c.spin=rclcpp_action::create_client<Spin>(self,"/spin"); c.drive=rclcpp_action::create_client<Drive>(self,"/drive_on_heading");
    c.path=rclcpp_action::create_client<Path>(self,"/follow_path"); c.follow=rclcpp_action::create_client<Follow>(self,"/follow_vehicle_side");
    c.generation_pub=create_publisher<std_msgs::msg::UInt64>("/workbay_mapping/observation_generation",rclcpp::QoS(1).transient_local());
    status_pub=create_publisher<std_msgs::msg::String>("/workbay_mapping/geometry_status",10);
    legacy_status_pub=create_publisher<std_msgs::msg::String>("/workbay_mapping/geometry",10);
    state_pub=create_publisher<std_msgs::msg::String>("/workbay_mapping/state",rclcpp::QoS(1).transient_local());
    subscriptions.push_back(create_subscription<Obs>("/workbay_mapping/observation",rclcpp::QoS(1).best_effort(),[this](Obs::SharedPtr m,const rclcpp::MessageInfo & info) {
      TimingTrace::Scope scope(c.timing,TimingTrace::OBS);auto entered=c.timing.receive(TimingTrace::OBS);
      auto wall=c.clock->now().nanoseconds(),stamp=ns(m->header.stamp),previous=ns(c.obs.header.stamp);
      const double observation_age=(wall-stamp)*1e-9;
      if(observation_age<-.02 || observation_age>.3)return;
      int result=stamp==previous?TimingTrace::DUPLICATE:stamp<previous?TimingTrace::BACKWARDS:m->generation!=c.generation?TimingTrace::GENERATION:TimingTrace::ACCEPT;
      if(ns(m->header.stamp)>ns(c.obs.header.stamp) && m->generation==c.generation) {
        c.obs=*m;c.observation_time=monotonic();
        const double age=(wall-stamp)*1e-9;
        const double received=receipt_monotonic(info);
        if(m->edge_candidate && m->endpoint_valid && m->heading_valid && m->scan_valid && m->synchronized){c.edge_hint=*m;c.edge_hint_time=monotonic();}
        if(m->scan_valid && m->synchronized && age>=-.02 && age<=.3 && (!c.heading_needed() || m->heading_valid)) {
          c.last_good_scan_stamp=stamp;c.data_resume.accept_scan(stamp,received);
        } else if(c.execution_state=="RUNNING" || c.data_resume.after_pause(stamp,received,true)) {
          c.data_resume.reset();++c.input_fault_serial;
        }
        if(m->collision && c.started && c.initialized){c.manual_required=true;c.manual_confirmed=false;c.permission(false);}
      }
      const auto &rmw=info.get_rmw_message_info();
      c.timing.decision(TimingTrace::OBS,result,entered,wall,stamp,previous,ns(c.obs.header.stamp),int64_t(c.observation_time*1e9),m->generation,c.generation,rmw.source_timestamp,rmw.received_timestamp,(m->synchronized?1:0)|(m->scan_valid?2:0));
    },sensor_options));
    subscriptions.push_back(create_subscription<nav_msgs::msg::Odometry>("/odom",rclcpp::QoS(5),[this](nav_msgs::msg::Odometry::SharedPtr m,const rclcpp::MessageInfo & info) {
      TimingTrace::Scope scope(c.timing,TimingTrace::ODOM);auto entered=c.timing.receive(TimingTrace::ODOM);
      auto stamp=ns(m->header.stamp),wall=get_clock()->now().nanoseconds();double age=(wall-stamp)*1e-9;auto previous=c.odom_stamp;
      auto record=[&](int result){if(result==TimingTrace::ACCEPT)c.data_resume.accept_odom(stamp,receipt_monotonic(info));
        else if(c.execution_state!="RUNNING" && c.data_resume.after_pause(stamp,receipt_monotonic(info),false)){c.data_resume.reset();}
        const auto &rmw=info.get_rmw_message_info();c.timing.decision(TimingTrace::ODOM,result,entered,wall,stamp,previous,c.odom_stamp,int64_t(c.odom_time*1e9),0,0,rmw.source_timestamp,rmw.received_timestamp);};
      if(stamp<=c.odom_stamp || age<-.02 || age>.2 || m->header.frame_id!="odom") {record(stamp==c.odom_stamp?TimingTrace::DUPLICATE:stamp<c.odom_stamp?TimingTrace::BACKWARDS:age<-.02?TimingTrace::FUTURE:age>.2?TimingTrace::STALE:TimingTrace::OTHER);return;}
      auto p=m->pose.pose.position; auto q=m->pose.pose.orientation;
      double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
      if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw) || !std::isfinite(m->twist.twist.linear.x) || !std::isfinite(m->twist.twist.angular.z) || std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.02) {record(TimingTrace::OTHER);return;}
      if(c.odom_stamp) {
        double dt=(stamp-c.odom_stamp)*1e-9, distance=std::hypot(p.x-c.x,p.y-c.y), angle=wrap(yaw-c.yaw);
        if(distance>.03+.30*dt || std::abs(angle)>.05+.8*dt) {c.geometry_fault=true; c.abort=true; c.reason="odom_jump"; record(TimingTrace::JUMP);return;}
        c.total_yaw+=angle; c.travel+=distance;
      }
      c.x=p.x; c.y=p.y; c.yaw=yaw; c.v=m->twist.twist.linear.x; c.w=m->twist.twist.angular.z;
      c.odom_stamp=stamp; c.odom_time=monotonic();record(TimingTrace::ACCEPT);
    },sensor_options));
    subscriptions.push_back(create_subscription<std_msgs::msg::Bool>("/washbot/follow/allow_motion",10,[this](std_msgs::msg::Bool::SharedPtr m) {TimingTrace::Scope timing(c.timing,TimingTrace::ALLOW);c.allow=m->data; c.allow_time=monotonic(); if(!c.allow){c.permission(false);if(c.started && c.initialized){c.manual_required=true;c.manual_confirmed=false;}}},sensor_options));
    subscriptions.push_back(create_subscription<Link>("/base/link_state",10,[this](Link::SharedPtr m, const rclcpp::MessageInfo & info) {TimingTrace::Scope timing(c.timing,TimingTrace::LINK);
      const auto & gid=info.get_rmw_message_info().publisher_gid;
      std::string writer(reinterpret_cast<const char*>(gid.data), RMW_GID_STORAGE_SIZE);
      if(m->safety_state==5 || (m->status_flags&8)) {c.estop=true; c.manual_required=true; c.manual_confirmed=false; c.permission(false);}
      int64_t stamp=ns(m->header.stamp); double age=(get_clock()->now().nanoseconds()-stamp)*1e-9;
      if(stamp<c.link_stamp) {
        c.permission(false);
        if(age<-.02 || age>.25 || writer!=c.link_writer || c.link_stamp-stamp>20000000 || m->session_id!=c.link.session_id || m->boot_id!=c.link.boot_id || m->command_generation!=c.link.command_generation) {c.abort=true; c.reason="link_identity_or_large_backwards";}
        c.link_time=0; return;
      }
      if(stamp==c.link_stamp || age<-.02 || age>.25) return;
      c.link=*m; c.link_stamp=stamp; c.link_time=monotonic(); c.link_writer=writer;
      c.estop=m->safety_state==5 || (m->status_flags&8);
      if(!c.safety())c.permission(false);
    },sensor_options));
    subscriptions.push_back(create_subscription<std_msgs::msg::String>("/washbot/station/nfc_tag",10,[this](std_msgs::msg::String::SharedPtr m){TimingTrace::Scope timing(c.timing,TimingTrace::NFC);if(c.started && m->data=="bay_start")c.nfc=true;}));
    for(const std::string name:{"controller_server","behavior_server","bt_navigator","mode48_1_perception"})
      lifecycle_clients[name]=create_client<GetState>("/"+name+"/get_state");
    services.push_back(create_service<Trigger>("/workbay_mapping/start",[this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {TimingTrace::Scope timing(c.timing,TimingTrace::START_SERVICE);
      response->success=c.active && !c.started && ready() && c.terminal() && !c.estop && !c.manual_required;
      response->message=response->success?"START accepted; waiting NFC":"not ready or manual resume required";
      if(response->success) {
        c.session.close();c.session.clear();
        c.session.open("/tmp/mode48_1_session_"+std::to_string(get_clock()->now().nanoseconds())+".jsonl",std::ios::out|std::ios::app);
        if(!c.session) {response->success=false;response->message="session log unavailable";return;}
        c.event("START");tree.haltTree(); c.execution_state="RUNNING";c.resume_phase.clear();c.data_resume.reset();c.replan_adjust=c.replan_new_face=c.replan_corner=c.adjust_plan_pending=false;c.pre_requested=c.pre_active=false;c.edge_hint=Obs();c.edge_hint_time=0;c.started=true; c.abort=false; c.initialized=false; c.branch_failed=false; c.nfc=false; c.corners=0; c.reacquire();}
    }));
    services.push_back(create_service<Trigger>("/workbay_mapping/abort",[this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {TimingTrace::Scope timing(c.timing,TimingTrace::ABORT_SERVICE);c.abort=true; c.reason="operator_abort"; c.permission(false); response->success=true; response->message="cancel requested; await ABORTED and zero";}));
    services.push_back(create_service<Trigger>("/workbay_mapping/resume",[this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {TimingTrace::Scope timing(c.timing,TimingTrace::RESUME_SERVICE);
      c.safety();
      response->success=c.manual_required && !c.estop && c.safety_blockers==std::set<std::string>{"manual_resume_required"} && monotonic()-c.link_time<=.25 && c.stopped();
      response->message=response->success?"manual resume recorded; reacquiring":"not waiting for cleared emergency";
      if(response->success) {c.manual_confirmed=true; if(!c.started)c.manual_required=false;}
    }));
    for(const std::string name:{"ResumeNewFace","WaitPhysicallySettled","WaitNFC","WaitVehicleSurface","InitializeVehicleFace","SafetyRecoveryGuard","ClosingGuard","ValidateCornerIntent","ValidateAdjustIntent","ValidateClosing","WaitStopped","WaitForRecovery","EnterRecovery","AcquireFreshGeometry","PlanPreCorner","ComputeAdjustGeometry","VerifyLateral","ComputeCornerPath","WaitFreshPostStopScan","ConfirmNewFace","CommitCorner","Complete"})
      factory->registerBuilder<Leaf>(name,[this,name](auto n,auto cfg){return std::make_unique<Leaf>(n,cfg,c,name);});
    factory->registerBuilder<AdjustFeasibilityGuard>("AdjustFeasibilityGuard",[this](auto n,auto cfg){return std::make_unique<AdjustFeasibilityGuard>(n,cfg,c);});
    factory->registerBuilder<PreCornerLoop>("PreCorner",[this](auto n,auto cfg){return std::make_unique<PreCornerLoop>(n,cfg,c);});
    factory->registerBuilder<AdjustLoop>("IncrementalAdjust",[this](auto n,auto cfg){return std::make_unique<AdjustLoop>(n,cfg,c);});
    registerActions(*factory,c);
    factory->registerBuilder<PauseTransaction>("PauseTransaction",[this](auto n,auto cfg){return std::make_unique<PauseTransaction>(n,cfg,c);});
    factory->registerBuilder<LapLoop>("RepeatUntilLapComplete",[this](auto n,auto cfg){return std::make_unique<LapLoop>(n,cfg,c);});
    factory->registerNodeType<nav2_behavior_tree::RecoveryNode>("RecoveryNode");
    auto bb=BT::Blackboard::create();
    bb->set("node",action_node);bb->set("bt_loop_duration",std::chrono::milliseconds(50));
    bb->set("server_timeout",std::chrono::milliseconds(5000));bb->set("wait_for_service_timeout",std::chrono::milliseconds(10000));
    tree=factory->createTreeFromFile(get_parameter("tree_file").as_string(),bb);
    subscriptions.push_back(create_subscription<std_msgs::msg::String>("/mode48/safety/status",10,[this](std_msgs::msg::String::SharedPtr m){TimingTrace::Scope timing(c.timing,TimingTrace::GATE);c.event("SafetyGate",",\"reason\":\""+m->data+"\"");}));
    timer=create_wall_timer(std::chrono::milliseconds(50),std::bind(&Runner::tick,this));
    return nav2_util::CallbackReturn::SUCCESS;
  }
  bool ready() const {
    auto &diag=const_cast<TimingTrace&>(c.timing);TimingTrace::Scope scope(diag,TimingTrace::READY);
    for(const auto & entry:lifecycle_clients) {
      auto i=lifecycle_ready.find(entry.first);
      if(i==lifecycle_ready.end() || !i->second.first || monotonic()-i->second.second>2.)return false;
    }
    auto available=[&diag](const auto& client,int kind){TimingTrace::Scope scope(diag,kind);return client->action_server_is_ready();};
    return ownership_ok && available(c.spin,TimingTrace::SPIN_READY) && available(c.drive,TimingTrace::DRIVE_READY) && available(c.path,TimingTrace::PATH_READY) && available(c.follow,TimingTrace::FOLLOW_READY);
  }
  void tick() {
    TimingTrace::Scope timing(c.timing,TimingTrace::TIMER);{TimingTrace::Scope flush_scope(c.timing,TimingTrace::FLUSH);c.timing.flush();}
    if(!c.active)return;
    refresh_inputs();
    if(monotonic()-last_poll>1) {
      last_poll=monotonic();
      TimingTrace::Scope graph_scope(c.timing,TimingTrace::GRAPH);
      auto writers=get_publishers_info_by_topic(get_parameter("output_topic").as_string());
      ownership_ok=writers.size()==1 && writers.front().node_name()=="mode48_safety_gate";
      if(c.started && !ownership_ok) {c.abort=true; c.reason="command_owner_conflict";}
      for(const auto & entry:lifecycle_clients) if(entry.second->service_is_ready()) {
        auto name=entry.first;
        entry.second->async_send_request(std::make_shared<GetState::Request>(),[this,name](rclcpp::Client<GetState>::SharedFuture f){TimingTrace::Scope timing(c.timing,TimingTrace::LIFECYCLE);lifecycle_ready[name]={f.get()->current_state.id==3,monotonic()};});
      }
    }
    bool safe=c.safety();
    c.terminal(); // Poll only native pending halt results, never an ownership lease.
    if(!safe || !ready() || c.abort)c.permission(false);
    if(c.started) {
      if(c.abort) {tree.haltTree(); c.permission(false); if(c.terminal() && c.stopped()) {c.started=false; c.phase="ABORTED"; c.event("Abort",",\"reason\":\""+c.reason+"\"");}}
      else {
        try {
          Status status=[&]{TimingTrace::Scope bt_scope(c.timing,TimingTrace::BT);return tree.tickRoot();}(); ++ticks;
          if(status==Status::SUCCESS) {c.started=false; c.permission(false);}
          if(status==Status::FAILURE) {c.abort=true; c.reason="tree_failure";}
        } catch(const std::exception & e) {c.abort=true; c.reason="tree_exception"; RCLCPP_ERROR(get_logger(),"%s",e.what());}
      }
    }
    if(logged_phase!=c.phase) {logged_phase=c.phase;c.event("phase");}
    c.permission(c.started && !c.abort && safe && ready() &&
      c.execution_state=="RUNNING" && c.action!="NONE" && c.action_status!="CANCELING" && c.phase!="RECOVERY" && c.phase!="WAIT_NFC" && c.phase!="WAIT_VEHICLE" && c.phase!="CORNER_PREP" && c.phase!="NEW_FACE");
    if(logged_execution_state!=c.execution_state){logged_execution_state=c.execution_state;last_status=0;}
    if(monotonic()-last_status>(c.execution_state=="RUNNING"?.1:.5)) {
      TimingTrace::Scope scope(c.timing,TimingTrace::STATUS);
      last_status=monotonic(); std::ostringstream s;
      s<<"{\"profile\":\"mode48_1_nav2\",\"state\":\""<<c.phase<<"\",\"phase\":\""<<c.phase<<"\",\"reason\":\""<<c.reason
       <<"\",\"recovery_reason\":\""<<c.recovery_reason<<"\",\"current_action\":\""<<c.action<<"\",\"last_action\":\""<<c.last_action<<"\",\"last_result\":\""<<c.last_result<<"\",\"action\":\""<<c.action<<"\",\"action_status\":\""<<c.action_status<<"\",\"detail\":\""<<c.detail<<"\",\"feedback\":"<<c.feedback
       <<",\"execution_state\":"<<std::quoted(c.execution_state)<<",\"blocking_reasons\":"<<c.blockers_json()<<",\"pause_duration\":"<<(c.execution_state=="RUNNING"?0:monotonic()-c.pause_since)<<",\"pause_generation\":"<<c.data_resume.generation<<",\"pause_enter_monotonic\":"<<std::setprecision(17)<<c.data_resume.pause_enter<<",\"last_good_odom_stamp\":"<<c.data_resume.odom_cutoff<<",\"last_good_scan_stamp\":"<<c.data_resume.scan_cutoff<<",\"resume_odom_count\":"<<c.data_resume.odom<<",\"resume_scan_count\":"<<c.data_resume.scan
       <<",\"target\":"<<c.target<<",\"lateral_m\":"<<c.obs.lateral<<",\"lateral_valid\":"<<(c.obs.lateral_valid?"true":"false")
       <<",\"heading_valid\":"<<(c.obs.heading_valid?"true":"false")<<",\"heading_error_deg\":"<<c.obs.surface_heading*180/M_PI
       <<",\"adjust_iteration\":"<<c.adjust.iteration<<",\"step_delta\":"<<c.step_delta<<",\"overshoot_count\":"<<c.adjust.crossings<<",\"max_settle_time\":"<<c.max_settle_time<<",\"corner_count\":"<<c.corners<<",\"signed_corner_yaw\":"<<c.corner_signed<<",\"generation\":"<<c.generation
       <<",\"bt_tick_count\":"<<ticks<<",\"ready\":"<<(ready()?"true":"false")<<",\"status_stamp_ns\":"<<get_clock()->now().nanoseconds()<<"}";
      std_msgs::msg::String msg; msg.data=s.str(); status_pub->publish(msg); legacy_status_pub->publish(msg);
      msg.data=c.phase; state_pub->publish(msg);
    }
  }
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    status_pub->on_activate();legacy_status_pub->on_activate();state_pub->on_activate();c.generation_pub->on_activate(); c.permit_pub->on_activate();c.permission(false);c.active=true;createBond();return nav2_util::CallbackReturn::SUCCESS;
  }
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    c.active=false;c.started=false;tree.haltTree();c.permission(false);c.permit_pub->on_deactivate();destroyBond();
    status_pub->on_deactivate();legacy_status_pub->on_deactivate();state_pub->on_deactivate();c.generation_pub->on_deactivate();return nav2_util::CallbackReturn::SUCCESS;
  }
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override {
    // A transport failure cannot silently discard a still-live action lease.
    if(!c.terminal()) return nav2_util::CallbackReturn::FAILURE;
    timer.reset(); tree.haltTree(); tree=BT::Tree(); factory.reset();
    c.refresh_inputs={};
    if(input_group)input_executor.remove_callback_group(input_group);
    input_group.reset();
    services.clear(); subscriptions.clear(); lifecycle_clients.clear(); lifecycle_ready.clear();
    status_pub.reset(); state_pub.reset(); legacy_status_pub.reset();
    c.terminal_checks.clear();action_node.reset();c=Context(); ownership_ok=false; last_poll=0; last_status=0;
    return nav2_util::CallbackReturn::SUCCESS;
  }
};
}
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);auto runner=std::make_shared<mode48::Runner>();
  rclcpp::spin(runner->get_node_base_interface());rclcpp::shutdown();return 0;
}
