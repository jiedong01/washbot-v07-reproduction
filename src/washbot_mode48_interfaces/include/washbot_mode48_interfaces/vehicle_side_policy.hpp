#pragma once
#include <algorithm>
#include <cmath>
#include "washbot_mode48_interfaces/vehicle_side_config.hpp"
namespace mode48 {
namespace sc=side_config;
enum class SideIntent {FOLLOW, ADJUST, PRE_CORNER, CORNER, WAIT_DATA};
struct SideObservation {
  double lateral=0,heading=0,ahead=0;
  bool healthy=false,lateral_valid=false,heading_valid=false,candidate=false,confirmed=false;
  double max_step=sc::max_step;
};
struct SideDecision {
  SideIntent intent=SideIntent::WAIT_DATA;
  double available=0,required=0,longitudinal=0,delta=0;
};
inline bool side_in_band(double d){return std::isfinite(d)&&d>=sc::allowed_min&&d<=sc::allowed_max;}
inline bool side_corner_safe(double d){return std::isfinite(d)&&d>=sc::corner_min&&d<=sc::corner_max;}
inline bool side_trigger(double d){return d<sc::trigger_low||d>sc::trigger_high;}
inline bool side_radius_safe(double r){return std::isfinite(r)&&r>=std::nextafter(sc::corner_min+sc::lidar_y,-INFINITY)&&r<=std::nextafter(sc::corner_max+sc::lidar_y,INFINITY);}
inline SideDecision decide_vehicle_side_intent(const SideObservation&o,bool adjusting=false,int trigger_count=2){
  SideDecision d;d.available=o.ahead;
  const double correction=std::abs(o.lateral-sc::target);
  d.longitudinal=side_in_band(o.lateral)?0:std::ceil(correction/std::max(o.max_step,1e-6))*sc::adjust_forward;
  d.required=d.longitudinal+sc::settle_margin+sc::uncertainty_margin;
  if(!o.healthy || (o.lateral_valid&&!std::isfinite(o.lateral)) ||
     (o.heading_valid&&!std::isfinite(o.heading)) ||
     ((o.candidate||o.confirmed)&&!std::isfinite(o.ahead)))return d;
  // Missing heading near a freshly observed endpoint requests stopped reacquisition,
  // never permission to move using a remembered heading.
  const bool near=o.candidate&&std::isfinite(o.ahead)&&o.ahead<=std::max(sc::precorner_region,d.required);
  if(!o.heading_valid||!o.lateral_valid){d.intent=near?SideIntent::PRE_CORNER:SideIntent::WAIT_DATA;return d;}
  if(o.confirmed&&side_corner_safe(o.lateral)&&std::abs(o.heading)<=sc::parallel_tolerance){d.intent=SideIntent::CORNER;return d;}
  if(o.confirmed||near){d.intent=SideIntent::PRE_CORNER;return d;}
  if((adjusting&&!side_in_band(o.lateral))||(side_trigger(o.lateral)&&trigger_count>=sc::trigger_scans))d.intent=SideIntent::ADJUST;
  else d.intent=SideIntent::FOLLOW;
  return d;
}
struct SidePlan {bool valid=false;double delta=0,longitudinal=0,alpha=0,distance=0;};
inline SidePlan plan_pre_corner(const SideObservation&o){
  SidePlan p;
  if(!o.healthy||!o.heading_valid||!o.lateral_valid||!o.candidate||!std::isfinite(o.ahead))return p;
  const double budget=std::max(0.,o.ahead-sc::settle_margin-sc::uncertainty_margin);
  p.valid=true;
  if(!side_corner_safe(o.lateral)){
    const double target=std::clamp(o.lateral,sc::allowed_min,sc::allowed_max);
    const double step=std::clamp(o.lateral-target,-sc::max_step,sc::max_step);
    p.alpha=std::atan2(step,sc::adjust_forward);
    p.longitudinal=std::min(sc::adjust_forward,budget);
    p.delta=p.longitudinal*std::tan(p.alpha);
    p.valid=p.longitudinal>.005 && std::abs(p.delta)>.0005;
  }else if(std::abs(o.heading)>sc::parallel_tolerance){
    // Alignment only: no pursuit of the preferred lateral target.
    p.longitudinal=0;
  }else if(!o.confirmed){
    p.longitudinal=std::min(sc::candidate_advance,budget);
    p.valid=p.longitudinal>=sc::candidate_advance;
  }
  p.distance=std::hypot(p.longitudinal,p.delta);return p;
}
}

