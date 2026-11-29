#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "washbot_mode48_interfaces/vehicle_side_policy.hpp"

namespace mode48 {
// Pure policies shared by the live BT leaves and deterministic tests.
struct SettlePolicy {
  double linear=.007, angular=.015, wheel=.007, hold=.4, timeout=4., max_sample_gap=.10;
  double entered=0, quiet=-1, last_receipt=-1, max_v=0, max_w=0;
  int64_t stamp=0;
  enum Result {WAIT, SETTLED, TIMEOUT};
  void reset(double now) {entered=now;quiet=-1;last_receipt=-1;stamp=0;max_v=max_w=0;}
  Result update(double now,int64_t sample_stamp,bool fresh,double vx,double wz,
                double left,double right,bool odom_stopped) {
    max_v=std::max(max_v,std::abs(vx));max_w=std::max(max_w,std::abs(wz));
    if(!fresh || !odom_stopped || !std::isfinite(vx) || !std::isfinite(wz) ||
       !std::isfinite(left) || !std::isfinite(right) || std::abs(vx)>=linear ||
       std::abs(wz)>=angular || std::abs(left)>=wheel || std::abs(right)>=wheel)quiet=-1;
    else if(sample_stamp>stamp) {
      if(last_receipt<0 || now-last_receipt>max_sample_gap)quiet=-1;
      if(quiet<0)quiet=now;
      last_receipt=now;stamp=sample_stamp;
      if(now-quiet>=hold)return SETTLED;
    }
    if(now-entered>=timeout)return TIMEOUT;
    return WAIT;
  }
};
struct IncrementalAdjust {
  double max_step=sc::max_step, scale=1., previous=0;
  int max_iterations=5, iteration=0, crossings=0;
  std::vector<double> lateral_history;
  void reset() {scale=1.;previous=0;iteration=crossings=0;lateral_history.clear();}
  static bool in_band(double d) {return side_in_band(d);}
  void observe(double d) {
    if(!lateral_history.empty() && ((previous>sc::allowed_max && d<sc::allowed_min) || (previous<sc::allowed_min && d>sc::allowed_max))) {
      scale*=.5;++crossings;
    }
    previous=d;lateral_history.push_back(d);
  }
  double step(double d) const {return std::clamp(d-sc::target,-max_step*scale,max_step*scale);}
};
}
