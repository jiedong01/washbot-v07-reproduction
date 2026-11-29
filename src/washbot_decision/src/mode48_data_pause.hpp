#pragma once
#include <algorithm>
#include <cstdint>
namespace mode48 {
// Recovery evidence is admitted state from this pause epoch, not a replay log.
struct DataResumeWindow {
  int required_odom=5, required_scan=3, odom=0, scan=0;
  double hold=.2, healthy_since=-1, pause_enter=0;
  uint64_t generation=0;
  int64_t odom_cutoff=0, scan_cutoff=0, counted_odom=0, counted_scan=0, pause_header_stamp=0;
  void reset(){odom=scan=0;healthy_since=-1;}
  void begin(double now,int64_t last_good_odom,int64_t last_good_scan,int64_t header_now=0){
    ++generation;pause_enter=now;pause_header_stamp=header_now;odom_cutoff=counted_odom=last_good_odom;
    scan_cutoff=counted_scan=last_good_scan;reset();
  }
  bool after_pause(int64_t stamp,double received,bool is_scan) const {
    return received>pause_enter && stamp>std::max(pause_header_stamp,is_scan?scan_cutoff:odom_cutoff);
  }
  bool accept_odom(int64_t stamp,double received){
    if(!after_pause(stamp,received,false) || stamp<=counted_odom)return false;
    counted_odom=stamp;odom=std::min(odom+1,required_odom);return true;
  }
  bool accept_scan(int64_t stamp,double received){
    if(!after_pause(stamp,received,true) || stamp<=counted_scan)return false;
    counted_scan=stamp;scan=std::min(scan+1,required_scan);return true;
  }
  bool ready(double now,bool clear){
    if(!clear){reset();return false;}
    if(odom<required_odom || scan<required_scan){healthy_since=-1;return false;}
    if(healthy_since<0)healthy_since=now;
    return now-healthy_since>=hold;
  }
};
}
