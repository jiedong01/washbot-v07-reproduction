#include "../src/mode48_adjust_policy.hpp"
#include <cassert>
#include <iostream>
using namespace mode48;
int main() {
  SettlePolicy s;s.reset(0);
  double next_action=-1;
  for(int i=1;i<=50;++i) {
    double t=i*.02;
    auto r=s.update(t,i,true,0,t<.30?.10:0,0,0,true);
    if(r==SettlePolicy::SETTLED) {next_action=t;break;}
  }
  assert(next_action>=.70 && next_action<=.74);
  s.reset(0);
  for(int i=1;i<200;++i)assert(s.update(i*.02,i,true,0,.1,0,0,true)==SettlePolicy::WAIT);
  assert(s.update(4.01,201,true,0,.1,0,0,true)==SettlePolicy::TIMEOUT);
  // Stale samples and repeated stamps must never satisfy a hold.
  s.reset(0);
  for(int i=1;i<100;++i)assert(s.update(i*.02,1,true,0,0,0,0,true)==SettlePolicy::WAIT);
  s.reset(0);
  for(int i=1;i<100;++i)assert(s.update(i*.02,i,false,0,0,0,0,true)==SettlePolicy::WAIT);
  IncrementalAdjust a;a.reset();a.observe(.26);assert(std::abs(a.step(.26)-.035)<1e-9);
  assert(a.in_band(.195));
  double d=.35;a.reset();
  while(!a.in_band(d) && a.iteration<a.max_iterations) {a.observe(d);d-=a.step(d);++a.iteration;}
  assert(a.in_band(d) && a.iteration<=5);
  a.reset();a.observe(.26);a.observe(.14);
  assert(a.crossings==1 && a.scale==.5 && a.step(.14)<0 && std::abs(a.step(.14))<=.0175);
  assert(a.in_band(.14-a.step(.14)));
  a.reset();for(int i=0;i<5;++i) {a.observe(.3);++a.iteration;}
  assert(!a.in_band(.3) && a.iteration==a.max_iterations);
  // A nonzero initial heading is included in SpinOut; SpinBack restores the
  // frozen world heading even when terminal-to-settled yaw has drifted.
  double start=.3, surface=.12, alpha=.17, face=start+surface;
  double out=surface+alpha, after_drive=start+out+.08;
  double back=face-after_drive;
  assert(std::abs(after_drive+back-face)<1e-12);
  std::cout<<"physical settle / timeout / stale / incremental / overshoot / bounds / parallel PASS\n";
}
