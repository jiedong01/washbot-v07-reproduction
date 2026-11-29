"""Production recovery window policy: accepted samples, time and reset semantics."""
from pathlib import Path
import subprocess

def test_accepted_sample_window_and_flapping(tmp_path):
    header=Path(__file__).parents[1]/'src/mode48_data_pause.hpp'
    source=tmp_path/'window.cpp';binary=tmp_path/'window'
    source.write_text('#include "'+str(header)+'"\n'+r'''
#include <cassert>
int main(){
 mode48::DataResumeWindow w;
 w.begin(100,1000,1000);
 assert(!w.ready(100,true));
 // Old RMW receipts cannot become new evidence merely by dispatching late.
 assert(!w.accept_odom(1001,99.9));assert(!w.accept_scan(1001,99.9));
 assert(!w.accept_odom(1000,100.1));assert(!w.accept_scan(999,100.1));
 assert(w.odom==0 && w.scan==0);
 int64_t stamp=1001;
 for(int i=0;i<5;++i)assert(w.accept_odom(stamp++,100.1));
 for(int i=0;i<3;++i)assert(w.accept_scan(stamp++,100.1));
 assert(!w.accept_odom(1001,100.2)); // duplicate/older than last counted
 assert(!w.ready(101,true));assert(!w.ready(101.19,true));assert(w.ready(101.21,true));
 assert(!w.ready(102,false));assert(w.odom==0 && w.scan==0);
 for(int j=0;j<10;++j){
  for(int i=0;i<5;++i)w.accept_odom(stamp++,103+j);
  for(int i=0;i<3;++i)w.accept_scan(stamp++,103+j);
  assert(!w.ready(103+j,true));assert(!w.ready(103.08+j,true));
  w.reset();assert(!w.ready(103.2+j,true));
 }
 auto epoch=w.generation;w.begin(120,stamp,stamp);
 assert(w.generation==epoch+1);
 assert(!w.accept_odom(stamp+1,119.9));assert(!w.accept_scan(stamp+1,119.9));
 ++stamp;
 for(int i=0;i<5;++i)w.accept_odom(stamp++,120.1);
 for(int i=0;i<3;++i)w.accept_scan(stamp++,120.1);
 assert(!w.ready(120.1,true));assert(w.ready(120.31,true));
 w.begin(130,stamp,stamp,stamp+100);
 assert(!w.accept_odom(stamp+1,130.1)); // fresh receipt of pre-pause network backlog
 assert(!w.accept_scan(stamp+1,130.1));
 assert(w.accept_odom(stamp+101,130.1));assert(w.accept_scan(stamp+101,130.1));
}
''')
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra',str(source),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)

def test_pause_ui_preserves_phase_and_separates_last_result():
    from washbot_decision.mode48_1_monitor import render_status
    text=render_status(dict(profile='mode48_1_nav2',phase='ADJUST',execution_state='PAUSED_DATA',blocking_reasons=['odom_delayed','scan_odom_unsynchronized'],pause_duration=8.2,last_action='Nav2SpinOut',last_result='CANCELED',resume_odom_count=3,resume_scan_count=1))
    assert 'ADJUST | PAUSED_DATA' in text and '8.2s' in text
    assert 'odom_delayed,scan_odom_unsynchronized' in text and 'last=Nav2SpinOut/CANCELED' in text
