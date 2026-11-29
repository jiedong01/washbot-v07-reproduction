"""Exercise the same C++ decision/geometry policy used by both live consumers."""
import subprocess
from pathlib import Path
def test_vehicle_side_matrix(tmp_path):
    src=Path(__file__).resolve().parents[2]/'washbot_mode48_interfaces'
    subprocess.run(['python3',str(src/'generate_policy.py'),str(src/'config/vehicle_side_policy.json'),str(tmp_path/'washbot_mode48_interfaces/vehicle_side_config.hpp')],check=True)
    cpp=tmp_path/'test.cpp'
    cpp.write_text(r'''
#include <cassert>
#include "washbot_mode48_interfaces/vehicle_side_policy.hpp"
using namespace mode48;
int main(){
 SideObservation o{.20,0,2,true,true,true,false,false};
 assert(decide_vehicle_side_intent(o).intent==SideIntent::FOLLOW); // 1
 o.lateral=.14;o.candidate=true;assert(decide_vehicle_side_intent(o).intent==SideIntent::ADJUST); // 2
 o.lateral=.26;assert(decide_vehicle_side_intent(o).intent==SideIntent::ADJUST); // 3
 o.ahead=.10;assert(decide_vehicle_side_intent(o).intent==SideIntent::PRE_CORNER); // 4
 o.lateral=.17;o.heading=.10;assert(decide_vehicle_side_intent(o).intent==SideIntent::PRE_CORNER);
 assert(plan_pre_corner(o).distance==0);o.heading=0;o.confirmed=true;
 assert(decide_vehicle_side_intent(o).intent==SideIntent::CORNER); // 5
 o.lateral=.23;assert(decide_vehicle_side_intent(o).intent==SideIntent::CORNER);
 assert(side_radius_safe(o.lateral+sc::lidar_y)); // 6
 o.lateral=.13;o.confirmed=false;o.ahead=.20;auto p=plan_pre_corner(o);
 assert(p.valid&&p.distance<sc::adjust_forward&&p.delta<0);
 assert(p.longitudinal+sc::settle_margin+sc::uncertainty_margin<=o.ahead+1e-10); // 7
 assert(decide_vehicle_side_intent(o,true).intent==SideIntent::PRE_CORNER); // 8
 o.heading_valid=false;assert(decide_vehicle_side_intent(o,true).intent==SideIntent::PRE_CORNER);
 assert(!plan_pre_corner(o).valid); // 9: evidence routes reacquire, never stale motion
 o.candidate=false;o.heading_valid=true;o.lateral=.20;
 assert(decide_vehicle_side_intent(o).intent==SideIntent::FOLLOW); // 10
 o.lateral=.26;assert(decide_vehicle_side_intent(o).intent==SideIntent::ADJUST);
 for(double d:{.249,.251,.249,.251}){o.lateral=d;assert(decide_vehicle_side_intent(o).intent==SideIntent::FOLLOW);}
 o.healthy=false;o.confirmed=true;assert(decide_vehicle_side_intent(o).intent==SideIntent::WAIT_DATA);
 assert(side_radius_safe(.4015)&&!side_radius_safe(.402));
}
''')
    binary=tmp_path/'policy'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I'+str(src/'include'),'-I'+str(tmp_path),str(cpp),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
