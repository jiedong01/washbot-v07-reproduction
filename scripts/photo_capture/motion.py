"""Use the existing Protocol5 keyboard interlocks without changing them."""
import dataclasses
import importlib.util
import os
from pathlib import Path
import sys
import time

WS=Path(os.environ.get('WS_DIR','/home/sunrise/ros2_ws'))
source=WS/'src/washbot_base_driver/tools/protocol41_keyboard_teleop.py'
spec=importlib.util.spec_from_file_location('photo_existing_teleop',source)
legacy=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=legacy
spec.loader.exec_module(legacy)

COMMAND_TOPICS=('/cmd_vel_real_test','/cmd_vel','/cmd_vel_nav','/cmd_vel_teleop',
                '/cmd_vel_task','/cmd_vel_selected','/cmd_vel_safe')


def conflicts(node, own=False):
    reasons=[]
    for topic in COMMAND_TOPICS:
        endpoints=node.get_publishers_info_by_topic(topic)
        allowed=1 if own and topic=='/cmd_vel_real_test' else 0
        if len(endpoints)>allowed:
            reasons.append(topic+': '+','.join(e.node_name for e in endpoints))
    for name in node.get_node_names():
        if any(t in name for t in ('mode48','controller_server','behavior_server',
                                   'vehicle_lidar_follow','vehicle_geometry_follow','bt_navigator')):
            reasons.append('controller node '+name)
    return sorted(set(reasons))


class PhotoMotion(legacy.Protocol41KeyboardTeleop):
    def __init__(self):
        self.notice='STOP'
        self.link_received=0.0
        self.last_key=0.0
        self.graph_checked=0.0
        self.owner_conflicts=[]
        super().__init__('/cmd_vel_real_test',.025,.12,
                         require_valid_odom=True,fixed_speed=True,require_protocol5=True)

    def _event(self,text): self.notice=text
    def _render(self,force=False): pass

    def _on_link_state(self,message):
        self.link_received=time.monotonic()
        super()._on_link_state(message)

    def _publish_current(self):
        now=time.monotonic()
        if now-self.graph_checked>.25:
            self.owner_conflicts=conflicts(self,own=True)
            self.graph_checked=now
        reasons=self._active_interlocks(self.control.motion)
        if now-self.link_received>.5: reasons.append('BASE_LINK_STATE stale')
        if not self._diagnostic_motion_allowed: reasons.append('motion_allowed=false')
        if self.owner_conflicts:
            reasons+=self.owner_conflicts
            self.request_stop('motion owner conflict')
        if reasons or now-self.last_key>.6:
            self._control=dataclasses.replace(self._control,motion='stop')
            if reasons: self.notice='; '.join(reasons)
        super()._publish_current()

    def key(self,key):
        if key.lower() in ('x','q') or key==' ':
            self._control=dataclasses.replace(self._control,motion='stop')
            self._publish_zero_now()
            return
        if key in ('+','=','-','_'):
            delta=1 if key in ('+','=') else -1
            self._control=dataclasses.replace(self._control,
                linear_speed=max(.01,min(.03,self.control.linear_speed+delta*.005)),
                angular_speed=max(.05,min(.15,self.control.angular_speed+delta*.02)))
            return
        if key.lower() in 'wasd':
            self.last_key=time.monotonic()
            # S asks the existing gate for reverse; Protocol5 rejects it.
            self._handle_key(key)

    def stop_confirmed(self):
        s=self._snapshot
        return bool(s and time.monotonic()-s.stamp_monotonic<.5
                    and abs(s.vx_actual_mm_s)<=5 and abs(s.wz_actual_mrad_s)<=10
                    and s.vx_applied_mm_s==0 and s.wz_applied_mrad_s==0)
