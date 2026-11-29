"""Shared control lock and retained legacy compatibility helpers.

Menu 2 uses the P6 web workflow. Public P5 driver and keyboard entry points
refuse motion; the historical implementation remains available for review.
"""
from dataclasses import replace
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import time
from .model import ControlError,FailureCode
from .environment import process_sources

SOURCE='src/washbot_base_driver/tools/protocol41_keyboard_teleop.py'


def original(root):
    path=Path(root)/SOURCE
    frozen=json.loads((Path(root)/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())['files']
    if hashlib.sha256(path.read_bytes()).hexdigest()!=frozen[SOURCE]:raise ValueError('Manual safety source changed')
    spec=importlib.util.spec_from_file_location('washbot_original_keyboard',path)
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    return module


def driver(root):
    from .readiness.ros import RosAdapter
    sources=[p for p in process_sources() if any(Path(a).name=='base_driver_node' for a in p.get('argv',[])[:3])]
    if len(sources)!=1:raise ControlError(FailureCode.DEPENDENCY_MISSING,'MCU 驱动未运行或存在多个控制者')
    with RosAdapter(read_only=True,service_allowlist={('/base_driver_node/get_parameters','rcl_interfaces/srv/GetParameters')},timeout=3) as ros:
        ros.spin(.3)
        names=['cmd_topic','cmd_timeout_ms','state_timeout_ms','system_state_timeout_ms','protocol_version',
               'autonomous_mode','active_brake_on_stop','manual_ultrasonic_gate','max_vx','max_wz',
               'stopped_linear_threshold','stopped_angular_threshold','stopped_confirm_frames']
        rows=ros.parameters('/base_driver_node',names)
        fields={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value'}
        values={name:row.get(fields.get(row.get('type'),'')) for name,row in zip(names,rows)}
        if values.get('protocol_version')!='5.0' or values.get('cmd_topic')!='/cmd_vel_real_test':
            raise ControlError(FailureCode.SAFETY_NOT_READY,'底盘未配置为独立手动命令源；不修改运行参数')
        if any(not isinstance(values.get(k),int) or values[k]<=0 for k in names[1:4]):raise ValueError('Driver timeout contract unavailable')
        if (values.get('autonomous_mode') is not False or values.get('active_brake_on_stop') is not True
                or values.get('manual_ultrasonic_gate') is not True
                or not 0 < (values.get('max_vx') or 0) <= .20
                or not 0 < (values.get('max_wz') or 0) <= .40):
            raise ControlError(FailureCode.SAFETY_NOT_READY,'已有底盘的手控安全配置不兼容；不修改运行参数')
        if any(not isinstance(values.get(k),(int,float)) or values[k]<=0 for k in names[-3:]):
            raise ValueError('Driver stopped-state contract unavailable')
        if ros.node.get_publishers_info_by_topic(values['cmd_topic']):
            raise ControlError(FailureCode.SAFETY_NOT_READY,'已有运动命令控制者')
    return values,sources[0]


from contextlib import contextmanager


@contextmanager
def control_lock(name):
    folder=Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))/('washbot-'+name+'-'+str(os.getuid()))
    folder.mkdir(mode=0o700,exist_ok=True)
    if folder.is_symlink() or folder.stat().st_uid!=os.getuid() or folder.stat().st_mode&0o077:
        raise ValueError('Unsafe control lock directory')
    fd=os.open(folder/'owner',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600)
    try:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield
    except BlockingIOError as error:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'已有控制会话占用此组件') from error
    finally:os.close(fd)


def ensure_driver(supervisor, root):
    raise ControlError(FailureCode.SAFETY_NOT_READY,
                       '该入口尚未适配 P6，禁止启动或控制旧协议底盘')


def _ensure_driver(supervisor, root):
    """Only the base driver is needed. Existing instances remain externally owned."""
    from .supervisor.ownership import inspect_pid
    sources=[p for p in process_sources()
             if any(Path(a).name=='base_driver_node' for a in p.get('argv',[])[:3])]
    if len(sources)>1:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'存在多个底盘控制者')
    if sources:
        values,source=driver(root)
        supervisor.reuse('base_driver',inspect_pid(source['pid']),read_only=True)
        return values
    from .readiness.ros import RosAdapter
    with RosAdapter(read_only=True,service_allowlist=set(),timeout=3) as ros:
        ros.spin(.3)
        if ros.node.get_publishers_info_by_topic('/cmd_vel_real_test'):
            raise ControlError(FailureCode.SAFETY_NOT_READY,'已有运动命令控制者，底盘未启动')
    from ament_index_python.packages import get_package_prefix
    prefix=Path(get_package_prefix('washbot_base_driver')).resolve()
    if not prefix.is_relative_to(Path(root)/'install_v2'):
        raise ValueError('底盘未从候选安装加载')
    executable=prefix/'lib/washbot_base_driver/base_driver_node'
    configs=['base_driver_protocol5.yaml','base_driver_motion_only.yaml']
    command=[str(executable),'--ros-args']
    for name in configs:
        source=Path(root)/'src/washbot_base_driver/config'/name
        installed=prefix/'share/washbot_base_driver/config'/name
        if source.read_bytes()!=installed.read_bytes():
            raise ValueError('底盘配置与候选安装不一致')
        command+=['--params-file',str(installed)]
    # Existing Protocol5 manual speed/timeout contract. The source configuration
    # retains active braking; no fault-clear, mode command or rearm is sent here.
    for value in ('cmd_topic:=/cmd_vel_real_test','publish_tf:=false',
                  'autonomous_mode:=false','max_vx:=0.20','max_wz:=0.40',
                  'cmd_timeout_ms:=250'):
        command+=['-p',value]
    supervisor.start('base_driver',command,os.environ.copy())
    deadline=time.monotonic()+8.
    last=None
    while time.monotonic()<deadline:
        if supervisor.poll('base_driver') is not None:
            raise ControlError(FailureCode.DEPENDENCY_MISSING,'MCU 驱动启动失败；查看底盘日志')
        try:
            return driver(root)[0]
        except (ControlError,ValueError,TimeoutError) as error:
            last=error
            time.sleep(.1)
    raise ControlError(FailureCode.DEPENDENCY_MISSING,'MCU 通信接口不可用: '+str(last))


def safety_query(root,operation,arguments):
    from .model import CheckResult,CheckStatus
    if operation=='stop':
        return CheckResult('manual_stop',CheckStatus.WARN,
            'Owned keyboard receives termination and sends zero; physical stop NOT_TESTED')
    if operation!='query':
        return CheckResult('manual_'+operation,CheckStatus.FAIL,'Automatic authorization is forbidden')
    from .readiness.ros import RosAdapter
    values,source=driver(root)
    with RosAdapter(read_only=True,service_allowlist=set(),timeout=3) as ros:
        observed=ros.observe({'/base/link_state':'washbot_msgs/msg/BaseLinkState',
            '/base/system_state':'washbot_msgs/msg/SystemState'},.3)
    link=observed['/base/link_state'];system=observed['/base/system_state'];l=link['message'] or {};s=system['message'] or {}
    reasons=[]
    for metric,limit in ((link,values['state_timeout_ms']),(system,values['system_state_timeout_ms'])):
        if metric['samples']<2 or metric['age_sec'] is None or metric['age_sec']>=limit/1000:reasons.append('MCU 通信不可用')
    if not l.get('communication_ready') or l.get('communication_rearm_required') or not l.get('motion_allowed') or l.get('motion_inhibited') or l.get('upper_layer_inhibit'):
        reasons.append('MCU 禁止运动: '+str(l.get('reason','未观察到状态')))
    if s.get('fault_code')!=0 or s.get('mode')!=1 or s.get('state')!=2:reasons.append('MCU 尚未处于无故障的手动运行状态')
    if (l.get('boot_id'),l.get('session_id'))!=(s.get('boot_id'),s.get('session_id_echo')):reasons.append('底盘身份不一致')
    return CheckResult('manual_existing_admission',CheckStatus.FAIL if reasons else CheckStatus.PASS,
        '; '.join(reasons) or 'Observed existing manual permission; no authorization sent',
        {'source':source,'parameters':values,'observations':observed})


def make_keyboard(module,values):
    from std_msgs.msg import UInt8,UInt64
    from washbot_msgs.msg import SystemState
    class Keyboard(module.Protocol41KeyboardTeleop):
        def __init__(self):
            self.link=self.system=self.base=None
            self.link_time=self.system_time=self.base_time=self.key_time=0.
            self.identity=None;self.phase='INITIALIZING';self.failure=''
            self.driver_gate={};self.mode_echo={};self.gate_time=0.
            self.owner_gid=None;self.mode_sent=False;self.last_mode_send=0.
            self.rearmed=set();self.events=[];self.stopped_confirmed=False
            super().__init__(values['cmd_topic'],module.DEFAULT_LINEAR_SPEED,module.DEFAULT_ANGULAR_SPEED,
                             fixed_speed=True,require_protocol5=True,require_valid_odom=True)
            # Override the original unconditional rearm callback. This publisher is
            # used only by initialize(), with current identity and non-fault gates.
            self.mode_pub=self.create_publisher(UInt8,'/base/mode_command',10)
            self.system_sub=self.create_subscription(SystemState,'/base/system_state',self.on_system,20)
        def _on_base_state(self,msg):
            self.base=msg;self.base_time=time.monotonic()
            super()._on_base_state(msg)
        def _on_link_state(self,msg):
            identity=(msg.boot_id,msg.session_id,msg.command_generation)
            if self.identity is not None and identity!=self.identity:
                if self.phase=='READY':self.fail('底盘 boot/session/generation 变化')
                elif identity[0]!=self.identity[0] and self.identity[0]:self.fail('初始化期间 MCU 重启')
            self.identity=identity;self.link=msg;self.link_time=time.monotonic()
        def on_system(self,msg):self.system=msg;self.system_time=time.monotonic()
        def _on_diagnostics(self,array):
            super()._on_diagnostics(array)
            rows={s.name:{v.key:v.value for v in s.values} for s in array.status}
            gate=rows.get('washbot_base_driver/protocol5/communication')
            if gate is not None:
                self.driver_gate=gate
                self.mode_echo=rows.get('washbot_base_driver/protocol5/mode_camera_echo',{})
                self.gate_time=time.monotonic()
        def fail(self,reason):
            self.failure=reason;self.phase='FAILED';self.request_stop(reason)
        def _owns_command(self):
            writers=self.get_publishers_info_by_topic(values['cmd_topic'])
            if len(writers)!=1 or writers[0].node_name!=self.get_name():return False
            gid=bytes(writers[0].endpoint_gid)
            if self.owner_gid is None:self.owner_gid=gid
            return gid==self.owner_gid
        def _context_ready(self):
            now=time.monotonic();link=self.link;system=self.system;base=self.base
            return bool(link and system and base and link.boot_id and link.session_id
                and now-self.link_time<values['state_timeout_ms']/1000
                and now-self.base_time<values['state_timeout_ms']/1000
                and now-self.system_time<values['system_state_timeout_ms']/1000
                and (link.boot_id,link.session_id)==(system.boot_id,system.session_id_echo)
                and (link.boot_id,link.session_id)==(base.boot_id,base.session_id_echo)
                and link.communication_ready and link.base_state_fresh)
        def _confirmed_driver_gate(self):
            # The exact Protocol5 driver computes this gate using ACK + newer
            # SYSTEM echo + odometry + safety. BaseLinkState alone omits MODE ACK.
            gate=self.driver_gate;echo=self.mode_echo
            try:identity=tuple(int(gate[k]) for k in ('boot_id','session_id','protocol5_command_generation'))
            except (KeyError,ValueError):return False
            return bool(self.mode_sent and identity==self.identity and self.gate_time>=self.last_mode_send
                and time.monotonic()-self.gate_time<=2.0
                and gate.get('motion_allowed')=='true'
                and gate.get('fresh_twist_required')=='false'
                and gate.get('communication_rearm_required')=='false'
                and echo.get('mode_has_request')=='true' and echo.get('mode_requested')=='1'
                and echo.get('mode_actual')=='1' and echo.get('mode_echo_matches')=='true')
        def _active_interlocks(self,motion=None,require_clear=False):
            reasons=super()._active_interlocks(motion,require_clear=True)
            link=self.link;system=self.system
            if not self._context_ready():reasons.append('MCU 通信或当前会话不可用')
            if link is None or not link.motion_allowed or link.motion_inhibited or link.upper_layer_inhibit or link.communication_rearm_required or link.fresh_twist_required:
                reasons.append('MCU 禁止运动: '+(link.reason if link else '等待底盘'))
            if system is None or system.fault_code or system.mode!=1 or system.state!=2:
                reasons.append('MCU 故障或未处于手动运行状态')
            if not self._confirmed_driver_gate():reasons.append('等待当前会话 MODE ACK/回显及零速许可')
            if not self._owns_command():reasons.append('运动命令所有权冲突')
            return reasons
        def initialize(self,timeout_seconds=12.):
            deadline=time.monotonic()+timeout_seconds
            self._control=replace(self._control,motion='stop');self.key_time=0.
            while module.rclpy.ok() and time.monotonic()<deadline and not self._stop_requested:
                module.rclpy.spin_once(self,timeout_sec=.02)
                if self.system and self.system.fault_code:
                    self.fail('MCU 报告故障: '+str(self.system.fault_code));break
                if not self._context_ready():continue
                link=self.link
                # Only protocol initialization inhibits are recoverable here.
                pending=link.MOTION_INHIBIT_COMMUNICATION_REARM_REQUIRED|link.MOTION_INHIBIT_MODE_TRANSITION
                if link.motion_inhibit_reasons & ~pending:continue
                if not self._owns_command():
                    self.fail('运动命令所有权冲突');break
                now=time.monotonic()
                if not self.mode_sent:
                    if self.mode_pub.get_subscription_count()!=1:continue
                    msg=UInt8();msg.data=1;self.mode_pub.publish(msg)
                    self.mode_sent=True;self.last_mode_send=now
                    self.events.append({'event':'MODE_REQUEST','identity':self.identity})
                    continue
                # The driver owns retransmission and mode/session rebuilding.
                if self.system.mode!=1 or self.system.state!=2:continue
                if link.communication_rearm_required:
                    if link.motion_inhibit_reasons!=link.MOTION_INHIBIT_COMMUNICATION_REARM_REQUIRED:continue
                    if self.identity not in self.rearmed:
                        msg=UInt64();msg.data=link.command_generation
                        self._communication_rearm_publisher.publish(msg);self.rearmed.add(self.identity)
                        self.events.append({'event':'CONDITIONAL_REARM','identity':self.identity})
                    continue
                if not self._active_interlocks('stop',True):
                    self.phase='READY';self.key_time=0.
                    self._control=replace(self._control,motion='stop')
                    self.events.append({'event':'ZERO_AND_ACK_CONFIRMED','identity':self.identity})
                    return True
            reason=self.failure or ('MCU 初始化失败: '+(self.link.reason if self.link else '通信不可用')+'; '+'; '.join(self._active_interlocks('stop',True)))
            self.fail(reason);return False
        def wait_for_link(self,timeout_seconds=12.):
            if self.phase!='READY':return self.initialize(timeout_seconds)
            return not self._active_interlocks('stop',True)
        def _handle_key(self,key):
            if key.lower() not in ('w','s','a','d',' ','q'):return
            if self.phase!='READY' and key.lower() not in (' ','q'):return
            self.key_time=time.monotonic();super()._handle_key(key)
        def _publish_current(self):
            if self.phase=='READY':
                reasons=self._active_interlocks(self._control.motion,True)
                if reasons:self.fail('; '.join(reasons))
            if self.phase!='READY' or time.monotonic()-self.key_time>values['cmd_timeout_ms']/1000:
                self._control=replace(self._control,motion='stop')
            super()._publish_current()
        def zero_burst(self):
            # The inherited shutdown burst can drain feedback slowly. Once
            # stopping, delayed callbacks must not overwrite a normal Q/EOF
            # with a READY-phase failure; all output remains forced to zero.
            if self.phase!='FAILED':self.phase='STOPPING'
            return super().zero_burst()
        def confirm_stop(self,timeout_seconds=2.):
            self.phase='STOPPING';self._control=replace(self._control,motion='stop');self.key_time=0.
            context=self.identity;baseline=self.base.cmd_seq_echo if self.base else None
            self._publish_zero_now()
            count=0;last=None;deadline=time.monotonic()+timeout_seconds
            while module.rclpy.ok() and time.monotonic()<deadline:
                module.rclpy.spin_once(self,timeout_sec=.02)
                base=self.base
                if not self._context_ready() or context!=self.identity or base is None:count=0;continue
                if base.frame_seq==last:continue
                last=base.frame_seq
                newer=baseline is not None and 0<(base.cmd_seq_echo-baseline)%65536<32768
                stopped=(newer and base.control_mode==0
                    and abs(base.vx_actual_mm_s)<=values['stopped_linear_threshold']*1000
                    and abs(base.wz_actual_mrad_s)<=values['stopped_angular_threshold']*1000)
                count=count+1 if stopped else 0
                if count>=values['stopped_confirm_frames']:
                    self.stopped_confirmed=True
                    self.events.append({'event':'MCU_REPORTED_STOP','identity':context,'cmd_seq_echo':base.cmd_seq_echo})
                    return True
            return False
        def _print_help(self):print('W 前进  S 后退  A 左转  D 右转  Space 停止  Q 退出\n持续按键；停止重复输入即停止。MCU 的禁止状态不可绕过。')
    return Keyboard()


def open_keyboard(root):
    raise ControlError(FailureCode.SAFETY_NOT_READY,
                       '终端键盘控制尚未适配 P6；请使用菜单 2 网页手控')


def _legacy_open_keyboard(root):
    values,source=driver(root)
    module=original(root)
    from rclpy.signals import SignalHandlerOptions
    module.rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    try:return module,make_keyboard(module,values),{'driver':source,'parameters':values}
    except BaseException:
        module.rclpy.shutdown();raise


def close_keyboard(module,node):
    try:
        node.zero_burst();node._restore_terminal()
    finally:
        node.destroy_node();module.rclpy.shutdown()


def main():
    root=Path(sys.argv[1]).resolve()
    if not sys.stdin.isatty():raise ValueError('手动控制需要交互终端')
    with control_lock('manual'):
        module,node,_=open_keyboard(root)
        try:
            for signum in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
                signal.signal(signum,lambda n,f:node.request_stop(signal.Signals(n).name))
            result=node.run()
            stopped=node.confirm_stop()
            if result or node.failure or not stopped:raise ValueError(node.failure or '未确认 MCU 停车')
            return 0
        finally:close_keyboard(module,node)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,ControlError) as error:print('[失败]',error,file=sys.stderr);raise SystemExit(2)
