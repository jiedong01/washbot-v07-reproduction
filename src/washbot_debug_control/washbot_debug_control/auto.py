"""Nav2/BT workflow using the original controllers and the shared SessionRunner."""
from dataclasses import asdict
import hashlib
import importlib
import json
import os
from pathlib import Path
import select
import signal
import sys
import time
from .model import CommandPlan, ControlError, FailureCode, CheckStatus
from .session.runner import SessionRunner
from .storage import atomic_json
from .supervisor.ownership import inspect_pid, Identity

STATUS='/workbay_mapping/geometry_status'
COMMAND='/cmd_vel_real_test'
ALLOW='/washbot/follow/allow_motion'


def original_module(root,name):
    module=importlib.import_module('washbot_decision.'+name)
    source=Path(root)/'src/washbot_decision/washbot_decision'/(name+'.py')
    relative=str(source.relative_to(root))
    frozen=json.loads((Path(root)/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())['files']
    if (hashlib.sha256(source.read_bytes()).hexdigest()!=frozen[relative]
            or Path(module.__file__).read_bytes()!=source.read_bytes()):
        raise ValueError('自动绕车组件与冻结源码不一致: '+name)
    return module


def make_bridge(module,parent_alive=lambda:True):
    """Reuse every original allow condition; never acknowledge rearm or set mode."""
    class ExistingPermissionBridge(module.FollowDebugMotionBridge):
        def __init__(self):
            super().__init__()
            self.destroy_publisher(self.rearm_pub);self.rearm_pub=None
            self.destroy_publisher(self.mode_pub);self.mode_pub=None
        def _maybe_rearm(self,message):
            self._rearm_state=('REARM_CONFIRMED' if self._link_fresh(time.monotonic())
                and message.communication_ready and not message.communication_rearm_required
                else 'REARM_PENDING')
        def _motion_allowed(self):
            return parent_alive() and super()._motion_allowed()
        def _tick(self):
            if self._link is not None:self._maybe_rearm(self._link)
            self._publish_allow(force=True)
    return ExistingPermissionBridge()


def bind_output(ros,supervisor,topic,node):
    endpoints=ros.node.get_publishers_info_by_topic(topic)
    if len(endpoints)!=1 or endpoints[0].node_name!=node:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'控制/状态来源不唯一: '+topic)
    matches=[]
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args=(proc/'cmdline').read_bytes().split(b'\0')
            if not args or Path(os.fsdecode(args[0])).name!=node:continue
            identity=inspect_pid(int(proc.name))
            if any(r.pgid==identity.pgid and supervisor.owns(r) for r in supervisor.records.values()):
                matches.append(identity)
        except (OSError,ControlError,ValueError):continue
    if len(matches)!=1:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'控制器不属于当前任务: '+node)
    return {'topic':topic,'node':node,'gid':bytes(endpoints[0].endpoint_gid).hex(),
            'identity':asdict(matches[0])}


def verify_output(ros,proof):
    expected=Identity(**proof['identity'])
    rows=ros.node.get_publishers_info_by_topic(proof['topic'])
    if (inspect_pid(expected.pid)!=expected or len(rows)!=1
            or rows[0].node_name!=proof['node'] or bytes(rows[0].endpoint_gid).hex()!=proof['gid']):
        raise ControlError(FailureCode.SAFETY_NOT_READY,'任务控制器/状态来源发生变化')


def task_status(data,request_stamp,generation,now_ns):
    """Correlate a fresh response with this exclusively owned runner's START."""
    if (data.get('profile')!='mode48_1_nav2' or not isinstance(data.get('generation'),int)
            or data['generation']<=generation or data.get('status_stamp_ns',0)<request_stamp
            or not -.02<=(now_ns-data.get('status_stamp_ns',0))/1e9<=1.):
        return False
    return True


def start_stack(supervisor,registry,ros,folder):
    from ament_index_python.packages import get_package_prefix
    from .environment import robot_state_command
    root=registry.root
    share=Path(get_package_prefix('washbot_bringup'))/'share/washbot_bringup'
    if not share.resolve().is_relative_to(root/'install_v2'):raise ValueError('自动绕车未从候选安装加载')
    for name in ('washbot_workbay_mapping.launch.py','washbot_mapping.launch.py','washbot_navigation.launch.py'):
        if (share/'launch'/name).read_bytes()!=(root/'src/washbot_bringup/launch'/name).read_bytes():
            raise ValueError('自动绕车启动文件与候选安装不一致')
    nodes=[name for name,_ in ros.node.get_node_names_and_namespaces()]
    forbidden={'mode48_1_bt_runner','mode48_1_perception','mode48_safety_gate','controller_server',
               'behavior_server','bt_navigator','vehicle_geometry_follow','vehicle_lidar_follow_node',
               'follow_debug_motion_bridge','protocol5_mapping_task_coordinator'}
    if forbidden.intersection(nodes) or ros.node.get_publishers_info_by_topic(COMMAND):
        raise ControlError(FailureCode.SAFETY_NOT_READY,'已有自动任务或运动命令控制者；不接管外部进程')
    def missing(topic,node):
        rows=ros.node.get_publishers_info_by_topic(topic)
        if len(rows)>1 or any(r.node_name!=node for r in rows):
            raise ValueError('数据来源不唯一或不兼容: '+topic)
        return not rows
    lidar=missing('/scan','scan_fov_stitch')
    ekf=missing('/odom','ekf_filter_node');slam=missing('/map','slam_toolbox')
    if nodes.count('robot_state_publisher')>1:raise ValueError('TF 发布者重复')
    if 'robot_state_publisher' not in nodes:
        argv,_=robot_state_command(root,folder)
        supervisor.start('robot_description',argv,os.environ.copy())
    serial=os.environ.get('C1_SERIAL_PORT','/dev/ttyUSB0')
    if lidar and not Path(serial).exists():
        raise ControlError(FailureCode.DEPENDENCY_MISSING,'雷达未连接')
    argv=['ros2','launch','washbot_bringup','washbot_workbay_mapping.launch.py',
        'protocol_profile:=5.0','require_protocol5_inertial:=true','use_sim_time:=false',
        'start_lidar:='+str(lidar).lower(),'start_robot_state_publisher:=false',
        'start_ekf:='+str(ekf).lower(),'start_slam:='+str(slam).lower(),
        'start_nav2:=true','autostart_nav2:=true','plan_only:=false',
        'allow_autonomous_motion:=false','start_semantic:=false','start_nfc_sim:=false',
        'follow_cmd_vel_topic:='+COMMAND,'follow_motion_allow_topic:='+ALLOW,
        'follow_controller_profile:=mode48_1_nav2','max_mapping_linear_speed:=0.025',
        'max_mapping_angular_speed:=0.12','rviz:=false','serial_port:='+serial]
    supervisor.start('auto_stack',argv,os.environ.copy(),shutdown_timeout=10.)
    return argv


def run_auto(store,registry,*,choose=input):
    if not sys.stdin.isatty():
        raise ControlError(FailureCode.SAFETY_NOT_READY,'自动绕车需要现场交互终端；未启动组件')
    from .manual import control_lock,ensure_driver,safety_query
    from .safety.client import SafetyClient
    from .readiness.ros import RosAdapter
    from .session.signals import shield_cleanup
    plan=CommandPlan('auto','auto','automatic_task','native_v2',True,(),runtime_supported=True)
    session=store.create(plan,registry.resolve('auto'),registry.root,{'controller':'Nav2/BT','real_motion_accepted':False})
    folder=store.directory/session.session_id
    evidence={'controller':'Nav2/BT','real_motion_accepted':False,'automatic_rearm':False}
    def workload(supervisor):
        monitor=original_module(registry.root,'mode48_1_monitor')
        original_module(registry.root,'follow_debug_motion_bridge')
        allowed={(name,'std_srvs/srv/Trigger') for name in ('/workbay_mapping/start','/workbay_mapping/abort')}
        allowed.add(('/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph'))
        with RosAdapter(timeout=4.,service_allowlist=allowed) as ros:
            ros.spin(.3);evidence['argv']=start_stack(supervisor,registry,ros,folder)
            supervisor.start('nav2_startup',[sys.executable,'-m','washbot_decision.mode48_1_readiness'],os.environ.copy())
            if supervisor.wait('nav2_startup',50)!=0:
                raise ControlError(FailureCode.DEPENDENCY_MISSING,'Nav2/BT 启动失败；查看任务日志')
            proofs=[bind_output(ros,supervisor,STATUS,'mode48_1_bt_runner'),
                    bind_output(ros,supervisor,COMMAND,'mode48_safety_gate')]
            evidence['owners']=proofs
            supervisor.start('permission_bridge',[sys.executable,'-m','washbot_debug_control.auto',
                str(registry.root),json.dumps(asdict(inspect_pid(os.getpid())))],os.environ.copy())
            latest={};received=[0.];tracker=[None];permission=[False,0.]
            def status(msg):
                try:
                    data=json.loads(msg.data);stamp=data.get('status_stamp_ns',0)
                    if data.get('profile')!='mode48_1_nav2' or stamp<=latest.get('status_stamp_ns',0):return
                    age=(ros.node.get_clock().now().nanoseconds-stamp)/1e9
                    if not -.02<=age<=1.:return
                    latest.clear();latest.update(data);received[0]=time.monotonic()
                    if tracker[0]:tracker[0].status(data,time.monotonic())
                except (ValueError,TypeError):return
            def command(msg):
                if tracker[0]:tracker[0].command((msg.linear.x,msg.linear.y,msg.linear.z,
                    msg.angular.x,msg.angular.y,msg.angular.z),time.monotonic())
            ros.node.create_subscription(ros.get_message('std_msgs/msg/String'),STATUS,status,10)
            ros.node.create_subscription(ros.get_message('geometry_msgs/msg/Twist'),COMMAND,command,10)
            def allow(msg):permission[:]=[bool(msg.data),time.monotonic()]
            ros.node.create_subscription(ros.get_message('std_msgs/msg/Bool'),ALLOW,allow,10)
            def health():
                for row in supervisor.status():
                    if row['returncode'] is not None and not (row['component'] in ('nav2_startup','map_saver') and row['returncode']==0):
                        raise ControlError(FailureCode.RUNTIME_PROCESS_DIED,'绕车组件退出: '+row['component'])
                for proof in proofs:verify_output(ros,proof)
                if permission[1]:
                    owners=ros.node.get_publishers_info_by_topic(ALLOW)
                    if len(owners)!=1 or owners[0].node_name!='follow_debug_motion_bridge':
                        raise ControlError(FailureCode.SAFETY_NOT_READY,'运动许可来源发生变化')
            deadline=time.monotonic()+5.
            while not (latest.get('ready') and permission[0] and time.monotonic()-permission[1]<=.3):
                health();ros.spin(.1)
                if time.monotonic()>deadline:
                    raise ControlError(FailureCode.SAFETY_NOT_READY,'MCU 禁止运动或绕车控制器未就绪: '+str(latest.get('reason','无状态')))
            health()
            baseline=latest['generation'];stamp=ros.node.get_clock().now().nanoseconds
            try:
                response=ros.call('/workbay_mapping/start','std_srvs/srv/Trigger')
                evidence['start']={'response':response,'request_stamp_ns':stamp,'prior_generation':baseline}
                if not response.get('success'):
                    raise ControlError(FailureCode.SAFETY_NOT_READY,'绕车启动被拒绝: '+str(response.get('message')))
                atomic_json(folder/'auto-task.json',evidence)
                print('自动绕车运行中；输入 q 后回车停止。尚未通过实车运动验收。',flush=True)
                last_phase=None;bound=False;binding_deadline=time.monotonic()+5.
                while True:
                    health();ros.spin(.1)
                    if received[0] and time.monotonic()-received[0]>1.:
                        raise ControlError(FailureCode.TIMEOUT,'绕车状态中断')
                    if select.select([sys.stdin],[],[],0)[0]:
                        key=sys.stdin.readline()
                        if not key or key.strip().lower()=='q':
                            evidence['outcome']='STOPPED_BY_OPERATOR' if key else 'CONTROL_DISCONNECTED'
                            break
                    if task_status(latest,stamp,baseline,ros.node.get_clock().now().nanoseconds):
                        bound=True;phase=latest.get('state')
                        if phase!=last_phase:print('绕车状态: '+str(phase),flush=True);last_phase=phase
                        if phase=='ABORTED':
                            raise ControlError(FailureCode.SAFETY_NOT_READY,'控制器中止: '+str(latest.get('reason')))
                        if phase=='COMPLETED':
                            evidence['terminal_status']=dict(latest)
                            break
                    if not bound and time.monotonic()>binding_deadline:
                        raise ControlError(FailureCode.TIMEOUT,'未收到属于本次 START 的任务状态')
            finally:
                # Even a timeout/rejected START may have reached the controller.
                # Request native cancellation while the owned output path is alive.
                shield_cleanup()
                tracker[0]=monitor.AbortConfirmation(ros.node.get_clock().now().nanoseconds)
                try:
                    result=ros.call('/workbay_mapping/abort','std_srvs/srv/Trigger')
                    tracker[0].service_success=bool(result.get('success'))
                    deadline=time.monotonic()+4.
                    while time.monotonic()<deadline and not tracker[0].confirmed(time.monotonic()):
                        health();ros.spin(.05)
                    evidence['abort_confirmed']=tracker[0].confirmed(time.monotonic())
                    atomic_json(folder/'auto-task.json',evidence)
                    if not evidence['abort_confirmed']:
                        raise ControlError(FailureCode.CLEANUP_FAILED,'未确认绕车中止及连续零速；不宣称已停车')
                finally:
                    supervisor.stop(supervisor.records['permission_bridge'])
            if choose('已停止。1. 保存结果  0. 返回\n> ').strip()=='1':
                from .artifacts.export import ArtifactExportRunner
                result=ArtifactExportRunner(ros)({}, {'session':session,'supervisor':supervisor,'directory':folder})
                if result.status!=CheckStatus.PASS:raise ControlError(FailureCode.ARTIFACT_INVALID,result.reason)
    with control_lock('manual'):
        return SessionRunner(store,SafetyClient(lambda op,args:safety_query(registry.root,op,args))).execute(
            plan,registry.resolve('auto'),registry.root,evidence,[],[],session=session,
            start_dependencies=lambda supervisor:ensure_driver(supervisor,registry.root),
            workload=workload,expected_exits=('nav2_startup','map_saver','permission_bridge'),
            confirm=lambda:choose('Nav2/BT 尚未通过实车运动验收；现场人员监督下输入 START 启动 > ').strip())


def main():
    module=original_module(Path(sys.argv[1]),'follow_debug_motion_bridge')
    expected=Identity(**json.loads(sys.argv[2]))
    def alive():
        try:return inspect_pid(expected.pid)==expected
        except ControlError:return False
    module.rclpy.init(args=[]);node=make_bridge(module,alive)
    def stop(*args):raise KeyboardInterrupt()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    try:
        while module.rclpy.ok() and alive():module.rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    finally:
        node.allow_pub.publish(module.Bool(data=False));node.destroy_node();module.rclpy.shutdown()
    return 0


if __name__=='__main__':raise SystemExit(main())
