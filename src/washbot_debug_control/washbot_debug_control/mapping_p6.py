"""Menu 4 P6 admission and continuous observation; no motion publisher."""
from collections import deque
from functools import partial
import math
from pathlib import Path
import time

from .camera import CAMERA_TOPICS
from .model import ControlError, FailureCode

_P6_LINK_STALE = 'P6 链路状态过期'
_P6_MOTION_LOCKED = 'P6 底盘运动已锁定'
_DRIVER_DIAGNOSTIC_DEPTH = 100


def verify_install(root):
    from ament_index_python.packages import get_package_prefix
    files={
        'washbot_bringup':('launch/washbot_mapping.launch.py',),
        'washbot_description':('urdf/washbot_navigation.urdf.xacro',),
        'washbot_mapping':('config/ekf_localization_p6.yaml','config/p6_mapping_inputs.yaml'),
    }
    for package,paths in files.items():
        prefix=Path(get_package_prefix(package)).resolve()
        if not prefix.is_relative_to((Path(root)/'install_v2').resolve()):
            raise ValueError(package+' 未从 install_v2 加载')
        for relative in paths:
            if (Path(root)/'src'/package/relative).read_bytes()!=(prefix/'share'/package/relative).read_bytes():
                raise ValueError(package+'/'+relative+' 源码和安装不一致')
    import importlib.util
    for package,module in (('washbot_mapping','p6_mapping_inputs'),
                           ('washbot_debug_control','mapping_p6'),('washbot_debug_control','rtab')):
        spec=importlib.util.find_spec(package+'.'+module)
        source=Path(root)/'src'/package/package/(module+'.py')
        if spec is None or source.read_bytes()!=Path(spec.origin).read_bytes():
            raise ValueError(package+'.'+module+' 实际加载源码不一致')



class MappingHealth:
    def __init__(self,ros,supervisor):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo, LaserScan, Imu
        from nav_msgs.msg import Odometry
        from diagnostic_msgs.msg import DiagnosticArray
        from washbot_msgs.msg import P6SessionState
        from tf2_ros import Buffer, TransformListener
        self.ros,self.supervisor=ros,supervisor
        self.samples={};self.arrivals={};self.stamps={};self.headers={};self.fault=''
        self.metadata={};self.identities={};self.require_rtab=False
        self.adapter_statistics={}
        self.odom_metadata_timing = {}
        self.pending_camera_topics = set(CAMERA_TOPICS)
        self.camera_subscriptions = {}
        self.camera_received_ros_ns = {}
        self.camera_timing = {}
        self.camera_qos = {}
        self.clock_bounds = None
        self.clock_step_ns = None
        self.check_clock()
        self.scan_received_ros_ns = None
        self.scan_timing = {}
        self.diagnostics=deque(maxlen=40);self.control_events=deque(maxlen=80)
        self.stats_at=0.;self.stats_count=0;self.boot=None;self.last_check=0.
        self.buffer=Buffer(node=ros.node);self.listener=TransformListener(self.buffer,ros.node)
        self.topics={
            '/washbot/camera/color/image_raw':(Image,2.),
            '/washbot/camera/aligned_depth_to_color/image_raw':(Image,2.),
            '/washbot/camera/color/camera_info':(CameraInfo,2.),
            '/scan':(LaserScan,2.),'/wheel/odom':(Odometry,5.),
            '/imu/data':(Imu,5.),'/odom':(Odometry,5.),
            '/mapping/p6/wheel_odom':(Odometry,5.),'/mapping/p6/imu':(Imu,5.),
        }
        p6_sensor_topics = {'/wheel/odom', '/imu/data', '/mapping/p6/wheel_odom', '/mapping/p6/imu'}
        reliable_sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # This observer checks the latest scan only. RTAB has its own subscriptions.
        latest_scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, (typ, _) in self.topics.items():
            if topic in CAMERA_TOPICS:
                continue  # Choose reliability once the camera advertises each publisher.
            qos = reliable_sensor_qos if topic in p6_sensor_topics else qos_profile_sensor_data
            if topic == '/scan':
                qos = latest_scan_qos
            ros.node.create_subscription(typ, topic, lambda m, t=topic: self.receive(t, m), qos)
        session_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.session_subscription = ros.node.create_subscription(
            P6SessionState, '/base/p6/v1/session_state', lambda m: self.receive('session', m), session_qos
        )
        self.driver_diagnostics = ros.node.create_subscription(
            DiagnosticArray, '/base/p6/v1/diagnostics', self.diagnostic, _DRIVER_DIAGNOSTIC_DEPTH)
        ros.node.create_subscription(DiagnosticArray,'/base/p6/v1/stop_diagnostics',self.diagnostic,qos_profile_sensor_data)
        ros.node.create_subscription(DiagnosticArray, '/mapping/p6/input_diagnostics', self.adapter_diagnostic, reliable_sensor_qos)
        ros.node.create_subscription(DiagnosticArray, '/washbot/camera/rgbd_diagnostics',
                                     self.adapter_diagnostic, latest_scan_qos)
        from rtabmap_msgs.msg import Info
        ros.node.create_subscription(Info,'/rtabmap/info',self.info,qos_profile_sensor_data)
        ros.node.create_subscription(Info,'/info',self.info,qos_profile_sensor_data)

    def subscribe_camera(self):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        for topic in tuple(self.pending_camera_topics):
            publishers = self.ros.node.get_publishers_info_by_topic(topic)
            if not publishers:
                continue
            reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
            reliability = ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT
            qos = QoSProfile(depth=1, reliability=reliability)
            typ = self.topics[topic][0]
            self.camera_subscriptions[topic] = self.ros.node.create_subscription(
                typ, topic, partial(self.receive, topic), qos)
            self.camera_qos[topic] = reliability.name
            self.pending_camera_topics.remove(topic)

    def check_clock(self):
        # Bracket the ROS read so executor scheduling delays cannot look like a clock step.
        before = time.monotonic_ns()
        ros_ns = self.ros.node.get_clock().now().nanoseconds
        bounds = (ros_ns - time.monotonic_ns(), ros_ns - before)
        if self.clock_bounds is not None and self.clock_step_ns is None:
            forward = bounds[0] - self.clock_bounds[1]
            backward = bounds[1] - self.clock_bounds[0]
            if forward > 600_000_000:
                self.clock_step_ns = forward
            elif backward < -50_000_000:
                self.clock_step_ns = backward
        self.clock_bounds = bounds
        return ros_ns

    def receive(self,topic,message):
        now=time.monotonic()
        self.samples[topic]=(message,now)
        if topic == '/scan':
            self.scan_received_ros_ns = self.ros.node.get_clock().now().nanoseconds
        elif topic in CAMERA_TOPICS:
            self.camera_received_ros_ns[topic] = self.ros.node.get_clock().now().nanoseconds
        self.arrivals.setdefault(topic,deque(maxlen=200)).append(now)
        if hasattr(message,'header'):
            stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
            if stamp<=self.stamps.get(topic,0):self.fault=topic+' 时间戳不递增'
            self.stamps[topic]=stamp
            self.headers.setdefault(topic,deque(maxlen=16)).append(stamp)

    def adapter_diagnostic(self,array):
        for row in array.status:
            self.adapter_statistics[row.name]={'observed_monotonic_s':time.monotonic(),'values':{v.key:v.value for v in row.values}}

    def diagnostic(self,array):
        for item in array.status:
            if item.name not in ('washbot_p6/odom_metadata','washbot_p6/imu_metadata','washbot_p6/link_evidence'):
                self.control_events.append({'name':item.name,'message':item.message,'values':{p.key:p.value for p in item.values}})
            if item.name not in ('washbot_p6/odom_metadata','washbot_p6/imu_metadata'):
                self.diagnostics.append({'name':item.name,'message':item.message,'values':{p.key:p.value for p in item.values}})
            if item.name not in ('washbot_p6/odom_metadata','washbot_p6/imu_metadata'):continue
            values={p.key:p.value for p in item.values}
            epoch='continuity_epoch' if item.name.endswith('odom_metadata') else 'reference_epoch'
            identity=(values.get('boot_id'),values.get(epoch))
            if item.name in self.identities and identity!=self.identities[item.name]:self.fault='P6 参考系或 MCU 启动身份改变'
            self.identities[item.name]=identity
            self.metadata[item.name]=(values,time.monotonic())

    def info(self,message):
        if message.ref_id>0:
            self.stats_at=time.monotonic();self.stats_count+=1

    def pump(self):
        # Runs on the menu/manual loop thread, never concurrently with observe().
        self.ros.spin(.03)

    def take_pending_camera(self):
        # Same foreground thread as the mapping executor. KEEP_LAST(1) allows a
        # single nonblocking take per stream just before judging the three headers.
        for topic, sub in self.camera_subscriptions.items():
            with sub.handle:
                pair = sub.handle.take_message(sub.msg_type, False)
            if pair and pair[0] is not None:
                self.receive(topic, pair[0])

    def take_driver_diagnostics(self):
        # Odom, IMU and LINK share one DDS reader. Consume its queued arrays in
        # order on the mapping executor thread, including intervening identity changes.
        sub = self.driver_diagnostics
        count = 0
        with sub.handle:
            for _ in range(_DRIVER_DIAGNOSTIC_DEPTH):
                pair = sub.handle.take_message(sub.msg_type, False)
                if not pair or pair[0] is None:
                    break
                self.diagnostic(pair[0])
                count += 1
        return count

    def take_session_state(self):
        # Sensor callbacks can keep the executor busy during manual ROS setup.
        # Read the existing KEEP_LAST(1) state before applying its original
        # freshness checks. An empty reader never refreshes the cached sample.
        sub = self.session_subscription
        with sub.handle:
            pair = sub.handle.take_message(sub.msg_type, False)
        if pair and pair[0] is not None:
            self.receive('session', pair[0])

    def evidence(self):
        session=self.samples.get('session')
        session_evidence=None if session is None else {k:getattr(session[0],k) for k in ('state','handle','boot_id','session_id','health_flags','reason','host_rx_monotonic_ns')}
        transforms={}
        from rclpy.time import Time
        for child in ('oak_rgb_camera_link','rplidar_link'):
            if self.buffer.can_transform('base_link',child,Time()):
                t=self.buffer.lookup_transform('base_link',child,Time()).transform
                transforms[child]={'xyz':[t.translation.x,t.translation.y,t.translation.z],
                    'quaternion_xyzw':[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]}
        return {'odom_metadata_timing': dict(self.odom_metadata_timing),
            'camera_timing': self.camera_timing, 'camera_qos': dict(self.camera_qos),
            'clock_step_ns': self.clock_step_ns, 'scan_timing':dict(self.scan_timing),'adapter_statistics':dict(self.adapter_statistics),'observation_ages_s':{k:time.monotonic()-v[1] for k,v in self.samples.items()},'camera_pose_source':'operator_confirmed_LEVEL; no actuator request or feedback admission','control_events':list(self.control_events),'sensor_tf':transforms,'diagnostics':list(self.diagnostics),'runtime_parameters':getattr(self,'runtime_parameters',{}),'session_state':session_evidence,'metadata':{k:v[0] for k,v in self.metadata.items()},'protocol':'6.0-rc1','boot_id':self.boot,'rates_hz':{
            topic:(len(rows)-1)/(rows[-1]-rows[0]) if len(rows)>1 and rows[-1]>rows[0] else 0.
            for topic,rows in self.arrivals.items()},'rtab_info_samples':self.stats_count,
            'covariance':'conservative engineering estimates; motion validation pending',
            'timestamps':'P6 host processing stamps; not synchronized MCU sample time'}

    def reason(self, *, rgbd_since_ns=None, check_motion_lock=True):
        from rclpy.time import Time
        self.take_session_state()
        drained = self.take_driver_diagnostics()
        self.take_pending_camera()
        now=time.monotonic()
        check_ros_ns = self.check_clock()
        self.camera_timing = {
            topic: {'header_ns': self.stamps[topic], 'callback_ros_ns': callback,
                    'check_ros_ns': check_ros_ns,
                    'header_age_at_callback_s': (callback - self.stamps[topic]) / 1e9,
                    'header_age_at_check_s': (check_ros_ns - self.stamps[topic]) / 1e9,
                    'since_callback_s': now - self.samples[topic][1]}
            for topic, callback in self.camera_received_ros_ns.items()
        }
        if self.clock_step_ns is not None:
            return f'建图期间 ROS 时钟跳变 {self.clock_step_ns / 1e9:+.3f} 秒，请确认机器人时间后重新开始建图'
        if self.fault:return self.fault
        session_row=self.samples.get('session')
        if session_row is not None and session_row[0].state==5:
            link=next((r['values'] for r in reversed(self.diagnostics) if r['name']=='washbot_p6/link_evidence'),{})
            detail='state='+link.get('last_link_state','?')+', flags='+link.get('last_link_flags','?')+', fault_class='+link.get('last_link_fault_class','?')
            if now-session_row[1]>.5:return 'P6 会话快照过期；最近 LINK '+detail
            return 'P6 会话失效；最近 LINK '+detail

        for topic,(_,minimum) in self.topics.items():
            if topic not in self.samples:return '缺少 '+topic
            message,received=self.samples[topic]
            if now-received>.6:return topic+' 数据中断'
            rows=[t for t in self.arrivals[topic] if now-t<=3.]
            if len(rows)<3 or (len(rows)-1)/max(rows[-1]-rows[0],.001)<minimum:return topic+' 频率不足'
            stamp=self.stamps[topic]
            age = (check_ros_ns - stamp) / 1e9
            if topic == '/scan':
                self.scan_timing = {
                    'header_ns': stamp,
                    'callback_ros_ns': self.scan_received_ros_ns,
                    'check_ros_ns': check_ros_ns,
                    'header_age_at_callback_s': (self.scan_received_ros_ns - stamp) / 1e9,
                    'header_age_at_check_s': age,
                    'since_callback_s': time.monotonic() - received,
                    'driver_scan_time_s': float(message.scan_time),
                }
            if not -.05 <= age <= .6:
                reason = topic + ' 时间戳过期或时钟不一致'
                if topic == '/scan' or topic in CAMERA_TOPICS:
                    direction = '超前' if age < 0 else '滞后'
                    reason += f'（帧时间{direction} {abs(age):.3f} 秒）'
                return reason
            if len(self.ros.node.get_publishers_info_by_topic(topic))!=1:return topic+' 发布者不唯一'
            if not message.header.frame_id:return topic+' frame_id 为空'
            if not self.buffer.can_transform('base_footprint',message.header.frame_id,Time()):return topic+' TF 不可用'
        color_message=self.samples['/washbot/camera/color/image_raw'][0]
        depth_message=self.samples['/washbot/camera/aligned_depth_to_color/image_raw'][0]
        camera_info=self.samples['/washbot/camera/color/camera_info'][0]
        if not color_message.width or not color_message.height:return '相机图像尺寸无效'
        if (color_message.width,color_message.height)!=(depth_message.width,depth_message.height):return '深度未对齐彩色图像尺寸'
        if (color_message.width,color_message.height)!=(camera_info.width,camera_info.height):return 'CameraInfo 尺寸不一致'
        if camera_info.k[0]<=0 or camera_info.k[4]<=0:return '相机内参无效'
        if depth_message.encoding not in ('16UC1','32FC1'):return '深度单位/编码不受支持'
        if len({color_message.header.frame_id,depth_message.header.frame_id,camera_info.header.frame_id})!=1:return 'RGB-D 光学坐标系不一致'
        rgb=self.headers['/washbot/camera/color/image_raw']
        depth=self.headers['/washbot/camera/aligned_depth_to_color/image_raw']
        info=self.headers['/washbot/camera/color/camera_info']
        ros_now=self.ros.node.get_clock().now().nanoseconds
        if rgbd_since_ns is not None:
            rgb = [stamp for stamp in rgb if stamp >= rgbd_since_ns]
            depth = [stamp for stamp in depth if stamp >= rgbd_since_ns]
            info = [stamp for stamp in info if stamp >= rgbd_since_ns]
        if not any(0<=ros_now-c<=600_000_000 and any(abs(c-d)<=20_000_000 for d in depth)
                   and any(abs(c-i)<=20_000_000 for i in info) for c in rgb):
            return 'RGB/深度/CameraInfo 缺少新鲜的 20 ms 内配对'
        if not self.buffer.can_transform('odom','base_footprint',Time()):return '缺少 odom TF'
        for child,xyz,pitch in (('oak_rgb_camera_link',(0.,.130,1.945),.610865238),
                                ('rplidar_link',(0.,.1605,.326),0.)):
            if not self.buffer.can_transform('base_link',child,Time()):return child+' 外参缺失'
            tf=self.buffer.lookup_transform('base_link',child,Time()).transform
            if any(abs(a-b)>1e-5 for a,b in zip((tf.translation.x,tf.translation.y,tf.translation.z),xyz)):
                return child+' 外参平移与本次配置不一致'
            half_yaw=1.570796/2.;half_pitch=pitch/2.
            expected=(-math.sin(half_pitch)*math.sin(half_yaw),
                      math.sin(half_pitch)*math.cos(half_yaw),
                      math.cos(half_pitch)*math.sin(half_yaw),math.cos(half_pitch)*math.cos(half_yaw))
            actual=(tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w)
            if abs(abs(sum(a*b for a,b in zip(actual,expected)))-1.)>1e-8:return child+' 外参旋转不一致'

        # The dedicated mapping IMU stream includes the owner's admission decision.
        odom_metadata = self.metadata.get('washbot_p6/odom_metadata')
        if odom_metadata is None:
            self.odom_metadata_timing = {'drained_arrays': drained}
            return '尚未收到 P6 里程计来源证据'
        values, received = odom_metadata
        try:
            source_ns = int(values['host_rx_monotonic_ns'])
        except (KeyError, TypeError, ValueError):
            return 'P6 里程计来源证据缺少有效的底盘接收时间'
        source_age = now - source_ns / 1e9
        callback_age = now - received
        self.odom_metadata_timing = {'drained_arrays': drained, 'frame_seq': values.get('frame_seq'),
                                     'source_age_s': source_age, 'callback_age_s': callback_age}
        if not (0 <= source_age <= .6 and 0 <= callback_age <= .6):
            return f'P6 里程计来源证据过期（底盘接收距今 {source_age:.3f} 秒，监视器接收距今 {callback_age:.3f} 秒）'
        row=self.samples.get('session')
        if row is None:return '缺少 P6 会话状态'
        session,received=row
        age=now-session.host_rx_monotonic_ns/1e9
        if session.api_version!=1 or not session.boot_id or not 0<=age<.5 or now-received>.5:return _P6_LINK_STALE
        if session.health_flags & 6 != 6 or session.health_flags & 16:return 'P6 里程计/IMU 无效或 MCU 故障'
        if self.boot is None:self.boot=session.boot_id
        if self.boot!=session.boot_id:return 'MCU 已重启'
        for topic in ('/wheel/odom','/odom'):
            message=self.samples[topic][0]
            values=(message.twist.twist.linear.x,message.twist.twist.angular.z,
                    message.pose.pose.position.x,message.pose.pose.position.y)
            if not all(math.isfinite(v) for v in values):return topic+' 数值无效'
        imu=self.samples['/imu/data'][0]
        if imu.angular_velocity_covariance[0]<0 or not math.isfinite(imu.angular_velocity.z):return 'IMU 角速度无效'
        if self.require_rtab and not self.buffer.can_transform('map','odom',Time()):return '缺少 RTAB map 到 odom TF'
        if self.require_rtab and (self.stats_count<2 or now-self.stats_at>3.):return 'RTAB 未持续处理有效观测'
        if check_motion_lock and session.health_flags & 8:return _P6_MOTION_LOCKED
        return None

    def check_during_manual_drive(self):
        # The shared P6 controller correlates the motion interlock with its pending STOP.
        self.check(check_motion_lock=False)

    def check(self, *, check_motion_lock=True):
        now=time.monotonic()
        if now-self.last_check<.05:return
        self.last_check=now
        from .mapping_runtime import check_processes
        check_processes(self.supervisor)
        self.pump()
        reason=self.reason(check_motion_lock=check_motion_lock)
        if reason:raise ControlError(FailureCode.READINESS_FAILED,reason)

    def manual_open_ready(self, expected):
        """Poll the mapping observer while ACQUIRE is pending. False never admits driving."""
        from .mapping_runtime import check_processes
        check_processes(self.supervisor)
        self.pump()
        reason = self.reason()
        row = self.samples.get('session')
        if row is None:
            raise ControlError(FailureCode.READINESS_FAILED, reason or '缺少 P6 会话状态')
        session, received = row
        identity = (session.handle, session.boot_id, session.session_id)
        if self.boot != session.boot_id:
            raise ControlError(FailureCode.READINESS_FAILED, 'MCU 已重启')
        if session.state in (session.OPENING, session.ACTIVE) and expected is not None and identity != expected:
            raise ControlError(FailureCode.READINESS_FAILED, '建图与手控的 P6 会话身份不一致')
        if reason is not None:
            # The owner intentionally publishes no LINK stamp/flags between OPEN and
            # the first LINK of the new session. Only a fresh placeholder may wait.
            pending_link = (
                reason == _P6_LINK_STALE and session.state == session.OPENING
                and session.reason in ('open_queued_or_sent', 'awaiting_current_link')
                and session.api_version == 1 and all(identity)
                and session.host_rx_monotonic_ns == 0 and session.health_flags == 0
                and 0 <= time.monotonic() - received < .5
            )
            if pending_link:
                return False
            raise ControlError(FailureCode.READINESS_FAILED, reason)
        if session.state == session.INACTIVE and not session.handle and not session.session_id:
            return False  # The mapping subscriber may still hold the last idle snapshot.
        if session.state == session.OPENING and session.reason in ('open_queued_or_sent', 'awaiting_current_link'):
            return False
        if session.state != session.ACTIVE or session.reason != 'active':
            raise ControlError(FailureCode.READINESS_FAILED, 'P6 会话未进入正常 ACTIVE 状态: ' + session.reason)
        return expected is not None and all(identity) and identity == expected and bool(session.health_flags & 1)

    def prepare_manual(self):
        # Driver discovery and manual ROS setup can leave queued, pre-handoff images.
        # Require a complete RGB-D set captured after setup before opening manual control.
        since = self.ros.node.get_clock().now().nanoseconds
        self.wait_ready(2.0, rgbd_since_ns=since)

    def wait_ready(self,timeout,*,rgbd_since_ns=None,released_after=None):
        deadline=time.monotonic()+timeout;reason='等待输入'
        while time.monotonic()<deadline:
            from .mapping_runtime import check_processes
            check_processes(self.supervisor)
            if self.pending_camera_topics:
                self.subscribe_camera()
            self.ros.spin(.05)
            reason=self.reason() if rgbd_since_ns is None else self.reason(rgbd_since_ns=rgbd_since_ns)
            if reason is None and released_after is not None:
                session, received = self.samples['session']
                if (received < released_after or session.state != session.INACTIVE or session.handle
                        or session.session_id or session.reason not in ('release_complete', 'ready')):
                    reason = '等待本次手控释放后的空闲底盘状态'
                else:
                    self.require_stopped()
            if reason is None:return
            if self.clock_step_ns is not None or (rgbd_since_ns is not None and self.fault):
                break
        raise ControlError(FailureCode.READINESS_FAILED,reason)

    def wait_rtab(self,timeout):
        self.wait_ready(timeout)

    def require_idle(self):
        session=self.samples['session'][0]
        if session.state!=session.INACTIVE or session.handle:
            raise ControlError(FailureCode.SAFETY_NOT_READY,'建图启动前 P6 必须空闲，不能占用其他控制会话')
        self.require_stopped()

    def require_stopped(self):
        session=self.samples['session'][0]
        wheel=self.samples['/wheel/odom'][0]
        if not session.health_flags&1 or abs(wheel.twist.twist.linear.x)>.005 or abs(wheel.twist.twist.angular.z)>.01:
            raise ControlError(FailureCode.SAFETY_NOT_READY,'静止验证期间检测到运动或停稳证据丢失')

    def verify_runtime(self,root):
        from .environment import parameters
        from .navigation_runtime import parameter_value
        expected=parameters(Path(root)/'src/washbot_base_driver/config/base_driver_protocol6_rc1.yaml')
        from .manual_p6_web_entry import open_p6_manual_config
        state_dir=open_p6_manual_config(root).applied.owner_state_dir
        if state_dir:expected['state_dir']=state_dir
        else:expected.pop('state_dir',None)
        endpoint='/base_driver_node/get_parameters'
        self.ros.service_allowlist.add((endpoint,'rcl_interfaces/srv/GetParameters'))
        # Allow DDS discovery before requesting actual immutable owner parameters.
        self.ros.spin(1.)
        values=self.ros.parameters('/base_driver_node',list(expected))
        actual={name:parameter_value(value) for name,value in zip(expected,values)}
        if actual!=expected:raise ValueError('运行中的 P6 底盘参数与正式配置不一致')
        self.runtime_parameters={'base_driver':actual}
        for node,relative in (('/ekf_filter_node','ekf_localization_p6.yaml'),
                              ('/p6_mapping_inputs','p6_mapping_inputs.yaml')):
            expected=parameters(Path(root)/'src/washbot_mapping/config'/relative)
            self.ros.service_allowlist.add((node+'/get_parameters','rcl_interfaces/srv/GetParameters'))
            self.ros.service_allowlist.add((node+'/list_parameters','rcl_interfaces/srv/ListParameters'))
            deadline=time.monotonic()+10.
            while True:
                available=self.ros.call(node+'/list_parameters','rcl_interfaces/srv/ListParameters',
                                        {'prefixes':[],'depth':0})['result']['names']
                missing=set(expected)-set(available)
                if not missing:break
                if time.monotonic()>=deadline:raise ValueError(node+' 未声明配置参数: '+str(sorted(missing)))
                self.ros.spin(.1)
            values=self.ros.parameters(node,list(expected))
            actual={name:parameter_value(value) for name,value in zip(expected,values)}
            self.runtime_parameters[node]=actual
            if actual!=expected:
                mismatch={name:{'expected':value,'actual':actual.get(name)} for name,value in expected.items() if actual.get(name)!=value}
                raise ValueError(node+' 运行参数与 P6 建图配置不一致: '+str(mismatch))
