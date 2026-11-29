"""ROS node: side lidar vehicle follow for lap-1 mapping."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import List, Optional, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from washbot_msgs.msg import BaseLinkState

from washbot_decision.rectangle_wheel_stops import (
    fit_vehicle_rect_from_path,
    vehicle_rect_to_envelope_dict,
    washbay_dict_to_rect,
)
from washbot_decision.vehicle_lidar_follow import (
    FollowConfig,
    FollowController,
    FollowPhase,
    FollowState,
    ScanSample,
)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class VehicleLidarFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('vehicle_lidar_follow_node')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('nfc_topic', '/washbot/station/nfc_tag')
        self.declare_parameter(
            'motion_gate_allow_topic', '/motion_gate/allow_motion'
        )
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_task')
        self.declare_parameter('state_topic', '/workbay_mapping/state')
        self.declare_parameter('progress_topic', '/workbay_mapping/progress')
        self.declare_parameter('start_service', '/workbay_mapping/start')
        self.declare_parameter('abort_service', '/workbay_mapping/abort')
        self.declare_parameter('capture_service', '/washbot/semantic/capture')
        self.declare_parameter('enable_semantic_capture', False)
        self.declare_parameter(
            'vehicle_envelope_topic', '/washbot/map/vehicle_envelope'
        )
        self.declare_parameter('wash_task_config', '')
        self.declare_parameter('path_sample_min_spacing_m', 0.15)
        self.declare_parameter('path_min_points', 8)
        self.declare_parameter('target_lateral_m', 0.15)
        self.declare_parameter('scan_angle_min_deg', -25.0)
        self.declare_parameter('scan_angle_max_deg', 25.0)
        self.declare_parameter('forward_speed', 0.0375)
        self.declare_parameter('approach_speed', 0.0375)
        self.declare_parameter('approach_radius_m', 2.0)
        self.declare_parameter('acquire_lateral_m', 0.27)
        self.declare_parameter('approach_slow_lateral_m', 0.45)
        self.declare_parameter('min_lateral_m', 0.10)
        self.declare_parameter('straighten_exit_deg', 12.0)
        self.declare_parameter('max_angular_z', 0.25)
        self.declare_parameter('kp_lateral', 1.2)
        self.declare_parameter('kp_bearing', 0.9)
        self.declare_parameter('kp_bearing_follow', 0.25)
        self.declare_parameter('align_omega_max', 0.12)
        self.declare_parameter('bearing_angle_min_deg', -55.0)
        self.declare_parameter('bearing_angle_max_deg', 55.0)
        self.declare_parameter('corner_turn_enabled', True)
        self.declare_parameter('edge_range_jump_m', 0.25)
        self.declare_parameter('edge_near_min_points', 3)
        self.declare_parameter('edge_angle_min_deg', -10.0)
        self.declare_parameter('edge_angle_max_deg', 60.0)
        self.declare_parameter('edge_center_deg', 35.0)
        self.declare_parameter('corner_trigger_jump_m', 0.12)
        self.declare_parameter('corner_trigger_frames', 2)
        self.declare_parameter('corner_turn_speed_scale', 0.35)
        self.declare_parameter('corner_turn_omega', 0.06)
        self.declare_parameter('kp_edge', 0.4)
        self.declare_parameter('corner_turn_max_sec', 1.0)
        self.declare_parameter('corner_reacquire_frames', 3)
        self.declare_parameter('corner_lost_timeout_sec', 1.2)
        self.declare_parameter('expected_start_tag_id', 'bay_start')
        self.declare_parameter('finish_yaw_deg', 330.0)
        self.declare_parameter('finish_position_tolerance_m', 0.5)
        self.declare_parameter('lost_target_timeout_sec', 0.5)
        self.declare_parameter('capture_interval_m', 0.8)
        self.declare_parameter('capture_hold_dwell_sec', 0.5)
        self.declare_parameter('capture_retry_sec', 0.5)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('measure_log_hz', 2.0)
        self.declare_parameter(
            'lateral_measure_topic', '/workbay_mapping/lateral_m'
        )
        self.declare_parameter(
            'bearing_measure_topic', '/workbay_mapping/bearing_deg'
        )

        self.target_lateral_m = float(
            self.get_parameter('target_lateral_m').value
        )
        forward_speed = float(self.get_parameter('forward_speed').value)
        approach_speed = float(self.get_parameter('approach_speed').value)
        config = FollowConfig(
            target_lateral_m=self.target_lateral_m,
            scan_angle_min_rad=math.radians(
                float(self.get_parameter('scan_angle_min_deg').value)
            ),
            scan_angle_max_rad=math.radians(
                float(self.get_parameter('scan_angle_max_deg').value)
            ),
            forward_speed=forward_speed,
            approach_speed=approach_speed,
            approach_radius_m=float(
                self.get_parameter('approach_radius_m').value
            ),
            acquire_lateral_m=float(
                self.get_parameter('acquire_lateral_m').value
            ),
            approach_slow_lateral_m=float(
                self.get_parameter('approach_slow_lateral_m').value
            ),
            min_lateral_m=float(self.get_parameter('min_lateral_m').value),
            straighten_exit_rad=math.radians(
                float(self.get_parameter('straighten_exit_deg').value)
            ),
            max_angular_z=float(self.get_parameter('max_angular_z').value),
            kp_lateral=float(self.get_parameter('kp_lateral').value),
            kp_bearing=float(self.get_parameter('kp_bearing').value),
            kp_bearing_follow=float(
                self.get_parameter('kp_bearing_follow').value
            ),
            align_omega_max=float(self.get_parameter('align_omega_max').value),
            bearing_angle_min_rad=math.radians(
                float(self.get_parameter('bearing_angle_min_deg').value)
            ),
            bearing_angle_max_rad=math.radians(
                float(self.get_parameter('bearing_angle_max_deg').value)
            ),
            finish_yaw_rad=math.radians(
                float(self.get_parameter('finish_yaw_deg').value)
            ),
            finish_position_tolerance_m=float(
                self.get_parameter('finish_position_tolerance_m').value
            ),
            lost_target_timeout_sec=float(
                self.get_parameter('lost_target_timeout_sec').value
            ),
            corner_turn_enabled=bool(
                self.get_parameter('corner_turn_enabled').value
            ),
            edge_range_jump_m=float(
                self.get_parameter('edge_range_jump_m').value
            ),
            edge_near_min_points=int(
                self.get_parameter('edge_near_min_points').value
            ),
            edge_angle_min_rad=math.radians(
                float(self.get_parameter('edge_angle_min_deg').value)
            ),
            edge_angle_max_rad=math.radians(
                float(self.get_parameter('edge_angle_max_deg').value)
            ),
            edge_center_rad=math.radians(
                float(self.get_parameter('edge_center_deg').value)
            ),
            corner_trigger_jump_m=float(
                self.get_parameter('corner_trigger_jump_m').value
            ),
            corner_trigger_frames=int(
                self.get_parameter('corner_trigger_frames').value
            ),
            corner_turn_speed_scale=float(
                self.get_parameter('corner_turn_speed_scale').value
            ),
            corner_turn_omega=float(
                self.get_parameter('corner_turn_omega').value
            ),
            kp_edge=float(self.get_parameter('kp_edge').value),
            corner_turn_max_sec=float(
                self.get_parameter('corner_turn_max_sec').value
            ),
            corner_reacquire_frames=int(
                self.get_parameter('corner_reacquire_frames').value
            ),
            corner_lost_timeout_sec=float(
                self.get_parameter('corner_lost_timeout_sec').value
            ),
        )
        self.controller = FollowController(
            config=config,
            expected_tag_id=str(
                self.get_parameter('expected_start_tag_id').value
            ),
        )
        self.enable_semantic_capture = bool(
            self.get_parameter('enable_semantic_capture').value
        )
        self.capture_interval_m = float(
            self.get_parameter('capture_interval_m').value
        )
        if not self.enable_semantic_capture:
            self.capture_interval_m = 0.0
        self.capture_hold_dwell_sec = float(
            self.get_parameter('capture_hold_dwell_sec').value
        )
        self.capture_retry_sec = float(
            self.get_parameter('capture_retry_sec').value
        )
        self.path_sample_min_spacing_m = float(
            self.get_parameter('path_sample_min_spacing_m').value
        )
        self.path_min_points = int(self.get_parameter('path_min_points').value)
        self._latest_scan: Optional[ScanSample] = None
        self._last_control_time = time.monotonic()
        self._capture_inflight = False
        self._capture_hold_since: Optional[float] = None
        self._capture_next_try_at = 0.0
        self._path_samples: List[Tuple[float, float]] = []
        self._envelope_published = False
        self._base_link: Optional[BaseLinkState] = None
        self._logged_base_gate = False
        self._latest_scan_mono: Optional[float] = None
        self._last_measure_log_mono = 0.0
        self.measure_log_hz = max(
            0.0, float(self.get_parameter('measure_log_hz').value)
        )

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 10
        )
        self.lateral_measure_pub = self.create_publisher(
            Float32,
            str(self.get_parameter('lateral_measure_topic').value),
            10,
        )
        self.bearing_measure_pub = self.create_publisher(
            Float32,
            str(self.get_parameter('bearing_measure_topic').value),
            10,
        )
        self.state_pub = self.create_publisher(
            String, str(self.get_parameter('state_topic').value), latched
        )
        self.progress_pub = self.create_publisher(
            Float32, str(self.get_parameter('progress_topic').value), latched
        )
        self.envelope_pub = self.create_publisher(
            String,
            str(self.get_parameter('vehicle_envelope_topic').value),
            latched,
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter('scan_topic').value),
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odom_topic').value),
            self._on_odom,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('nfc_topic').value),
            self._on_nfc,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('motion_gate_allow_topic').value),
            self._on_motion_allow,
            10,
        )
        self.create_subscription(
            BaseLinkState, '/base/link_state', self._on_base_link, 10
        )
        self.create_service(
            Trigger,
            str(self.get_parameter('start_service').value),
            self._on_start,
        )
        self.create_service(
            Trigger,
            str(self.get_parameter('abort_service').value),
            self._on_abort,
        )
        self.capture_client = self.create_client(
            Trigger, str(self.get_parameter('capture_service').value)
        )

        rate = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(max(1.0 / rate, 0.01), self._control_tick)
        self._publish_state(force=True)
        self._publish_progress(0.0)
        self.get_logger().info(
            'vehicle_lidar_follow_node ready enable_semantic_capture=%s'
            % self.enable_semantic_capture
        )

    def _on_base_link(self, message: BaseLinkState) -> None:
        self._base_link = message

    def _base_accepts_motion(self) -> bool:
        """Host Twist is rejected until Protocol5 communication is armed."""
        link = self._base_link
        if link is None:
            return False
        if not bool(getattr(link, 'communication_ready', False)):
            return False
        if bool(getattr(link, 'communication_rearm_required', False)):
            return False
        if bool(getattr(link, 'motion_inhibited', False)):
            return False
        return True

    def _on_scan(self, message: LaserScan) -> None:
        self._latest_scan = ScanSample(
            angle_min=float(message.angle_min),
            angle_increment=float(message.angle_increment),
            range_min=float(message.range_min),
            range_max=float(message.range_max),
            ranges=list(message.ranges),
        )
        self._latest_scan_mono = time.monotonic()

    def _sample_path(self, x: float, y: float) -> None:
        if self.controller.state not in (
            FollowState.FOLLOWING,
            FollowState.WAIT_NFC,
        ):
            return
        if self._path_samples:
            px, py = self._path_samples[-1]
            if math.hypot(x - px, y - py) < self.path_sample_min_spacing_m:
                return
        self._path_samples.append((float(x), float(y)))

    def _on_odom(self, message: Odometry) -> None:
        pose = message.pose.pose
        yaw = _yaw_from_quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self.controller.update_odom(pose.position.x, pose.position.y, yaw)
        self._sample_path(pose.position.x, pose.position.y)
        if self.controller.state == FollowState.COMPLETED:
            self._publish_stop()
            self._publish_state(force=True)
            self._publish_progress(1.0)
            self._publish_vehicle_envelope_once()
        elif self.controller.state == FollowState.ABORTED:
            self._publish_stop()
            self._publish_state(force=True)

    def _load_washbay_fallback(self) -> Optional[dict]:
        configured = str(self.get_parameter('wash_task_config').value).strip()
        candidates = []
        if configured:
            candidates.append(Path(configured).expanduser())
        try:
            share = Path(get_package_share_directory('washbot_decision'))
            candidates.append(share / 'config' / 'wash_task.yaml')
        except Exception:  # noqa: BLE001
            pass
        candidates.append(
            Path(__file__).resolve().parent.parent / 'config' / 'wash_task.yaml'
        )
        for path in candidates:
            if not path.is_file():
                continue
            try:
                with path.open('r', encoding='utf-8') as stream:
                    payload = yaml.safe_load(stream) or {}
            except (OSError, yaml.YAMLError) as error:
                self.get_logger().warning(
                    'wash_task load failed %s: %s' % (path, error)
                )
                continue
            if isinstance(payload, dict):
                washbay = dict(payload.get('washbay') or {})
                patrol = dict(payload.get('patrol') or {})
                # Prefer washbay center/yaw; size from washbay then patrol.
                if 'length' not in washbay and 'length' in patrol:
                    washbay['length'] = patrol['length']
                if 'width' not in washbay and 'width' in patrol:
                    washbay['width'] = patrol['width']
                return washbay
        return None

    def _publish_vehicle_envelope_once(self) -> None:
        if self._envelope_published:
            return
        rect = None
        try:
            if len(self._path_samples) >= self.path_min_points:
                rect = fit_vehicle_rect_from_path(
                    self._path_samples,
                    shrink_m=self.target_lateral_m,
                    min_points=self.path_min_points,
                )
        except ValueError as error:
            self.get_logger().warning(
                'path envelope fit failed: %s' % error
            )
        if rect is None:
            washbay = self._load_washbay_fallback()
            if washbay is None:
                self.get_logger().error(
                    'vehicle_envelope unavailable: no path and no wash_task'
                )
                return
            rect = washbay_dict_to_rect(washbay, source='wash_task')
            self.get_logger().warning(
                'vehicle_envelope fallback to wash_task.yaml'
            )
        payload = vehicle_rect_to_envelope_dict(rect)
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        self.envelope_pub.publish(message)
        self._envelope_published = True
        self.get_logger().info(
            'published vehicle_envelope source=%s L=%.2f W=%.2f'
            % (rect.source, rect.length_m, rect.width_m)
        )

    def _on_nfc(self, message: String) -> None:
        self.controller.update_nfc(str(message.data))

    def _on_motion_allow(self, message: Bool) -> None:
        self.controller.update_motion_allowed(bool(message.data))

    def _on_start(self, request, response):
        del request
        self._path_samples = []
        self._envelope_published = False
        ok, message = self.controller.request_start()
        response.success = ok
        response.message = message
        self._publish_state(force=True)
        if ok:
            self.get_logger().info('start: %s' % message)
        else:
            self.get_logger().warning('start rejected: %s' % message)
        return response

    def _on_abort(self, request, response):
        del request
        self.controller.abort()
        self._capture_inflight = False
        self._capture_hold_since = None
        self._publish_stop()
        self._publish_state(force=True)
        response.success = True
        response.message = 'aborted'
        return response

    def _control_tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self._last_control_time)
        self._last_control_time = now

        if (
            self.enable_semantic_capture
            and self.capture_interval_m > 0.0
            and self.controller.state == FollowState.FOLLOWING
            and not self.controller.capture_hold
            and self.controller.capture_due(self.capture_interval_m)
        ):
            self.controller.begin_capture_hold()
            self._capture_hold_since = now
            self._capture_next_try_at = now + self.capture_hold_dwell_sec
            self.get_logger().info(
                'capture hold: stopping for semantic capture'
            )

        linear, angular, snap = self.controller.compute_cmd(
            self._latest_scan, dt
        )
        self._publish_and_log_measure(now, linear, angular, snap)
        if self.controller.state == FollowState.FOLLOWING:
            twist = Twist()
            if self._base_accepts_motion():
                twist.linear.x = float(linear)
                twist.angular.z = float(angular)
                if self._logged_base_gate:
                    self.get_logger().info('base armed — releasing follow cmd')
                    self._logged_base_gate = False
            else:
                # Hold zero until Protocol5 accepts Twist (stop-echo / rearm).
                if not self._logged_base_gate:
                    link = self._base_link
                    detail = 'no /base/link_state yet'
                    if link is not None:
                        detail = (
                            'ready=%s rearm=%s inhibit=0x%x safety=%s'
                            % (
                                bool(link.communication_ready),
                                bool(link.communication_rearm_required),
                                int(link.motion_inhibit_reasons),
                                int(link.safety_state),
                            )
                        )
                    self.get_logger().warning(
                        'holding zero cmd until base armed (%s)' % detail
                    )
                    self._logged_base_gate = True
            self.cmd_pub.publish(twist)
            self._publish_progress(snap.progress)
            if self.controller.capture_hold:
                self._maybe_request_capture(now)
        elif self.controller.state in (
            FollowState.IDLE,
            FollowState.WAIT_NFC,
            FollowState.COMPLETED,
            FollowState.ABORTED,
        ):
            self._capture_hold_since = None
            self._publish_stop()

        self._publish_state()

    def _publish_and_log_measure(
        self,
        now: float,
        linear: float,
        angular: float,
        snap,
    ) -> None:
        if snap.lateral_valid and snap.lateral_m is not None:
            msg = Float32()
            msg.data = float(snap.lateral_m)
            self.lateral_measure_pub.publish(msg)
        if snap.bearing_valid and snap.bearing_rad is not None:
            msg = Float32()
            msg.data = float(math.degrees(snap.bearing_rad))
            self.bearing_measure_pub.publish(msg)

        if self.measure_log_hz <= 0.0:
            return
        if self.controller.state not in (
            FollowState.FOLLOWING,
            FollowState.WAIT_NFC,
        ):
            return
        period = 1.0 / self.measure_log_hz
        if now - self._last_measure_log_mono < period:
            return
        self._last_measure_log_mono = now

        if self._latest_scan is None or self._latest_scan_mono is None:
            scan_age = 'NONE'
            n_ranges = 0
        else:
            scan_age = '%.3f' % (now - self._latest_scan_mono)
            n_ranges = len(self._latest_scan.ranges)

        lat_s = (
            '%.3f' % float(snap.lateral_m)
            if snap.lateral_valid and snap.lateral_m is not None
            else 'invalid'
        )
        bear_s = (
            '%.1fdeg' % math.degrees(float(snap.bearing_rad))
            if snap.bearing_valid and snap.bearing_rad is not None
            else 'invalid'
        )
        edge_s = (
            '%.1fdeg' % math.degrees(float(snap.edge_angle_rad))
            if snap.edge_valid and snap.edge_angle_rad is not None
            else 'invalid'
        )
        self.get_logger().info(
            'measure state=%s phase=%s lat=%s bear=%s edge=%s '
            'vx=%.3f wz=%.3f reason=%s scan_age_s=%s n=%d'
            % (
                self.controller.state.value,
                snap.phase or '-',
                lat_s,
                bear_s,
                edge_s,
                float(linear),
                float(angular),
                snap.reason or '-',
                scan_age,
                n_ranges,
            )
        )

    def _maybe_request_capture(self, now: float) -> None:
        if not self.enable_semantic_capture or self.capture_interval_m <= 0.0:
            if self.controller.capture_hold:
                self.controller.end_capture_hold()
                self._capture_hold_since = None
            return
        if not self.controller.capture_hold:
            return
        if self._capture_inflight:
            return
        if now < self._capture_next_try_at:
            return
        if not self.capture_client.service_is_ready():
            # Keep holding; retry later so a late semantic stack can still run.
            self._capture_next_try_at = now + self.capture_retry_sec
            return
        self._capture_inflight = True
        future = self.capture_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_capture_done)

    def _on_capture_done(self, future) -> None:
        self._capture_inflight = False
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning('capture failed: %s' % error)
            self._capture_next_try_at = (
                time.monotonic() + self.capture_retry_sec
            )
            return
        if result is not None and result.success:
            self.controller.mark_capture(self.capture_interval_m)
            self.controller.end_capture_hold()
            self._capture_hold_since = None
            self.get_logger().info('capture queued: %s' % result.message)
            return
        message = result.message if result is not None else 'no response'
        self.get_logger().warning('capture rejected: %s' % message)
        self._capture_next_try_at = time.monotonic() + self.capture_retry_sec

    def _publish_stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def _publish_progress(self, value: float) -> None:
        message = Float32()
        message.data = float(value)
        self.progress_pub.publish(message)

    def _publish_state(self, force: bool = False) -> None:
        state = self.controller.state.value
        if self.controller.state == FollowState.FOLLOWING:
            if self.controller.phase == FollowPhase.APPROACH:
                state = 'APPROACH'
            elif self.controller.phase == FollowPhase.STRAIGHTEN:
                state = 'STRAIGHTEN'
            elif self.controller.phase == FollowPhase.CORNER_TURN:
                state = 'CORNER_TURN'
        if not force and state == getattr(self, '_last_published_state', ''):
            return
        self._last_published_state = state
        message = String()
        message.data = state
        self.state_pub.publish(message)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleLidarFollowNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node._publish_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
