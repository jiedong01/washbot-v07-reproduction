"""Nav2 rectangle patrol executor for wash laps 2-5. Never publishes cmd_vel."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from washbot_msgs.srv import SetString

from .nav2_goal_client import Nav2GoalClient
from .patrol_path import (
    NamedPose,
    build_patrol_from_configs,
    load_yaml,
    vehicle_envelope_to_geometry,
)


PRE_WASH_STAGE = '预洗'
WHEEL_STOP_NAMES = ('wheel_FL', 'wheel_RL', 'wheel_RR', 'wheel_FR')


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def path_from_pose_array(pose_array: PoseArray) -> List[NamedPose]:
    path: List[NamedPose] = []
    for index, pose in enumerate(pose_array.poses):
        name = (
            WHEEL_STOP_NAMES[index]
            if index < len(WHEEL_STOP_NAMES)
            else 'wheel_%02d' % (index + 1)
        )
        yaw = yaw_from_quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        path.append(
            (name, float(pose.position.x), float(pose.position.y), float(yaw))
        )
    return path


class WashPatrolExecutor(Node):
    def __init__(self) -> None:
        super().__init__('wash_patrol_executor')
        self.declare_parameter(
            'config_file',
            str(
                Path.home()
                / 'ros2_ws/src/washbot_decision/config/wash_task.yaml'
            ),
        )
        self.declare_parameter('geometry_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter(
            'compute_path_to_pose_action', '/compute_path_to_pose'
        )
        self.declare_parameter('require_path_check', True)
        self.declare_parameter('plan_only', False)
        self.declare_parameter('pre_wash_use_wheel_stops', True)
        self.declare_parameter(
            'wheel_stop_poses_topic', '/washbot/map/wheel_stop_poses'
        )
        self.declare_parameter(
            'wheel_stop_snapshot_topic', '/washbot/map/wheel_stop_snapshot'
        )
        self.declare_parameter('pre_wash_stage_name', PRE_WASH_STAGE)
        self.declare_parameter('min_wheel_stops', 2)
        self.declare_parameter('patrol_margin_lon_m', 0.6)
        self.declare_parameter('patrol_margin_lat_m', 0.6)
        self.declare_parameter('require_vehicle_envelope', True)

        self.config_file = Path(
            str(self.get_parameter('config_file').value)
        ).expanduser()
        geometry_value = str(self.get_parameter('geometry_file').value).strip()
        self.geometry_file = (
            Path(geometry_value).expanduser() if geometry_value else None
        )
        self.plan_only = bool(self.get_parameter('plan_only').value)

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(
            String, '/wash_patrol/state', latched
        )
        self.progress_pub = self.create_publisher(
            Float32, '/wash_patrol/progress', latched
        )
        self.phase_pub = self.create_publisher(
            String, '/wash_patrol/phase', latched
        )
        self._wheel_stop_poses: Optional[PoseArray] = None
        self._wheel_stop_snapshot: Optional[Dict[str, Any]] = None
        self.create_subscription(
            PoseArray,
            str(self.get_parameter('wheel_stop_poses_topic').value),
            self._on_wheel_stop_poses,
            latched,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('wheel_stop_snapshot_topic').value),
            self._on_wheel_stop_snapshot,
            latched,
        )
        self.start_service = self.create_service(
            SetString, '/wash_patrol/start', self._on_start
        )
        self.abort_service = self.create_service(
            Trigger, '/wash_patrol/abort', self._on_abort
        )

        self.nav = Nav2GoalClient(
            self,
            navigate_action=str(
                self.get_parameter('navigate_to_pose_action').value
            ),
            compute_path_action=str(
                self.get_parameter('compute_path_to_pose_action').value
            ),
            frame_id=str(self.get_parameter('map_frame').value),
            require_path_check=bool(
                self.get_parameter('require_path_check').value
            ),
        )
        self.path: List[NamedPose] = []
        self.index = 0
        self.phase = ''
        self.state = 'IDLE'
        self._publish_state()
        self._publish_progress(0.0)
        self.get_logger().info('wash_patrol_executor ready')

    def _on_wheel_stop_poses(self, message: PoseArray) -> None:
        self._wheel_stop_poses = message

    def _on_wheel_stop_snapshot(self, message: String) -> None:
        raw = str(message.data or '').strip()
        if not raw:
            return
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError as error:
            self.get_logger().warning(
                'wheel_stop_snapshot json error: %s' % error
            )
            return
        if isinstance(payload, dict):
            self._wheel_stop_snapshot = payload

    def _publish_state(self) -> None:
        message = String()
        message.data = self.state
        self.state_pub.publish(message)

    def _publish_progress(self, value: float) -> None:
        message = Float32()
        message.data = float(value)
        self.progress_pub.publish(message)

    def _set_state(self, state: str) -> None:
        self.state = state
        self._publish_state()

    def _load_path(self) -> List[NamedPose]:
        task_config = load_yaml(self.config_file)
        if self.geometry_file and self.geometry_file.is_file():
            geometry = load_yaml(self.geometry_file)
            return build_patrol_from_configs(task_config, geometry)

        snapshot = self._wheel_stop_snapshot
        if snapshot is not None:
            geometry = vehicle_envelope_to_geometry(
                snapshot,
                margin_lon_m=float(
                    self.get_parameter('patrol_margin_lon_m').value
                ),
                margin_lat_m=float(
                    self.get_parameter('patrol_margin_lat_m').value
                ),
            )
            return build_patrol_from_configs(task_config, geometry)

        if bool(self.get_parameter('require_vehicle_envelope').value):
            raise ValueError(
                'vehicle_envelope_unavailable:no_geometry_and_no_snapshot'
            )
        return build_patrol_from_configs(task_config, None)

    def _load_pre_wash_path(self) -> List[NamedPose]:
        if self._wheel_stop_poses is None or not self._wheel_stop_poses.poses:
            raise ValueError('wheel_stops_unavailable')
        path = path_from_pose_array(self._wheel_stop_poses)
        min_stops = int(self.get_parameter('min_wheel_stops').value)
        if len(path) < min_stops:
            raise ValueError(
                'wheel_stops_unavailable:got=%d need>=%d'
                % (len(path), min_stops)
            )
        return path

    def _on_start(self, request, response):
        if self.state == 'RUNNING':
            response.success = False
            response.message = 'already_running'
            return response
        self.phase = str(request.data or 'patrol').strip() or 'patrol'
        phase_msg = String()
        phase_msg.data = self.phase
        self.phase_pub.publish(phase_msg)
        use_wheel_stops = bool(
            self.get_parameter('pre_wash_use_wheel_stops').value
        )
        pre_wash_name = str(self.get_parameter('pre_wash_stage_name').value)
        try:
            if use_wheel_stops and self.phase == pre_wash_name:
                self.path = self._load_pre_wash_path()
            else:
                self.path = self._load_path()
        except (OSError, ValueError, KeyError, TypeError) as error:
            response.success = False
            response.message = 'path_load_error:%s' % error
            self._set_state('FAILED')
            return response
        if not self.path:
            response.success = False
            response.message = 'empty_path'
            self._set_state('FAILED')
            return response
        self.index = 0
        self._set_state('RUNNING')
        self._publish_progress(0.0)
        if self.plan_only:
            # Interface validation without Nav2 motion.
            self._publish_progress(1.0)
            self._set_state('COMPLETED')
            response.success = True
            response.message = 'plan_only_completed'
            return response
        if not self.nav.wait_servers(timeout_sec=5.0):
            self._set_state('FAILED')
            response.success = False
            response.message = 'nav2_unavailable'
            return response
        self._advance()
        response.success = True
        response.message = 'started:%s' % self.phase
        return response

    def _on_abort(self, request, response):
        del request
        self.nav.cancel()
        self.path = []
        self.index = 0
        self._set_state('IDLE')
        self._publish_progress(0.0)
        response.success = True
        response.message = 'aborted'
        return response

    def _advance(self) -> None:
        if self.state != 'RUNNING':
            return
        if self.index >= len(self.path):
            self._publish_progress(1.0)
            self._set_state('COMPLETED')
            return
        name, x, y, yaw = self.path[self.index]
        self.get_logger().info(
            'patrol %s point %s (%d/%d)'
            % (self.phase, name, self.index + 1, len(self.path))
        )
        self.nav.goto(x, y, yaw, self._on_point_done)

    def _on_point_done(self, success: bool, reason: str) -> None:
        if self.state != 'RUNNING':
            return
        if not success:
            self.get_logger().error(
                'patrol point failed: %s' % reason
            )
            self._set_state('FAILED')
            return
        self.index += 1
        progress = float(self.index) / float(max(1, len(self.path)))
        self._publish_progress(progress)
        self._advance()


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = WashPatrolExecutor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
