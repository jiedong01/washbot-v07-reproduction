"""Product-layer waypoint manager: CRUD + Nav2 goto, never publishes cmd_vel."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from washbot_msgs.msg import Waypoint
from washbot_msgs.srv import GotoWaypoint, ManageWaypoint

from .nav2_goal_client import Nav2GoalClient, yaw_to_quaternion
from .waypoint_store import (
    ERROR_MAP_MISMATCH,
    ERROR_NO_LOCALIZATION,
    ERROR_NO_MAP,
    WaypointStore,
)


def _yaw_from_quaternion(orientation) -> float:
    # yaw from quaternion (z, w dominant for planar robots)
    siny_cosp = 2.0 * (
        orientation.w * orientation.z + orientation.x * orientation.y
    )
    cosy_cosp = 1.0 - 2.0 * (
        orientation.y * orientation.y + orientation.z * orientation.z
    )
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('waypoint_manager')
        self.declare_parameter('data_dir', str(Path.home() / 'washbot_data' / 'waypoints'))
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tf_timeout', 0.3)
        self.declare_parameter('require_localization_health', True)
        self.declare_parameter('localization_health_topic', '/localization_health')
        self.declare_parameter('map_metadata_topic', '/workbay_mapping/map_metadata')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('compute_path_to_pose_action', '/compute_path_to_pose')
        self.declare_parameter('require_path_check', True)

        self.data_dir = Path(
            str(self.get_parameter('data_dir').value)
        ).expanduser()
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.require_localization_health = bool(
            self.get_parameter('require_localization_health').value
        )

        self.store = WaypointStore(self.data_dir)
        self.current_map: Dict[str, Any] = {}
        self.localization_healthy: Optional[bool] = None
        self._goto_done = None

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('map_metadata_topic').value),
            self._on_map_metadata,
            latched,
        )
        from std_msgs.msg import Bool

        self.create_subscription(
            Bool,
            str(self.get_parameter('localization_health_topic').value),
            self._on_localization_health,
            10,
        )
        self.manage_service = self.create_service(
            ManageWaypoint, '/waypoint/manage', self._on_manage
        )
        self.goto_service = self.create_service(
            GotoWaypoint, '/waypoint/goto', self._on_goto
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = Nav2GoalClient(
            self,
            navigate_action=str(
                self.get_parameter('navigate_to_pose_action').value
            ),
            compute_path_action=str(
                self.get_parameter('compute_path_to_pose_action').value
            ),
            frame_id=self.map_frame,
            require_path_check=bool(
                self.get_parameter('require_path_check').value
            ),
        )
        self.get_logger().info(
            'waypoint_manager ready data_dir=%s' % self.data_dir
        )

    def _on_localization_health(self, message) -> None:
        self.localization_healthy = bool(message.data)

    def _on_map_metadata(self, message: String) -> None:
        try:
            payload = json.loads(message.data) if message.data else {}
        except json.JSONDecodeError:
            self.get_logger().error('invalid map_metadata JSON')
            return
        if not isinstance(payload, dict):
            return
        map_id = str(payload.get('map_id') or '').strip()
        map_hash = str(payload.get('map_hash') or '').strip()
        if not map_id or not map_hash:
            return
        version = int(payload.get('map_version', 1))
        self.current_map = {
            'map_id': map_id,
            'map_hash': map_hash,
            'map_version': version,
        }
        try:
            self.store.load_for_map(map_id, map_hash, version)
        except ValueError as error:
            if str(error) == ERROR_MAP_MISMATCH:
                self.get_logger().warn(
                    'stored waypoints map_hash mismatch; keeping empty store'
                )
                self.store.bind_empty(map_id, map_hash, version)
            else:
                raise

    def _lookup_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        return (
            float(translation.x),
            float(translation.y),
            _yaw_from_quaternion(transform.transform.rotation),
        )

    def _can_save(self) -> Optional[str]:
        if not self.current_map:
            return ERROR_NO_MAP
        if self.require_localization_health and self.localization_healthy is False:
            return ERROR_NO_LOCALIZATION
        if self.require_localization_health and self.localization_healthy is None:
            return ERROR_NO_LOCALIZATION
        if self._lookup_pose() is None:
            return ERROR_NO_LOCALIZATION
        return None

    def _to_msg(self, name: str, pose) -> Waypoint:
        message = Waypoint()
        message.id = name
        message.name = name
        message.map_id = str(self.store.map_id or '')
        message.map_hash = str(self.store.map_hash or '')
        message.map_version = int(self.store.map_version or 0)
        message.pose = Pose()
        message.pose.position.x = float(pose[0])
        message.pose.position.y = float(pose[1])
        message.pose.orientation = yaw_to_quaternion(pose[2])
        message.valid = True
        return message

    def _on_manage(self, request, response):
        command = str(request.command).strip()
        name = str(request.name).strip()
        try:
            if command in (
                ManageWaypoint.Request.SAVE_CURRENT,
                ManageWaypoint.Request.OVERWRITE,
            ):
                reason = self._can_save()
                if reason is not None:
                    response.success = False
                    response.message = reason
                    return response
                allow = bool(request.allow_overwrite) or (
                    command == ManageWaypoint.Request.OVERWRITE
                )
                pose = self._lookup_pose()
                assert pose is not None
                if self.store.map_id is None:
                    self.store.bind_empty(
                        self.current_map['map_id'],
                        self.current_map['map_hash'],
                        int(self.current_map['map_version']),
                    )
                self.store.assert_current_map(
                    self.current_map['map_id'],
                    self.current_map['map_hash'],
                )
                self.store.upsert(name, pose, allow_overwrite=allow)
                response.success = True
                response.message = 'saved'
                response.names = self.store.list_names()
                response.waypoints = [
                    self._to_msg(name, self.store.get(name))
                ]
                return response
            if command == ManageWaypoint.Request.GET:
                pose = self.store.get(name)
                response.success = True
                response.message = 'ok'
                response.names = [name]
                response.waypoints = [self._to_msg(name, pose)]
                return response
            if command == ManageWaypoint.Request.LIST:
                response.success = True
                response.message = 'ok'
                response.names = self.store.list_names()
                response.waypoints = [
                    self._to_msg(item, self.store.get(item))
                    for item in response.names
                ]
                return response
            if command == ManageWaypoint.Request.DELETE:
                self.store.delete(name)
                response.success = True
                response.message = 'deleted'
                response.names = self.store.list_names()
                return response
            response.success = False
            response.message = 'unknown_command'
            return response
        except ValueError as error:
            response.success = False
            response.message = str(error)
            return response

    def _on_goto(self, request, response):
        name = str(request.name).strip()
        if not self.current_map:
            response.success = False
            response.message = ERROR_NO_MAP
            return response
        try:
            self.store.assert_current_map(
                self.current_map['map_id'],
                self.current_map['map_hash'],
            )
            pose = self.store.get(name)
        except ValueError as error:
            response.success = False
            response.message = str(error)
            return response
        if self.nav.busy:
            response.success = False
            response.message = 'nav2_busy'
            return response

        def on_done(success: bool, reason: str) -> None:
            self.get_logger().info(
                'goto %s done success=%s reason=%s' % (name, success, reason)
            )

        if not self.nav.wait_servers(timeout_sec=2.0):
            response.success = False
            response.message = 'nav2_unavailable'
            return response
        started = self.nav.goto(pose[0], pose[1], pose[2], on_done)
        response.success = bool(started)
        response.message = 'dispatched' if started else 'dispatch_failed'
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = WaypointManagerNode()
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
