"""ROS node: synthesize wheel stops from vehicle envelope (no segmentation)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from washbot_decision.rectangle_wheel_stops import (
    envelope_dict_to_rect,
    rectangle_result_to_dict,
    rectangle_to_wheel_stops,
    washbay_dict_to_rect,
)


def _yaw_to_quaternion(yaw: float) -> Quaternion:
    half = 0.5 * float(yaw)
    return Quaternion(
        x=0.0,
        y=0.0,
        z=float(math.sin(half)),
        w=float(math.cos(half)),
    )


class RectangleWheelStopNode(Node):
    def __init__(self) -> None:
        super().__init__('rectangle_wheel_stop_node')
        self.declare_parameter(
            'envelope_topic', '/washbot/map/vehicle_envelope'
        )
        self.declare_parameter('poses_topic', '/washbot/map/wheel_stop_poses')
        self.declare_parameter(
            'markers_topic', '/washbot/map/wheel_stop_markers'
        )
        self.declare_parameter(
            'snapshot_topic', '/washbot/map/wheel_stop_snapshot'
        )
        self.declare_parameter(
            'localize_service_name', '/washbot/semantic/localize_wheels'
        )
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('snapshot_directory', '~/ros2_ws/maps/semantic')
        self.declare_parameter('map_name', 'workbay_map')
        self.declare_parameter('standoff_m', 0.3)
        self.declare_parameter('default_wheelbase_m', 2.6)
        self.declare_parameter('default_track_m', 1.6)
        self.declare_parameter('wash_task_config', '')
        self.declare_parameter('wheel_stop_mode', 'rectangle')

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._envelope: Optional[Dict[str, Any]] = None
        self.create_subscription(
            String,
            str(self.get_parameter('envelope_topic').value),
            self._on_envelope,
            latched,
        )
        self.poses_pub = self.create_publisher(
            PoseArray, str(self.get_parameter('poses_topic').value), latched
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, str(self.get_parameter('markers_topic').value), latched
        )
        self.snapshot_pub = self.create_publisher(
            String, str(self.get_parameter('snapshot_topic').value), latched
        )
        self.create_service(
            Trigger,
            str(self.get_parameter('localize_service_name').value),
            self._on_localize,
        )
        self.get_logger().info(
            'rectangle_wheel_stop_node ready mode=%s'
            % self.get_parameter('wheel_stop_mode').value
        )

    def _on_envelope(self, message: String) -> None:
        raw = str(message.data or '').strip()
        if not raw:
            return
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError as error:
            self.get_logger().warning('envelope json error: %s' % error)
            return
        if isinstance(payload, dict):
            self._envelope = payload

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
            except (OSError, yaml.YAMLError):
                continue
            if not isinstance(payload, dict):
                continue
            washbay = dict(payload.get('washbay') or {})
            patrol = dict(payload.get('patrol') or {})
            if 'length' not in washbay and 'length' in patrol:
                washbay['length'] = patrol['length']
            if 'width' not in washbay and 'width' in patrol:
                washbay['width'] = patrol['width']
            return washbay
        return None

    def _resolve_rect(self):
        if self._envelope is not None:
            try:
                return envelope_dict_to_rect(self._envelope)
            except ValueError as error:
                self.get_logger().warning(
                    'envelope invalid: %s' % error
                )
        washbay = self._load_washbay_fallback()
        if washbay is None:
            return None
        return washbay_dict_to_rect(washbay, source='wash_task')

    def _on_localize(self, request, response):
        del request
        rect = self._resolve_rect()
        if rect is None:
            response.success = False
            response.message = 'vehicle_envelope_unavailable'
            return response
        result = rectangle_to_wheel_stops(
            rect.center_x,
            rect.center_y,
            rect.yaw,
            rect.length_m,
            rect.width_m,
            standoff_m=float(self.get_parameter('standoff_m').value),
            default_wheelbase_m=float(
                self.get_parameter('default_wheelbase_m').value
            ),
            default_track_m=float(self.get_parameter('default_track_m').value),
            source='rectangle:%s' % rect.source,
        )
        payload = rectangle_result_to_dict(result)
        frame_id = str(self.get_parameter('map_frame').value)
        stamp = self.get_clock().now().to_msg()

        pose_array = PoseArray()
        pose_array.header.frame_id = frame_id
        pose_array.header.stamp = stamp
        for _name, x, y, yaw in result.stops:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = 0.0
            pose.orientation = _yaw_to_quaternion(yaw)
            pose_array.poses.append(pose)

        if not result.ok:
            response.success = False
            response.message = 'localize_failed:%s' % result.reason
            return response

        self.poses_pub.publish(pose_array)
        self.markers_pub.publish(self._build_markers(result, frame_id, stamp))
        snapshot_path = self._write_snapshot(payload)
        payload['snapshot_path'] = str(snapshot_path) if snapshot_path else ''
        snap = String()
        snap.data = json.dumps(payload, ensure_ascii=False)
        self.snapshot_pub.publish(snap)
        response.success = True
        response.message = 'rectangle_wheels source=%s' % rect.source
        self.get_logger().info(response.message)
        return response

    def _build_markers(self, result, frame_id, stamp) -> MarkerArray:
        array = MarkerArray()
        for index, wheel in enumerate(result.wheels):
            sphere = Marker()
            sphere.header.frame_id = frame_id
            sphere.header.stamp = stamp
            sphere.ns = 'wheel_centers'
            sphere.id = index
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(wheel['wheel_x'])
            sphere.pose.position.y = float(wheel['wheel_y'])
            sphere.pose.position.z = 0.15
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.18
            sphere.scale.y = 0.18
            sphere.scale.z = 0.18
            sphere.color.r = 0.2
            sphere.color.g = 0.5
            sphere.color.b = 0.9
            sphere.color.a = 0.9
            array.markers.append(sphere)

            arrow = Marker()
            arrow.header.frame_id = frame_id
            arrow.header.stamp = stamp
            arrow.ns = 'wheel_stops'
            arrow.id = 100 + index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = float(wheel['stop_x'])
            arrow.pose.position.y = float(wheel['stop_y'])
            arrow.pose.position.z = 0.05
            arrow.pose.orientation = _yaw_to_quaternion(wheel['yaw'])
            arrow.scale.x = 0.35
            arrow.scale.y = 0.06
            arrow.scale.z = 0.06
            arrow.color.r = 0.9
            arrow.color.g = 0.3
            arrow.color.b = 0.1
            arrow.color.a = 0.95
            array.markers.append(arrow)
        return array

    def _write_snapshot(self, payload: dict) -> Optional[Path]:
        directory = Path(
            str(self.get_parameter('snapshot_directory').value)
        ).expanduser()
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            self.get_logger().warning('snapshot mkdir failed: %s' % error)
            return None
        map_name = str(self.get_parameter('map_name').value)
        path = directory / ('%s_wheel_stops.yaml' % map_name)
        try:
            with path.open('w', encoding='utf-8') as stream:
                yaml.safe_dump(
                    payload, stream, allow_unicode=True, sort_keys=False
                )
        except OSError as error:
            self.get_logger().warning('snapshot write failed: %s' % error)
            return None
        return path


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = RectangleWheelStopNode()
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
