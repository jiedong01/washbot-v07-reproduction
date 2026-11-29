"""ROS node: localize wheel stop poses from tagged cloud and/or vehicle rect."""

from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from washbot_sight.geometry.wheel_stop_localizer import (
    WheelStopConfig,
    localize_wheel_stops,
    result_to_dict,
)


def _yaw_to_quaternion(yaw: float) -> Quaternion:
    half = 0.5 * float(yaw)
    return Quaternion(x=0.0, y=0.0, z=float(np.sin(half)), w=float(np.cos(half)))


def parse_tagged_point_cloud2(message: PointCloud2) -> tuple[np.ndarray, np.ndarray]:
    """Parse x,y,z,rgb,tag PointCloud2 into points Nx3 and tags N."""
    if message.point_step <= 0 or message.width <= 0:
        return np.zeros((0, 3), dtype=np.float64), np.zeros(0, dtype=np.uint8)

    field_offset = {field.name: field.offset for field in message.fields}
    for required in ('x', 'y', 'z', 'tag'):
        if required not in field_offset:
            raise ValueError('PointCloud2 missing field: %s' % required)

    points = np.zeros((message.width, 3), dtype=np.float64)
    tags = np.zeros(message.width, dtype=np.uint8)
    data = bytes(message.data)
    step = int(message.point_step)
    for index in range(int(message.width)):
        base = index * step
        x = struct.unpack_from('<f', data, base + field_offset['x'])[0]
        y = struct.unpack_from('<f', data, base + field_offset['y'])[0]
        z = struct.unpack_from('<f', data, base + field_offset['z'])[0]
        tag = struct.unpack_from('<B', data, base + field_offset['tag'])[0]
        points[index] = (x, y, z)
        tags[index] = tag
    return points, tags


class WheelStopNode(Node):
    def __init__(self) -> None:
        super().__init__('wheel_stop_node')
        self.declare_parameter('cloud_topic', '/washbot/map/vehicle_parts_cloud')
        self.declare_parameter(
            'envelope_topic', '/washbot/map/vehicle_envelope'
        )
        self.declare_parameter('poses_topic', '/washbot/map/wheel_stop_poses')
        self.declare_parameter('markers_topic', '/washbot/map/wheel_stop_markers')
        self.declare_parameter('snapshot_topic', '/washbot/map/wheel_stop_snapshot')
        self.declare_parameter(
            'localize_service_name', '/washbot/semantic/localize_wheels'
        )
        # semantic | rectangle | auto
        self.declare_parameter('wheel_stop_mode', 'auto')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('snapshot_directory', '~/ros2_ws/maps/semantic')
        self.declare_parameter('map_name', 'workbay_map')
        self.declare_parameter('standoff_m', 0.3)
        self.declare_parameter('z_min_m', 0.05)
        self.declare_parameter('z_max_m', 0.45)
        self.declare_parameter('cluster_eps_m', 0.25)
        self.declare_parameter('cluster_min_points', 8)
        self.declare_parameter('default_wheelbase_m', 2.6)
        self.declare_parameter('default_track_m', 1.6)
        self.declare_parameter('min_body_points', 30)
        self.declare_parameter('min_observed_wheels', 2)
        self.declare_parameter('body_tags', [1, 2, 4, 5, 6, 7])
        self.declare_parameter('wheel_tag', 3)

        self.mode = str(self.get_parameter('wheel_stop_mode').value).strip().lower()
        if self.mode not in ('semantic', 'rectangle', 'auto'):
            raise ValueError('wheel_stop_mode must be semantic|rectangle|auto')

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._latest_cloud: Optional[PointCloud2] = None
        self._envelope: Optional[Dict[str, Any]] = None
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('cloud_topic').value),
            self._on_cloud,
            latched,
        )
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
        self.get_logger().info('wheel_stop_node ready mode=%s' % self.mode)

    def _config(self) -> WheelStopConfig:
        return WheelStopConfig(
            wheel_tag=int(self.get_parameter('wheel_tag').value),
            body_tags=tuple(int(v) for v in self.get_parameter('body_tags').value),
            z_min_m=float(self.get_parameter('z_min_m').value),
            z_max_m=float(self.get_parameter('z_max_m').value),
            cluster_eps_m=float(self.get_parameter('cluster_eps_m').value),
            cluster_min_points=int(self.get_parameter('cluster_min_points').value),
            standoff_m=float(self.get_parameter('standoff_m').value),
            default_wheelbase_m=float(self.get_parameter('default_wheelbase_m').value),
            default_track_m=float(self.get_parameter('default_track_m').value),
            min_body_points=int(self.get_parameter('min_body_points').value),
            min_observed_wheels=int(self.get_parameter('min_observed_wheels').value),
        )

    def _on_cloud(self, message: PointCloud2) -> None:
        self._latest_cloud = message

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

    def _try_semantic(self):
        if self._latest_cloud is None:
            return None, 'no_cloud'
        try:
            points, tags = parse_tagged_point_cloud2(self._latest_cloud)
        except ValueError as error:
            return None, 'parse_error:%s' % error
        result = localize_wheel_stops(points, tags, self._config())
        if not result.ok:
            return None, 'localize_failed:%s' % result.reason
        return result, 'ok'

    def _try_rectangle(self):
        try:
            from washbot_decision.rectangle_wheel_stops import (
                envelope_dict_to_rect,
                rectangle_result_to_dict,
                rectangle_to_wheel_stops,
            )
        except ImportError as error:
            return None, None, 'rectangle_import_failed:%s' % error
        if self._envelope is None:
            return None, None, 'vehicle_envelope_unavailable'
        try:
            rect = envelope_dict_to_rect(self._envelope)
        except ValueError as error:
            return None, None, 'envelope_invalid:%s' % error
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
        if not result.ok:
            return None, None, 'localize_failed:%s' % result.reason
        return result, rectangle_result_to_dict(result), 'ok'

    def _on_localize(self, request, response):
        del request
        frame_id = str(self.get_parameter('map_frame').value)
        stamp = self.get_clock().now().to_msg()
        mode = self.mode

        if mode in ('semantic', 'auto'):
            semantic_result, semantic_msg = self._try_semantic()
            if semantic_result is not None:
                payload = result_to_dict(semantic_result)
                self._publish_success(
                    response,
                    semantic_result.stops,
                    semantic_result.wheels,
                    payload,
                    frame_id,
                    stamp,
                    semantic=True,
                )
                response.message = 'localized wheels=%d observed=%d' % (
                    len(semantic_result.wheels),
                    sum(1 for wheel in semantic_result.wheels if wheel.observed),
                )
                self.get_logger().info(response.message)
                return response
            if mode == 'semantic':
                response.success = False
                response.message = semantic_msg
                self.get_logger().warning(response.message)
                return response
            self.get_logger().warning(
                'semantic failed (%s); falling back to rectangle' % semantic_msg
            )

        rect_result, payload, rect_msg = self._try_rectangle()
        if rect_result is None or payload is None:
            response.success = False
            response.message = rect_msg
            self.get_logger().warning(response.message)
            return response

        # Adapt rectangle wheels list to marker builder (dict-like)
        class _Wheel:
            def __init__(self, data: dict):
                self.wheel_xy = np.array(
                    [data['wheel_x'], data['wheel_y']], dtype=np.float64
                )
                self.stop_xy = np.array(
                    [data['stop_x'], data['stop_y']], dtype=np.float64
                )
                self.yaw = float(data['yaw'])
                self.observed = bool(data.get('observed', False))

        wheels = [_Wheel(item) for item in rect_result.wheels]
        self._publish_success(
            response,
            rect_result.stops,
            wheels,
            payload,
            frame_id,
            stamp,
            semantic=False,
        )
        response.message = 'rectangle_wheels %s' % rect_msg
        self.get_logger().info(response.message)
        return response

    def _publish_success(
        self,
        response,
        stops,
        wheels,
        payload: dict,
        frame_id: str,
        stamp,
        semantic: bool,
    ) -> None:
        pose_array = PoseArray()
        pose_array.header.frame_id = frame_id
        pose_array.header.stamp = stamp
        for item in stops:
            if isinstance(item, tuple):
                _name, x, y, yaw = item
            else:
                x = float(item.x)
                y = float(item.y)
                yaw = float(item.yaw)
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = 0.0
            pose.orientation = _yaw_to_quaternion(yaw)
            pose_array.poses.append(pose)

        self.poses_pub.publish(pose_array)
        self.markers_pub.publish(self._build_markers(wheels, frame_id, stamp))
        snapshot_path = self._write_snapshot(payload)
        payload['snapshot_path'] = str(snapshot_path) if snapshot_path else ''
        payload['mode'] = 'semantic' if semantic else 'rectangle'
        snap = String()
        snap.data = json.dumps(payload, ensure_ascii=False)
        self.snapshot_pub.publish(snap)
        response.success = True

    def _build_markers(self, wheels, frame_id, stamp) -> MarkerArray:
        array = MarkerArray()
        now = stamp
        for index, wheel in enumerate(wheels):
            sphere = Marker()
            sphere.header.frame_id = frame_id
            sphere.header.stamp = now
            sphere.ns = 'wheel_centers'
            sphere.id = index
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(wheel.wheel_xy[0])
            sphere.pose.position.y = float(wheel.wheel_xy[1])
            sphere.pose.position.z = 0.15
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.18
            sphere.scale.y = 0.18
            sphere.scale.z = 0.18
            sphere.color.r = 0.1
            sphere.color.g = 0.8 if wheel.observed else 0.4
            sphere.color.b = 0.2
            sphere.color.a = 0.9
            array.markers.append(sphere)

            arrow = Marker()
            arrow.header.frame_id = frame_id
            arrow.header.stamp = now
            arrow.ns = 'wheel_stops'
            arrow.id = 100 + index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = float(wheel.stop_xy[0])
            arrow.pose.position.y = float(wheel.stop_xy[1])
            arrow.pose.position.z = 0.05
            arrow.pose.orientation = _yaw_to_quaternion(wheel.yaw)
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
                yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)
        except OSError as error:
            self.get_logger().warning('snapshot write failed: %s' % error)
            return None
        return path


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = WheelStopNode()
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
