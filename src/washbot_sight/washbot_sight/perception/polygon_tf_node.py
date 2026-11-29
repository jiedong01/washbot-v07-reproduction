"""Timestamp-correct tf2 adapter for metric 3-D PolygonStamped messages."""

from __future__ import annotations

import math
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PolygonStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    InvalidArgumentException,
    LookupException,
    TimeoutException,
    TransformException,
    TransformListener,
)
from visualization_msgs.msg import Marker, MarkerArray

from .transform_utils import stamp_to_nanoseconds, transform_points, validate_polygon


TF_EXCEPTIONS = (
    LookupException,
    ConnectivityException,
    ExtrapolationException,
    TimeoutException,
    InvalidArgumentException,
    TransformException,
)


class PolygonTfNode(Node):
    """Convert one metric PolygonStamped into a configured navigation frame."""

    def __init__(self, **kwargs):
        super().__init__('polygon_tf_node', **kwargs)
        self.input_topic = self.declare_parameter(
            'input_topic', '/washbot/perception/vehicle_polygon').value
        self.output_topic = self.declare_parameter(
            'output_topic',
            '/washbot/perception/vehicle_polygon_transformed').value
        self.status_topic = self.declare_parameter(
            'status_topic', '/washbot/perception/polygon_tf/status').value
        self.marker_topic = self.declare_parameter(
            'marker_topic', '/washbot/perception/polygon_tf/markers').value
        self.target_frame = self.declare_parameter('target_frame', 'odom').value
        self.input_semantics = self.declare_parameter(
            'input_semantics', 'metric_3d').value
        self.tf_timeout_sec = float(
            self.declare_parameter('tf_timeout_sec', 0.2).value)
        self.allow_latest_tf_fallback = bool(
            self.declare_parameter('allow_latest_tf_fallback', False).value)
        self.qos_depth = int(self.declare_parameter('qos_depth', 5).value)
        self.project_to_ground = bool(
            self.declare_parameter('project_to_ground', False).value)
        self.ground_z = float(self.declare_parameter('ground_z', 0.0).value)

        self._validate_configuration()

        stream_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=self.qos_depth,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.output_publisher = self.create_publisher(
            PolygonStamped, self.output_topic, stream_qos)
        self.status_publisher = self.create_publisher(
            DiagnosticArray, self.status_topic, latched_qos)
        self.marker_publisher = self.create_publisher(
            MarkerArray, self.marker_topic, latched_qos)
        self.input_subscription = self.create_subscription(
            PolygonStamped, self.input_topic, self._on_polygon, stream_qos)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.drop_count = 0
        self.invalid_input_count = 0
        self.tf_failure_count = 0
        self.fallback_count = 0
        self.success_count = 0
        self.last_success_time_ns = 0
        self.last_source_frame = ''
        self.last_input_points = 0
        self.last_output_points = 0
        self.last_tf_age_sec = math.nan
        self._publish_status('WAITING_FOR_POLYGON', DiagnosticStatus.OK)
        self.get_logger().info(
            'polygon_tf_node ready: input=%s output=%s target=%s '
            'timeout=%.3fs latest_fallback=%s; publishes no motion commands'
            % (
                self.input_topic,
                self.output_topic,
                self.target_frame,
                self.tf_timeout_sec,
                str(self.allow_latest_tf_fallback).lower(),
            )
        )

    def _validate_configuration(self) -> None:
        if self.input_semantics != 'metric_3d':
            raise ValueError(
                'input_semantics must be metric_3d; pixel polygons cannot use tf2')
        if not isinstance(self.target_frame, str) or not self.target_frame.strip():
            raise ValueError('target_frame must be non-empty')
        if self.target_frame.startswith('/'):
            raise ValueError('target_frame must not start with /')
        if not math.isfinite(self.tf_timeout_sec) or self.tf_timeout_sec < 0.0:
            raise ValueError('tf_timeout_sec must be finite and non-negative')
        if self.qos_depth < 1 or self.qos_depth > 1000:
            raise ValueError('qos_depth must be in [1, 1000]')
        if not math.isfinite(self.ground_z):
            raise ValueError('ground_z must be finite')

    @staticmethod
    def _exception_kind(exception: Exception) -> str:
        if isinstance(exception, TimeoutException):
            return 'TimeoutException'
        if isinstance(exception, ConnectivityException):
            return 'ConnectivityException'
        if isinstance(exception, ExtrapolationException):
            return 'ExtrapolationException'
        if isinstance(exception, LookupException):
            return 'LookupException'
        if isinstance(exception, InvalidArgumentException):
            return 'InvalidArgumentException'
        return type(exception).__name__

    def _lookup_transform(self, message: PolygonStamped):
        source_frame = message.header.frame_id
        message_time = Time.from_msg(message.header.stamp)
        timeout = Duration(seconds=self.tf_timeout_sec)
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame, source_frame, message_time, timeout), False
        except TF_EXCEPTIONS as exact_error:
            self.tf_failure_count += 1
            if not self.allow_latest_tf_fallback:
                raise exact_error
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.target_frame, source_frame, Time(), timeout)
            except TF_EXCEPTIONS:
                raise exact_error
            self.fallback_count += 1
            self.get_logger().warning(
                'exact-time TF unavailable '
                f'({self._exception_kind(exact_error)}); using explicitly '
                'enabled latest TF fallback '
                f'count={self.fallback_count}'
            )
            return transform, True

    def _on_polygon(self, message: PolygonStamped) -> None:
        self.last_source_frame = message.header.frame_id
        self.last_input_points = len(message.polygon.points)
        self.last_output_points = 0
        rejection = validate_polygon(message)
        if rejection is not None:
            self.invalid_input_count += 1
            self.drop_count += 1
            self.get_logger().warning(f'rejecting polygon: {rejection}')
            self._publish_status(
                f'DROP_INVALID_INPUT:{rejection}', DiagnosticStatus.WARN)
            return

        try:
            transform, used_fallback = self._lookup_transform(message)
        except TF_EXCEPTIONS as exception:
            self.drop_count += 1
            kind = self._exception_kind(exception)
            self.get_logger().warning(
                'dropping polygon because TF '
                f'{message.header.frame_id} -> {self.target_frame} at message '
                f'stamp failed: {kind}: {exception}'
            )
            self._publish_status(
                f'DROP_TF_FAILURE:{kind}', DiagnosticStatus.WARN)
            return

        try:
            output_points = transform_points(
                message.polygon.points,
                transform,
                project_to_ground=self.project_to_ground,
                ground_z=self.ground_z,
            )
        except ValueError as exception:
            self.drop_count += 1
            self.tf_failure_count += 1
            self.get_logger().error(f'invalid TF content: {exception}')
            self._publish_status(
                f'DROP_INVALID_TRANSFORM:{exception}', DiagnosticStatus.ERROR)
            return

        output = PolygonStamped()
        output.header.stamp = message.header.stamp
        output.header.frame_id = self.target_frame
        output.polygon.points = output_points
        self.output_publisher.publish(output)

        self.success_count += 1
        self.last_success_time_ns = self.get_clock().now().nanoseconds
        self.last_output_points = len(output_points)
        self.last_tf_age_sec = self._tf_age_seconds(message, transform)
        self._publish_markers(message, output)
        state = 'OK_LATEST_FALLBACK' if used_fallback else 'OK_EXACT_TIME'
        level = DiagnosticStatus.WARN if used_fallback else DiagnosticStatus.OK
        self._publish_status(state, level)

    @staticmethod
    def _tf_age_seconds(message: PolygonStamped, transform) -> float:
        message_ns = stamp_to_nanoseconds(message.header.stamp)
        transform_ns = stamp_to_nanoseconds(transform.header.stamp)
        if transform_ns <= 0:
            return 0.0
        return abs(message_ns - transform_ns) / 1_000_000_000.0

    def _publish_markers(
        self, source: PolygonStamped, transformed: PolygonStamped
    ) -> None:
        array = MarkerArray()
        array.markers.extend([
            self._line_marker(source, 'source_polygon', 0, 1.0, 0.55, 0.0),
            self._vertex_marker(source, 'source_vertices', 1, 1.0, 0.85, 0.0),
            self._line_marker(
                transformed, 'transformed_polygon', 2, 0.0, 0.8, 1.0),
            self._vertex_marker(
                transformed, 'transformed_vertices', 3, 0.0, 0.4, 1.0),
        ])
        self.marker_publisher.publish(array)

    @staticmethod
    def _marker_base(message: PolygonStamped, namespace: str, marker_id: int):
        marker = Marker()
        marker.header = message.header
        marker.ns = namespace
        marker.id = marker_id
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.a = 0.95
        return marker

    def _line_marker(
        self,
        message: PolygonStamped,
        namespace: str,
        marker_id: int,
        red: float,
        green: float,
        blue: float,
    ) -> Marker:
        marker = self._marker_base(message, namespace, marker_id)
        marker.type = Marker.LINE_STRIP
        marker.scale.x = 0.035
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        for point32 in message.polygon.points:
            marker.points.append(
                Point(x=float(point32.x), y=float(point32.y), z=float(point32.z)))
        if message.polygon.points:
            first = message.polygon.points[0]
            marker.points.append(
                Point(x=float(first.x), y=float(first.y), z=float(first.z)))
        return marker

    def _vertex_marker(
        self,
        message: PolygonStamped,
        namespace: str,
        marker_id: int,
        red: float,
        green: float,
        blue: float,
    ) -> Marker:
        marker = self._marker_base(message, namespace, marker_id)
        marker.type = Marker.SPHERE_LIST
        marker.scale.x = 0.09
        marker.scale.y = 0.09
        marker.scale.z = 0.09
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        for point32 in message.polygon.points:
            marker.points.append(
                Point(x=float(point32.x), y=float(point32.y), z=float(point32.z)))
        return marker

    def _publish_status(self, state: str, level: int) -> None:
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.level = level
        status.name = 'washbot_sight/perception/polygon_tf'
        status.hardware_id = 'software_only'
        status.message = state
        values = {
            'last_success_time_ns': self.last_success_time_ns,
            'source_frame': self.last_source_frame,
            'target_frame': self.target_frame,
            'input_polygon_points': self.last_input_points,
            'output_polygon_points': self.last_output_points,
            'tf_age_sec': (
                'not_available'
                if math.isnan(self.last_tf_age_sec)
                else f'{self.last_tf_age_sec:.9f}'
            ),
            'success_count': self.success_count,
            'drop_count': self.drop_count,
            'invalid_input_count': self.invalid_input_count,
            'tf_failure_count': self.tf_failure_count,
            'fallback_count': self.fallback_count,
            'allow_latest_tf_fallback': str(
                self.allow_latest_tf_fallback).lower(),
            'input_semantics': self.input_semantics,
            'project_to_ground': str(self.project_to_ground).lower(),
        }
        status.values = [
            KeyValue(key=str(key), value=str(value))
            for key, value in values.items()
        ]
        array.status = [status]
        self.status_publisher.publish(array)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[PolygonTfNode] = None
    try:
        node = PolygonTfNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
