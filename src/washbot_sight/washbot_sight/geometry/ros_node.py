"""ROS node: image-time mask + aligned depth + CameraInfo -> metric polygon."""

from __future__ import annotations

import math
from typing import Optional

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Point32, PolygonStamped
import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from .camera_geometry import CameraIntrinsics
from .extractor import ExtractorConfig, GeometryDrop, VehiclePolygonExtractor
from .footprint import GroundPlane
from .frame_context import PreprocessMetadata
from .image_codec import image_to_array, mono8_message, stamp_to_nanoseconds


class VehiclePolygonExtractorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('vehicle_polygon_extractor', **kwargs)
        self.mask_topic = str(self.declare_parameter(
            'mask_topic', '/washbot/perception/vehicle_mask').value)
        self.depth_topic = str(self.declare_parameter(
            'aligned_depth_topic',
            '/washbot/camera/aligned_depth_to_color/image_raw').value)
        self.camera_info_topic = str(self.declare_parameter(
            'camera_info_topic', '/washbot/camera/color/camera_info').value)
        self.output_topic = str(self.declare_parameter(
            'output_topic', '/washbot/perception/vehicle_polygon_camera').value)
        self.diagnostics_topic = str(self.declare_parameter(
            'diagnostics_topic', '/washbot/perception/geometry_diagnostics').value)
        self.markers_topic = str(self.declare_parameter(
            'markers_topic', '/washbot/perception/geometry_markers').value)
        self.debug_mask_topic = str(self.declare_parameter(
            'debug_mask_topic', '/washbot/perception/geometry_mask_debug').value)

        self.preprocess_mode = str(self.declare_parameter(
            'preprocess_mode', 'stretch').value)
        self.sync_queue_size = int(self.declare_parameter(
            'sync_queue_size', 12).value)
        self.depth_aligned_to_rgb = bool(self.declare_parameter(
            'depth_aligned_to_rgb', False).value)
        self.ground_plane_configured = bool(self.declare_parameter(
            'ground_plane_configured', False).value)
        self.max_debug_metric_points = int(self.declare_parameter(
            'max_debug_metric_points', 500).value)

        config = ExtractorConfig(
            vehicle_class_ids=tuple(int(value) for value in self.declare_parameter(
                'vehicle_class_ids', list(range(1, 14))).value),
            component_strategy=str(self.declare_parameter(
                'component_strategy', 'largest').value),
            min_component_area_px=int(self.declare_parameter(
                'min_component_area_px', 500).value),
            min_contour_area_px=float(self.declare_parameter(
                'min_contour_area_px', 500.0).value),
            contour_epsilon_px=float(self.declare_parameter(
                'contour_epsilon_px', 2.0).value),
            max_rgb_depth_dt_ms=float(self.declare_parameter(
                'max_rgb_depth_dt_ms', 20.0).value),
            depth_window_radius_px=int(self.declare_parameter(
                'depth_window_radius_px', 2).value),
            min_depth_window_samples=int(self.declare_parameter(
                'min_depth_window_samples', 3).value),
            max_depth_window_mad_m=float(self.declare_parameter(
                'max_depth_window_mad_m', 0.20).value),
            min_vehicle_depth_m=float(self.declare_parameter(
                'min_vehicle_depth_m', 0.30).value),
            max_vehicle_depth_m=float(self.declare_parameter(
                'max_vehicle_depth_m', 15.0).value),
            sample_stride_px=int(self.declare_parameter(
                'sample_stride_px', 4).value),
            min_valid_depth_ratio=float(self.declare_parameter(
                'min_valid_depth_ratio', 0.20).value),
            min_metric_points=int(self.declare_parameter(
                'min_metric_points', 30).value),
            outlier_grid_cell_m=float(self.declare_parameter(
                'outlier_grid_cell_m', 0.15).value),
            min_grid_neighbors=int(self.declare_parameter(
                'min_grid_neighbors', 3).value),
            hull_epsilon_m=float(self.declare_parameter(
                'hull_epsilon_m', 0.03).value),
            min_polygon_area_m2=float(self.declare_parameter(
                'min_polygon_area_m2', 0.50).value),
            max_polygon_area_m2=float(self.declare_parameter(
                'max_polygon_area_m2', 40.0).value),
        )
        self.extractor = VehiclePolygonExtractor(config)
        normal = tuple(float(value) for value in self.declare_parameter(
            'ground_plane_normal_xyz', [0.0, 0.0, 1.0]).value)
        offset = float(self.declare_parameter(
            'ground_plane_offset_m', 0.0).value)
        hint = tuple(float(value) for value in self.declare_parameter(
            'ground_axis_hint_xyz', [1.0, 0.0, 0.0]).value)
        self.ground_plane = GroundPlane(normal, offset, hint) \
            if self.ground_plane_configured else None
        if self.sync_queue_size < 1 or self.sync_queue_size > 200:
            raise ValueError('sync_queue_size must be in [1,200]')
        if self.max_debug_metric_points < 0:
            raise ValueError('max_debug_metric_points must be non-negative')

        stream_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.polygon_publisher = self.create_publisher(
            PolygonStamped, self.output_topic, stream_qos)
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, self.diagnostics_topic, latched_qos)
        self.markers_publisher = self.create_publisher(
            MarkerArray, self.markers_topic, latched_qos)
        self.debug_mask_publisher = self.create_publisher(
            Image, self.debug_mask_topic, qos_profile_sensor_data)

        self.mask_subscriber = message_filters.Subscriber(
            self, Image, self.mask_topic, qos_profile=qos_profile_sensor_data)
        self.depth_subscriber = message_filters.Subscriber(
            self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data)
        self.info_subscriber = message_filters.Subscriber(
            self, CameraInfo, self.camera_info_topic,
            qos_profile=qos_profile_sensor_data)
        slop = config.max_rgb_depth_dt_ms / 1000.0
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.mask_subscriber, self.depth_subscriber, self.info_subscriber],
            queue_size=self.sync_queue_size,
            slop=slop,
            allow_headerless=False,
        )
        self.synchronizer.registerCallback(self._on_synced)

        self.input_count = 0
        self.success_count = 0
        self.drop_count = 0
        self.drop_reasons: dict[str, int] = {}
        self.last_values: dict[str, object] = {
            'image_stamp_ns': 0,
            'image_frame': '',
            'mask_resolution': 'not_available',
            'source_resolution': 'not_available',
            'depth_resolution': 'not_available',
            'vehicle_pixels': 0,
            'contour_points': 0,
            'valid_depth_points': 0,
            'invalid_depth_points': 0,
            'metric_points': 0,
            'polygon_points': 0,
            'valid_depth_ratio': 0.0,
            'processing_ms': 0.0,
            'drop_reason': 'WAITING_FOR_SYNCED_INPUT',
            'polygon_area_m2': 0.0,
            'polygon_centroid': 'not_available',
        }
        self._publish_diagnostics('WAITING_FOR_SYNCED_INPUT', DiagnosticStatus.OK)
        self.get_logger().info(
            'vehicle_polygon_extractor ready; output is blocked unless depth '
            f'alignment={self.depth_aligned_to_rgb} and ground plane='
            f'{self.ground_plane_configured}; publishes no motion commands')

    @staticmethod
    def _intrinsics(message: CameraInfo) -> CameraIntrinsics:
        if len(message.k) != 9:
            raise ValueError('CameraInfo K must contain 9 values')
        return CameraIntrinsics(
            width=int(message.width),
            height=int(message.height),
            fx=float(message.k[0]),
            fy=float(message.k[4]),
            cx=float(message.k[2]),
            cy=float(message.k[5]),
        )

    def _on_synced(
        self,
        mask_message: Image,
        depth_message: Image,
        camera_info: CameraInfo,
    ) -> None:
        self.input_count += 1
        try:
            image_stamp_ns = stamp_to_nanoseconds(mask_message.header.stamp)
            depth_stamp_ns = stamp_to_nanoseconds(depth_message.header.stamp)
            info_stamp_ns = stamp_to_nanoseconds(camera_info.header.stamp)
            if info_stamp_ns <= 0:
                raise GeometryDrop('NO_CAMERA_INFO', 'zero CameraInfo stamp')
            info_delta_ms = abs(image_stamp_ns - info_stamp_ns) / 1_000_000.0
            if info_delta_ms > self.extractor.config.max_rgb_depth_dt_ms:
                raise GeometryDrop(
                    'NO_CAMERA_INFO', f'image/CameraInfo dt={info_delta_ms:.3f}ms')
            mask = image_to_array(mask_message)
            if mask_message.encoding.upper() not in ('MONO8', '8UC1'):
                raise GeometryDrop('INVALID_MASK', mask_message.encoding)
            depth = image_to_array(depth_message)
            intrinsics = self._intrinsics(camera_info)
            preprocess = PreprocessMetadata.from_sizes(
                intrinsics.width,
                intrinsics.height,
                int(mask_message.width),
                int(mask_message.height),
                self.preprocess_mode,
            )
            result = self.extractor.extract(
                mask=mask,
                depth=depth,
                depth_encoding=depth_message.encoding,
                intrinsics=intrinsics,
                preprocess=preprocess,
                image_stamp_ns=image_stamp_ns,
                depth_stamp_ns=depth_stamp_ns,
                image_frame=mask_message.header.frame_id,
                depth_frame=depth_message.header.frame_id,
                camera_info_frame=camera_info.header.frame_id,
                depth_aligned_to_rgb=self.depth_aligned_to_rgb,
                ground_plane=self.ground_plane,
            )
        except GeometryDrop as exception:
            self._drop(exception.reason, exception.detail)
            return
        except (ValueError, TypeError) as exception:
            self._drop('INVALID_MASK', str(exception))
            return

        polygon = PolygonStamped()
        polygon.header = mask_message.header
        polygon.polygon.points = [
            Point32(x=float(point[0]), y=float(point[1]), z=float(point[2]))
            for point in result.polygon_xyz
        ]
        self.polygon_publisher.publish(polygon)
        self.debug_mask_publisher.publish(mono8_message(
            result.selected_mask.astype(np.uint8) * 255, mask_message.header))
        self._publish_markers(result, mask_message.header)
        self.success_count += 1
        self.last_values.update(result.diagnostics)
        self._publish_diagnostics('OK', DiagnosticStatus.OK)

    def _drop(self, reason: str, detail: str = '') -> None:
        self.drop_count += 1
        self.drop_reasons[reason] = self.drop_reasons.get(reason, 0) + 1
        self.last_values['drop_reason'] = reason
        self.get_logger().warning(
            f'dropping geometry: {reason}{": " + detail if detail else ""}')
        self._publish_diagnostics(reason, DiagnosticStatus.WARN)

    def _publish_markers(self, result, header) -> None:
        hull = Marker()
        hull.header = header
        hull.ns = 'vehicle_ground_footprint'
        hull.id = 0
        hull.type = Marker.LINE_STRIP
        hull.action = Marker.ADD
        hull.pose.orientation.w = 1.0
        hull.scale.x = 0.04
        hull.color.r = 0.0
        hull.color.g = 0.85
        hull.color.b = 1.0
        hull.color.a = 1.0
        for xyz in result.polygon_xyz:
            hull.points.append(Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))
        if len(result.polygon_xyz):
            xyz = result.polygon_xyz[0]
            hull.points.append(Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))

        samples = Marker()
        samples.header = header
        samples.ns = 'vehicle_metric_samples'
        samples.id = 1
        samples.type = Marker.POINTS
        samples.action = Marker.ADD
        samples.pose.orientation.w = 1.0
        samples.scale.x = 0.035
        samples.scale.y = 0.035
        samples.color.r = 1.0
        samples.color.g = 0.55
        samples.color.b = 0.0
        samples.color.a = 0.75
        limit = min(len(result.metric_points_xyz), self.max_debug_metric_points)
        if limit:
            indices = np.linspace(
                0, len(result.metric_points_xyz) - 1, limit, dtype=int)
            for xyz in result.metric_points_xyz[indices]:
                samples.points.append(Point(
                    x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))
        self.markers_publisher.publish(MarkerArray(markers=[hull, samples]))

    def _publish_diagnostics(self, state: str, level: int) -> None:
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.level = level
        status.name = 'washbot_sight/geometry/vehicle_polygon_extractor'
        status.hardware_id = 'camera_geometry'
        status.message = state
        values = dict(self.last_values)
        values.update({
            'input_count': self.input_count,
            'success_count': self.success_count,
            'drop_count': self.drop_count,
            'drop_reasons': ','.join(
                f'{key}:{value}' for key, value in sorted(self.drop_reasons.items())),
            'depth_aligned_to_rgb': str(self.depth_aligned_to_rgb).lower(),
            'ground_plane_configured': str(self.ground_plane_configured).lower(),
        })
        status.values = [
            KeyValue(key=str(key), value=str(value)) for key, value in values.items()
        ]
        array.status = [status]
        self.diagnostics_publisher.publish(array)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[VehiclePolygonExtractorNode] = None
    try:
        node = VehiclePolygonExtractorNode()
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
