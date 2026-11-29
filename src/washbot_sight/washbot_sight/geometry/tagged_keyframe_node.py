"""Manual capture queue + voxel fusion for map-frame tagged part clouds."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import queue
import sys
import threading
from pathlib import Path

import message_filters
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from washbot_sight.geometry.camera_geometry import CameraIntrinsics
from washbot_sight.geometry.frame_context import PreprocessMetadata
from washbot_sight.geometry.image_codec import image_to_array, stamp_to_nanoseconds
from washbot_sight.geometry.part_cloud_extractor import (
    PartCloudDrop,
    PartCloudExtractorConfig,
    PartTaggedCloudExtractor,
    result_to_snapshot_dict,
    snapshot_dict_to_yaml_text,
)
from washbot_sight.geometry.point_cloud_builder import build_tagged_point_cloud2
from washbot_sight.geometry.cloud_export import export_tagged_cloud
from washbot_sight.geometry.voxel_cloud_accumulator import VoxelCloudAccumulator


_PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_ROOT))


@dataclass(frozen=True)
class KeyframeJob:
    rgb: np.ndarray
    depth: np.ndarray
    depth_encoding: str
    intrinsics: CameraIntrinsics
    preprocess: PreprocessMetadata
    transform_map_camera: TransformStamped
    image_stamp_ns: int
    depth_stamp_ns: int
    image_frame: str
    observation_id: int


@dataclass(frozen=True)
class KeyframeResult:
    job: KeyframeJob
    result: object | None = None
    error: str = ''


class TaggedKeyframeNode(Node):
    def __init__(self, **kwargs):
        super().__init__('tagged_keyframe_node', **kwargs)
        self.rgb_topic = str(self.declare_parameter(
            'rgb_topic', '/washbot/camera/color/image_raw').value)
        self.depth_topic = str(self.declare_parameter(
            'aligned_depth_topic',
            '/washbot/camera/aligned_depth_to_color/image_raw').value)
        self.camera_info_topic = str(self.declare_parameter(
            'camera_info_topic', '/washbot/camera/color/camera_info').value)
        self.cloud_topic = str(self.declare_parameter(
            'cloud_topic', '/washbot/map/vehicle_parts_cloud').value)
        self.markers_topic = str(self.declare_parameter(
            'markers_topic', '/washbot/map/vehicle_parts_markers').value)
        self.snapshot_topic = str(self.declare_parameter(
            'snapshot_topic', '/washbot/map/vehicle_parts_snapshot').value)
        self.diagnostics_topic = str(self.declare_parameter(
            'diagnostics_topic', '/washbot/map/vehicle_parts_diagnostics').value)
        self.capture_service_name = str(self.declare_parameter(
            'capture_service_name', '/washbot/semantic/capture').value)
        self.reset_service_name = str(self.declare_parameter(
            'reset_service_name', '/washbot/semantic/reset').value)
        self.export_service_name = str(self.declare_parameter(
            'export_service_name', '/washbot/semantic/export_cloud').value)
        self.target_frame = str(self.declare_parameter('target_frame', 'map').value)
        self.config_path = str(self.declare_parameter(
            'config_path', str(_PACKAGE_ROOT / 'config.json')).value)
        self.preprocess_mode = str(self.declare_parameter(
            'preprocess_mode', 'stretch').value)
        self.snapshot_directory = str(self.declare_parameter(
            'snapshot_directory',
            os.path.expanduser('~/ros2_ws/maps/semantic')).value)
        self.export_directory = str(self.declare_parameter(
            'export_directory',
            os.path.expanduser('~/ros2_ws/maps/semantic/exports')).value)
        self.export_formats = str(self.declare_parameter(
            'export_formats', 'ply,pcd').value)
        self.auto_export_cloud_on_capture = bool(self.declare_parameter(
            'auto_export_cloud_on_capture', False).value)
        self.map_name = str(self.declare_parameter('map_name', 'workbay_map').value)
        self.sync_queue_size = int(self.declare_parameter('sync_queue_size', 12).value)
        self.capture_queue_size = int(self.declare_parameter(
            'capture_queue_size', 16).value)
        self.voxel_size_m = float(self.declare_parameter('voxel_size_m', 0.05).value)
        self.max_rgb_depth_dt_ms = float(self.declare_parameter(
            'max_rgb_depth_dt_ms', 20.0).value)
        self.tf_timeout_sec = float(self.declare_parameter('tf_timeout_sec', 0.3).value)
        self.max_linear_speed_mps = float(self.declare_parameter(
            'max_linear_speed_mps', 0.05).value)
        self.max_angular_speed_rps = float(self.declare_parameter(
            'max_angular_speed_rps', 0.05).value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/odom').value)
        self.idle_sync_stride = int(self.declare_parameter(
            'idle_sync_stride', 5).value)
        if self.idle_sync_stride < 1:
            raise ValueError('idle_sync_stride must be >= 1')
        self.part_class_ids = tuple(int(v) for v in self.declare_parameter(
            'part_class_ids', [2, 3, 4, 5, 6, 7]).value)
        self.sample_stride_px = int(self.declare_parameter('sample_stride_px', 2).value)
        self.min_part_pixels = int(self.declare_parameter('min_part_pixels', 100).value)
        self.inference_backend = str(self.declare_parameter(
            'inference_backend', 'cpu').value)

        if self.capture_queue_size < 1:
            raise ValueError('capture_queue_size must be positive')

        self._load_model_config()
        self._init_backend()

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
        self.cloud_publisher = self.create_publisher(
            PointCloud2, self.cloud_topic, latched_qos)
        self.markers_publisher = self.create_publisher(
            MarkerArray, self.markers_topic, latched_qos)
        self.snapshot_publisher = self.create_publisher(
            String, self.snapshot_topic, latched_qos)
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, self.diagnostics_topic, latched_qos)

        self.rgb_subscriber = message_filters.Subscriber(
            self, Image, self.rgb_topic, qos_profile=qos_profile_sensor_data)
        self.depth_subscriber = message_filters.Subscriber(
            self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data)
        self.info_subscriber = message_filters.Subscriber(
            self, CameraInfo, self.camera_info_topic,
            qos_profile=qos_profile_sensor_data)
        slop = self.max_rgb_depth_dt_ms / 1000.0
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_subscriber, self.depth_subscriber, self.info_subscriber],
            queue_size=self.sync_queue_size,
            slop=slop,
            allow_headerless=False,
        )
        self.synchronizer.registerCallback(self._on_synced)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.capture_service = self.create_service(
            Trigger, self.capture_service_name, self._capture_service_callback)
        self.reset_service = self.create_service(
            Trigger, self.reset_service_name, self._reset_service_callback)
        self.export_service = self.create_service(
            Trigger, self.export_service_name, self._export_service_callback)

        self.extractor = PartTaggedCloudExtractor(
            PartCloudExtractorConfig(
                part_class_ids=self.part_class_ids,
                sample_stride_px=self.sample_stride_px,
                min_part_pixels=self.min_part_pixels,
                max_rgb_depth_dt_ms=self.max_rgb_depth_dt_ms,
            ),
            self.labels,
        )
        self.accumulator = VoxelCloudAccumulator(self.voxel_size_m)

        self.latest_rgb: Image | None = None
        self.latest_depth: Image | None = None
        self.latest_info: CameraInfo | None = None
        self.linear_speed = math.inf
        self.angular_speed = math.inf
        self.observation_id = 0
        self.capture_count = 0
        self.success_count = 0
        self.drop_count = 0
        self.last_snapshot_path = ''
        self.last_error = 'WAITING_FOR_SYNCED_INPUT'
        self._queue_lock = threading.Lock()
        self._idle_sync_counter = 0

        self._job_queue: queue.Queue[KeyframeJob | None] = queue.Queue(
            maxsize=self.capture_queue_size)
        self._result_queue: queue.Queue[KeyframeResult] = queue.Queue()
        self._worker = threading.Thread(
            target=self._worker_loop, name='tagged_keyframe_worker', daemon=True)
        self._worker.start()

        self.create_subscription(Odometry, self.odom_topic, self._odom_callback, 20)
        self.create_timer(0.1, self._drain_results)

        self.get_logger().info(
            'tagged_keyframe_node ready capture=%s reset=%s export=%s queue=%d voxel=%.3fm'
            % (
                self.capture_service_name,
                self.reset_service_name,
                self.export_service_name,
                self.capture_queue_size,
                self.voxel_size_m,
            )
        )

    def _load_model_config(self) -> None:
        config_path = Path(self.config_path).expanduser()
        if not config_path.is_file():
            try:
                from ament_index_python.packages import get_package_share_directory

                config_path = Path(get_package_share_directory(
                    'washbot_sight')) / 'config.json'
            except (ImportError, LookupError):
                pass
        if not config_path.is_file():
            raise FileNotFoundError(f'config not found: {config_path}')
        payload = json.loads(config_path.read_text(encoding='utf-8'))
        self.model_cfg = payload
        self.labels = list(payload['labels'])
        self.model_width, self.model_height = (
            int(v) for v in payload['input_size'])
        self.config_path = str(config_path)

    def _init_backend(self) -> None:
        from inference import create_backend

        package_dir = Path(self.config_path).resolve().parent
        self.backend = create_backend(
            self.inference_backend.strip().lower(), self.model_cfg, package_dir)

    @staticmethod
    def _intrinsics(message: CameraInfo) -> CameraIntrinsics:
        return CameraIntrinsics(
            width=int(message.width),
            height=int(message.height),
            fx=float(message.k[0]),
            fy=float(message.k[4]),
            cx=float(message.k[2]),
            cy=float(message.k[5]),
        )

    def _odom_callback(self, message: Odometry) -> None:
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        self.linear_speed = math.hypot(linear.x, linear.y)
        self.angular_speed = abs(angular.z)

    def _on_synced(
        self,
        rgb_message: Image,
        depth_message: Image,
        camera_info: CameraInfo,
    ) -> None:
        # When idle (no pending inference), keep only every Nth sync to cut
        # copy/callback overhead while still refreshing latest for capture.
        if self._queue_depth() == 0 and self.idle_sync_stride > 1:
            self._idle_sync_counter += 1
            if self._idle_sync_counter % self.idle_sync_stride != 0:
                return
        else:
            self._idle_sync_counter = 0
        self.latest_rgb = rgb_message
        self.latest_depth = depth_message
        self.latest_info = camera_info

    def _robot_is_stationary(self) -> bool:
        return (
            self.linear_speed <= self.max_linear_speed_mps
            and self.angular_speed <= self.max_angular_speed_rps
        )

    def _queue_depth(self) -> int:
        with self._queue_lock:
            return self._job_queue.qsize()

    def _capture_service_callback(self, request, response):
        del request
        try:
            message = self._enqueue_capture()
        except RuntimeError as error:
            response.success = False
            response.message = str(error)
            self.last_error = str(error)
            self._publish_diagnostics('CAPTURE_FAILED', DiagnosticStatus.WARN)
            return response
        response.success = True
        response.message = message
        return response

    def _reset_service_callback(self, request, response):
        del request
        self.accumulator.clear()
        self.last_error = 'ACCUMULATOR_RESET'
        self._publish_diagnostics('ACCUMULATOR_RESET', DiagnosticStatus.OK)
        response.success = True
        response.message = 'accumulator cleared; pending queue preserved'
        return response

    def _export_service_callback(self, request, response):
        del request
        try:
            written = self._export_accumulator_cloud()
        except Exception as error:  # noqa: BLE001 - surface to service caller
            response.success = False
            response.message = str(error)
            self.last_error = str(error)
            self._publish_diagnostics('EXPORT_FAILED', DiagnosticStatus.WARN)
            return response
        response.success = True
        response.message = json.dumps(written, ensure_ascii=False)
        self.last_error = 'NONE'
        self._publish_diagnostics('EXPORT_OK', DiagnosticStatus.OK)
        return response

    def _export_accumulator_cloud(self) -> dict[str, str]:
        points, colors, tags = self.accumulator.to_arrays()
        if len(points) == 0:
            raise RuntimeError('accumulator empty; capture at least once before export')
        stamp = self.get_clock().now().nanoseconds
        stem = '%s_cloud_%d' % (self.map_name, int(stamp))
        formats = [
            item.strip() for item in self.export_formats.split(',') if item.strip()
        ]
        return export_tagged_cloud(
            output_dir=self.export_directory,
            stem=stem,
            points=points,
            colors=colors,
            tags=tags,
            formats=formats,
            frame_id=self.target_frame,
            extra_meta={
                'map_name': self.map_name,
                'voxel_size_m': self.voxel_size_m,
                'source': 'tagged_keyframe_accumulator',
            },
        )

    def _enqueue_capture(self) -> str:
        if self.latest_rgb is None or self.latest_depth is None \
                or self.latest_info is None:
            raise RuntimeError('no synced RGB-D frame available yet')
        if not self._robot_is_stationary():
            raise RuntimeError(
                'robot is not stationary: linear=%.3f angular=%.3f'
                % (self.linear_speed, self.angular_speed))

        rgb_message = self.latest_rgb
        depth_message = self.latest_depth
        camera_info = self.latest_info
        image_stamp_ns = stamp_to_nanoseconds(rgb_message.header.stamp)
        depth_stamp_ns = stamp_to_nanoseconds(depth_message.header.stamp)
        image_frame = rgb_message.header.frame_id
        if not image_frame:
            raise RuntimeError('invalid image frame_id')

        transform = self.tf_buffer.lookup_transform(
            self.target_frame,
            image_frame,
            Time.from_msg(rgb_message.header.stamp),
            timeout=Duration(seconds=self.tf_timeout_sec),
        )

        job = KeyframeJob(
            rgb=image_to_array(rgb_message),
            depth=image_to_array(depth_message),
            depth_encoding=depth_message.encoding,
            intrinsics=self._intrinsics(camera_info),
            preprocess=PreprocessMetadata.from_sizes(
                int(camera_info.width),
                int(camera_info.height),
                self.model_width,
                self.model_height,
                self.preprocess_mode,
            ),
            transform_map_camera=transform,
            image_stamp_ns=image_stamp_ns,
            depth_stamp_ns=depth_stamp_ns,
            image_frame=image_frame,
            observation_id=self.observation_id,
        )
        self.observation_id += 1
        try:
            with self._queue_lock:
                self._job_queue.put(job, block=False)
                depth = self._job_queue.qsize()
        except queue.Full:
            raise RuntimeError(
                'capture queue full (%d); wait for pending jobs'
                % self.capture_queue_size)
        self.capture_count += 1
        self.last_error = 'CAPTURE_QUEUED'
        self._publish_diagnostics('CAPTURE_QUEUED', DiagnosticStatus.OK)
        return 'queued depth=%d' % depth

    def _worker_loop(self) -> None:
        while True:
            job = self._job_queue.get()
            if job is None:
                return
            try:
                mask = self.backend.infer(job.rgb)
                result = self.extractor.extract(
                    mask=mask,
                    bgr=job.rgb,
                    depth=job.depth,
                    depth_encoding=job.depth_encoding,
                    intrinsics=job.intrinsics,
                    preprocess=job.preprocess,
                    transform_map_camera=job.transform_map_camera,
                    image_stamp_ns=job.image_stamp_ns,
                    depth_stamp_ns=job.depth_stamp_ns,
                    image_frame=job.image_frame,
                    depth_frame=job.image_frame,
                    camera_info_frame=job.image_frame,
                    depth_aligned_to_rgb=True,
                    map_frame=self.target_frame,
                )
                self._result_queue.put(KeyframeResult(job=job, result=result))
            except PartCloudDrop as error:
                self._result_queue.put(KeyframeResult(
                    job=job, result=None, error=str(error)))
            except Exception as error:
                self._result_queue.put(KeyframeResult(
                    job=job, result=None, error=str(error)))

    def _drain_results(self) -> None:
        while True:
            try:
                item = self._result_queue.get_nowait()
            except queue.Empty:
                return
            if item.error or item.result is None:
                self.last_error = item.error or 'unknown worker error'
                self.drop_count += 1
                self.get_logger().warning(
                    'tagged keyframe failed: %s' % self.last_error)
                self._publish_diagnostics('WORKER_FAILED', DiagnosticStatus.WARN)
                continue
            self._publish_result(item.job, item.result)

    def _publish_result(self, job: KeyframeJob, result) -> None:
        self.accumulator.update(
            result.points_map, result.colors_rgb, result.tags)
        acc_points, acc_colors, acc_tags = self.accumulator.to_arrays()
        stamp = job.transform_map_camera.header.stamp
        header = Header(stamp=stamp, frame_id=self.target_frame)

        cloud = build_tagged_point_cloud2(
            header=header,
            points_map=acc_points,
            colors_rgb=acc_colors,
            tags=acc_tags,
        )
        self.cloud_publisher.publish(cloud)
        self.markers_publisher.publish(self._build_markers(result, stamp))

        snapshot_payload = result_to_snapshot_dict(
            result,
            model_name=str(self.model_cfg.get('onnx', 'best0.onnx')),
            input_size=(self.model_width, self.model_height),
            preprocess_mode=self.preprocess_mode,
            accumulated_total_points=int(len(acc_points)),
        )
        snapshot_payload['observation_id'] = job.observation_id
        snapshot_payload['map_name'] = self.map_name
        snapshot_payload['queue_depth_at_capture'] = self._queue_depth()

        snapshot_path = self._write_snapshot(snapshot_payload, job.image_stamp_ns)
        self.snapshot_publisher.publish(String(data=json.dumps({
            'snapshot_path': snapshot_path,
            'observation_id': job.observation_id,
            'frame_points': int(len(result.points_map)),
            'accumulated_total_points': int(len(acc_points)),
            'parts': list(result.parts.keys()),
        })))
        self.last_snapshot_path = snapshot_path
        if self.auto_export_cloud_on_capture and len(acc_points) > 0:
            try:
                written = self._export_accumulator_cloud()
                self.get_logger().info(
                    'auto-exported cloud after capture: %s' % written.get('ply', written)
                )
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn('auto export failed: %s' % error)
        self.success_count += 1
        self.last_error = 'NONE'
        self._publish_diagnostics('SUCCESS', DiagnosticStatus.OK, result.diagnostics)

    def _write_snapshot(self, payload: dict[str, object], stamp_ns: int) -> str:
        directory = Path(self.snapshot_directory).expanduser()
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / ('%s_%d.yaml' % (self.map_name, int(stamp_ns)))
        path.write_text(snapshot_dict_to_yaml_text(payload), encoding='utf-8')
        return str(path)

    def _build_markers(self, result, stamp) -> MarkerArray:
        markers = MarkerArray()
        for index, (label, summary) in enumerate(result.parts.items()):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.target_frame
            marker.ns = 'vehicle_parts'
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = summary.centroid_map[0]
            marker.pose.position.y = summary.centroid_map[1]
            marker.pose.position.z = summary.centroid_map[2]
            marker.pose.orientation.w = 1.0
            size = max(
                summary.bbox_max[0] - summary.bbox_min[0],
                summary.bbox_max[1] - summary.bbox_min[1],
                summary.bbox_max[2] - summary.bbox_min[2],
                0.05,
            )
            marker.scale.x = size
            marker.scale.y = size
            marker.scale.z = size
            marker.color.a = 0.85
            marker.color.r = 0.3
            marker.color.g = 0.7
            marker.color.b = 0.9
            marker.text = label
            markers.markers.append(marker)
        return markers

    def _publish_diagnostics(
        self,
        reason: str,
        level: int,
        details: dict[str, object] | None = None,
    ) -> None:
        status = DiagnosticStatus()
        status.name = 'washbot_sight/geometry/tagged_keyframe_node'
        status.level = level
        status.message = reason
        status.values = [
            KeyValue(key='capture_count', value=str(self.capture_count)),
            KeyValue(key='success_count', value=str(self.success_count)),
            KeyValue(key='drop_count', value=str(self.drop_count)),
            KeyValue(key='queue_depth', value=str(self._queue_depth())),
            KeyValue(key='accumulated_voxels', value=str(len(self.accumulator))),
            KeyValue(key='last_snapshot_path', value=self.last_snapshot_path),
            KeyValue(key='last_error', value=self.last_error),
        ]
        if details is not None:
            status.values.append(
                KeyValue(key='details', value=json.dumps(details, default=str)))
        message = DiagnosticArray()
        message.status = [status]
        self.diagnostics_publisher.publish(message)

    def destroy_node(self) -> None:
        try:
            self._job_queue.put(None, block=False)
        except queue.Full:
            pass
        if self._worker.is_alive():
            self._worker.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TaggedKeyframeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
