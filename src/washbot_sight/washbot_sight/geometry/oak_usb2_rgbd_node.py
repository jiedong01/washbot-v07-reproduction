"""USB2 OAK RGB-D source with calibrated v2/device or v3/host alignment."""

from __future__ import annotations

import os
from array import array
import sys
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from .frame_context import acquisition_stamp_to_ros_nanoseconds
from .oak_usb2_alignment import (
    Intrinsics,
    StereoCalibration,
    TimestampPairer,
    filter_depth_edge_bleeding,
    reproject_depth_to_rgb,
    sanitize_depth_mm,
)


def _intrinsics_from_matrix(matrix) -> Intrinsics:
    return Intrinsics(
        fx=float(matrix[0][0]),
        fy=float(matrix[1][1]),
        cx=float(matrix[0][2]),
        cy=float(matrix[1][2]),
    )


class OakUsb2RgbdNode(Node):
    def __init__(self, **kwargs):
        super().__init__('oak_usb2_rgbd', **kwargs)
        self.rgb_topic = str(self.declare_parameter(
            'rgb_topic', '/washbot/camera/color/image_raw').value)
        self.depth_topic = str(self.declare_parameter(
            'aligned_depth_topic',
            '/washbot/camera/aligned_depth_to_color/image_raw').value)
        self.camera_info_topic = str(self.declare_parameter(
            'camera_info_topic', '/washbot/camera/color/camera_info').value)
        self.diagnostics_topic = str(self.declare_parameter(
            'diagnostics_topic', '/washbot/camera/rgbd_diagnostics').value)
        self.frame_id = str(self.declare_parameter(
            'frame_id', 'oak_rgb_camera_optical_frame').value)
        self.rgb_width = int(self.declare_parameter('rgb_width', 640).value)
        self.rgb_height = int(self.declare_parameter('rgb_height', 400).value)
        self.depth_width = int(self.declare_parameter('depth_width', 640).value)
        self.depth_height = int(self.declare_parameter('depth_height', 400).value)
        self.fps = float(self.declare_parameter('fps', 5.0).value)
        self.max_pair_delta_ms = float(self.declare_parameter(
            'max_pair_delta_ms', 20.0).value)
        self.pair_queue_size = int(self.declare_parameter(
            'pair_queue_size', 8).value)
        self.confidence_threshold = int(self.declare_parameter(
            'confidence_threshold', 110).value)
        self.lr_check_threshold = int(self.declare_parameter(
            'lr_check_threshold', 1).value)
        self.bilateral_sigma = int(self.declare_parameter(
            'bilateral_sigma', 0).value)
        self.subpixel_fractional_bits = int(self.declare_parameter(
            'subpixel_fractional_bits', 5).value)
        self.census_threshold = int(self.declare_parameter(
            'census_threshold', 5).value)
        self.census_noise_scale = int(self.declare_parameter(
            'census_noise_scale', 84).value)
        self.speckle_range = int(self.declare_parameter(
            'speckle_range', 28).value)
        self.speckle_difference_threshold = int(self.declare_parameter(
            'speckle_difference_threshold', 2).value)
        self.min_depth_mm = int(self.declare_parameter(
            'min_depth_mm', 200).value)
        self.max_depth_mm = int(self.declare_parameter(
            'max_depth_mm', 8000).value)
        self.edge_bleeding_mm = int(self.declare_parameter(
            'edge_bleeding_mm', 80).value)
        self.depth_border_px = int(self.declare_parameter(
            'depth_border_px', 12).value)
        self.edge_bleed_dilate_px = int(self.declare_parameter(
            'edge_bleed_dilate_px', 1).value)
        self.stream_stall_timeout_sec = float(self.declare_parameter(
            'stream_stall_timeout_sec', 3.0).value)
        self._validate_parameters()

        # Reliable also serves best-effort readers, and matches Humble's
        # standard depth_image_proc subscriber without a photo-mode override.
        output_qos = QoSProfile(depth=4) if self.declare_parameter(
            'reliable_output', False).value else qos_profile_sensor_data
        self.rgb_publisher = self.create_publisher(
            Image, self.rgb_topic, output_qos)
        self.depth_publisher = self.create_publisher(
            Image, self.depth_topic, output_qos)
        self.camera_info_publisher = self.create_publisher(
            CameraInfo, self.camera_info_topic, output_qos)
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, self.diagnostics_topic, 10)
        self.pairer = TimestampPairer(
            self.max_pair_delta_ms * 0.001,
            max_queue_size=self.pair_queue_size,
        )
        self.rgb_received = 0
        self.depth_received = 0
        self.paired_count = 0
        self.publish_failures = 0
        self.last_pair_delta_ms = 0.0
        self.last_reprojection_ms = 0.0
        self.last_valid_ratio_raw = 0.0
        self.last_valid_ratio_aligned = 0.0
        self._last_diagnostic_mismatch_drops = 0
        self._start_pipeline()
        self.last_packet_monotonic = time.monotonic()
        self.create_timer(0.005, self._poll_queues)
        self.create_timer(0.5, self._check_stream_health)
        self.create_timer(1.0, self._publish_diagnostics)
        self.get_logger().info(
            'OAK USB2 RGB-D ready: %dx%d RGB, %dx%d left depth, %.1f FPS'
            % (
                self.rgb_width,
                self.rgb_height,
                self.depth_width,
                self.depth_height,
                self.fps,
            ))

    def _validate_parameters(self) -> None:
        dimensions = (
            self.rgb_width,
            self.rgb_height,
            self.depth_width,
            self.depth_height,
        )
        if any(value <= 0 for value in dimensions):
            raise ValueError('RGB and depth dimensions must be positive')
        if not self.frame_id or self.frame_id.startswith('/'):
            raise ValueError('frame_id must be non-empty and must not start with /')
        if self.fps <= 0.0 or self.fps > 30.0:
            raise ValueError('fps must be in (0, 30]')
        if self.max_pair_delta_ms < 0.0 or self.max_pair_delta_ms > 1000.0:
            raise ValueError('max_pair_delta_ms must be in [0, 1000]')
        if self.pair_queue_size < 2 or self.pair_queue_size > 100:
            raise ValueError('pair_queue_size must be in [2, 100]')
        if self.min_depth_mm < 1 or self.max_depth_mm <= self.min_depth_mm:
            raise ValueError('invalid depth range')
        if self.edge_bleeding_mm < 0:
            raise ValueError('edge_bleeding_mm must be >= 0')
        if self.depth_border_px < 0:
            raise ValueError('depth_border_px must be >= 0')
        if self.edge_bleed_dilate_px < 0:
            raise ValueError('edge_bleed_dilate_px must be >= 0')
        if self.stream_stall_timeout_sec <= 0.0:
            raise ValueError('stream_stall_timeout_sec must be positive')

    def _apply_stereo_tuning(self, stereo) -> None:
        dai = self._dai
        stereo.setRectification(True)
        stereo.setExtendedDisparity(False)
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(True)
        config = stereo.initialConfig
        config.setLeftRightCheckThreshold(self.lr_check_threshold)
        config.setConfidenceThreshold(self.confidence_threshold)
        config.setMedianFilter(dai.MedianFilter.MEDIAN_OFF)
        if self.bilateral_sigma > 0:
            config.setBilateralFilterSigma(self.bilateral_sigma)
        config.setSubpixelFractionalBits(self.subpixel_fractional_bits)
        config.algorithmControl.enableSubpixel = True
        config.algorithmControl.enableLeftRightCheck = True
        config.algorithmControl.leftRightCheckThreshold = self.lr_check_threshold
        config.algorithmControl.subpixelFractionalBits = (
            self.subpixel_fractional_bits)
        config.censusTransform.threshold = self.census_threshold
        config.censusTransform.noiseThresholdScale = self.census_noise_scale
        config.censusTransform.enableMeanMode = True
        post = config.postProcessing
        post.holeFilling.enable = False
        post.spatialFilter.enable = False
        post.temporalFilter.enable = False
        post.adaptiveMedianFilter.enable = False
        post.decimationFilter.decimationFactor = 1
        post.speckleFilter.enable = True
        post.speckleFilter.speckleRange = self.speckle_range
        post.speckleFilter.differenceThreshold = (
            self.speckle_difference_threshold)
        post.thresholdFilter.minRange = self.min_depth_mm
        post.thresholdFilter.maxRange = self.max_depth_mm

    def _start_pipeline(self) -> None:
        sdk_path = str(self.declare_parameter('depthai_python_path', '').value)
        if sdk_path:
            sdk_path = str(Path(sdk_path).expanduser().resolve(strict=True))
            loaded = sys.modules.get('depthai')
            if loaded and Path(loaded.__file__).resolve().parent != Path(sdk_path):
                raise RuntimeError('A different DepthAI runtime is already loaded')
            sys.path.insert(0, sdk_path)
        import depthai as dai

        self._device_aligned_depth = False
        self._dai = dai
        if dai.__version__.split('.')[0] == '2':
            self._start_pipeline_v2(dai)
            return

        self._dai = dai
        device = dai.Device(maxUsbSpeed=dai.UsbSpeed.HIGH)
        self.pipeline = dai.Pipeline(device)
        color = self.pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_A)
        left = self.pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_B)
        right = self.pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_C)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        self._apply_stereo_tuning(stereo)
        color_output = color.requestOutput(
            (self.rgb_width, self.rgb_height),
            type=dai.ImgFrame.Type.BGR888p,
            resizeMode=dai.ImgResizeMode.CROP,
            fps=self.fps,
            enableUndistortion=True,
        )
        left.requestOutput(
            (self.depth_width, self.depth_height), fps=self.fps).link(stereo.left)
        right.requestOutput(
            (self.depth_width, self.depth_height), fps=self.fps).link(stereo.right)
        self.rgb_queue = color_output.createOutputQueue(
            maxSize=self.pair_queue_size, blocking=False)
        self.depth_queue = stereo.depth.createOutputQueue(
            maxSize=self.pair_queue_size, blocking=False)
        self.pipeline.start()
        self.device = self.pipeline.getDefaultDevice()
        self.device.setMaxReconnectionAttempts(0)
        speed = self.device.getUsbSpeed()
        if speed != dai.UsbSpeed.HIGH:
            self.pipeline.stop()
            raise RuntimeError(f'OAK did not open in forced USB2 HIGH mode: {speed}')
        calibration_handler = self.device.readCalibration()
        rgb_matrix = calibration_handler.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_A,
            self.rgb_width,
            self.rgb_height,
            keepAspectRatio=True,
        )
        depth_matrix = calibration_handler.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_B,
            self.depth_width,
            self.depth_height,
            keepAspectRatio=True,
        )
        transform = np.asarray(
            calibration_handler.getCameraExtrinsics(
                dai.CameraBoardSocket.CAM_B,
                dai.CameraBoardSocket.CAM_A,
                useSpecTranslation=False,
            ),
            dtype=np.float64,
        )
        transform[:3, 3] *= 0.01
        self.calibration = StereoCalibration(
            rgb_size=(self.rgb_width, self.rgb_height),
            depth_size=(self.depth_width, self.depth_height),
            rgb_intrinsics=_intrinsics_from_matrix(rgb_matrix),
            depth_intrinsics=_intrinsics_from_matrix(depth_matrix),
            transform_rgb_from_depth=transform,
        )
        self.calibration.validate()
        self.usb_speed = str(speed)

    def _start_pipeline_v2(self, dai) -> None:
        # OAK-D Lite OV7251 init crashes in the measured 3.8 firmware.
        # An explicit per-camera SDK path avoids replacing the global runtime.
        import cv2

        if (self.depth_width, self.depth_height) != (640, 480):
            raise ValueError('The v2 Lite profile requires native OV7251 640x480')
        self.pipeline = dai.Pipeline()
        color = self.pipeline.create(dai.node.ColorCamera)
        color.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        # Full IMX214 sensor geometry matches EEPROM intrinsics before cropping.
        color.setResolution(dai.ColorCameraProperties.SensorResolution.THE_13_MP)
        color.setPreviewSize(self.rgb_width, self.rgb_height)
        color.setPreviewKeepAspectRatio(True)
        color.setInterleaved(False)
        color.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        color.setFps(self.fps)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(False)
        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        stereo.setOutputSize(self.rgb_width, self.rgb_height)
        stereo.setOutputKeepAspectRatio(True)
        for socket, target in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                               (dai.CameraBoardSocket.CAM_C, stereo.right)):
            mono = self.pipeline.create(dai.node.MonoCamera)
            mono.setBoardSocket(socket)
            mono.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
            mono.setFps(self.fps)
            mono.out.link(target)
        for name, output in (('rgb', color.preview), ('depth', stereo.depth)):
            xout = self.pipeline.create(dai.node.XLinkOut)
            xout.setStreamName(name)
            output.link(xout.input)
        self.device = dai.Device(
            version=dai.OpenVINO.Version.VERSION_2022_1,
            maxUsbSpeed=dai.UsbSpeed.HIGH)
        if self.device.getUsbSpeed() != dai.UsbSpeed.HIGH:
            self.device.close()
            raise RuntimeError('The v2 capture profile requires USB HIGH')
        calibration = self.device.readCalibration()
        rgb_matrix = np.asarray(calibration.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_A, self.rgb_width, self.rgb_height,
            keepAspectRatio=True), dtype=np.float64)
        depth_matrix = calibration.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_B, self.depth_width, self.depth_height)
        transform = np.asarray(calibration.getCameraExtrinsics(
            dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_A,
            useSpecTranslation=False), dtype=np.float64)
        transform[:3, 3] *= 0.01
        self.calibration = StereoCalibration(
            rgb_size=(self.rgb_width, self.rgb_height),
            depth_size=(self.depth_width, self.depth_height),
            rgb_intrinsics=_intrinsics_from_matrix(rgb_matrix),
            depth_intrinsics=_intrinsics_from_matrix(depth_matrix),
            transform_rgb_from_depth=transform)
        self.calibration.validate()
        self._rgb_rectify_maps = cv2.initUndistortRectifyMap(
            rgb_matrix, np.asarray(calibration.getDistortionCoefficients(
                dai.CameraBoardSocket.CAM_A)), np.eye(3), rgb_matrix,
            (self.rgb_width, self.rgb_height), cv2.CV_32FC1)
        self.device.startPipeline(self.pipeline)
        self.rgb_queue = self.device.getOutputQueue(
            name='rgb', maxSize=self.pair_queue_size, blocking=False)
        self.depth_queue = self.device.getOutputQueue(
            name='depth', maxSize=self.pair_queue_size, blocking=False)
        self._device_aligned_depth = True
        self.usb_speed = str(self.device.getUsbSpeed())
        self.get_logger().info(
            'OAK Lite compatibility profile: DepthAI %s; device RGB alignment'
            % dai.__version__)

    @staticmethod
    def _packet_timestamp(packet) -> float:
        return float(packet.getTimestamp().total_seconds())

    def _poll_queues(self) -> None:
        try:
            for _ in range(self.pair_queue_size):
                packet = self.rgb_queue.tryGet()
                if packet is None:
                    break
                self.last_packet_monotonic = time.monotonic()
                self.rgb_received += 1
                self._publish_pairs(self.pairer.add_rgb(
                    self._packet_timestamp(packet), packet))
            for _ in range(self.pair_queue_size):
                packet = self.depth_queue.tryGet()
                if packet is None:
                    break
                self.last_packet_monotonic = time.monotonic()
                self.depth_received += 1
                self._publish_pairs(self.pairer.add_depth(
                    self._packet_timestamp(packet), packet))
        except Exception as error:
            self.publish_failures += 1
            self.get_logger().error(f'RGB-D poll/publish failed: {error}')

    def _check_stream_health(self) -> None:
        stalled_seconds = time.monotonic() - self.last_packet_monotonic
        if stalled_seconds <= self.stream_stall_timeout_sec:
            return
        self.get_logger().fatal(
            'OAK stream stalled for %.3fs; power-cycle the camera before restart'
            % stalled_seconds)
        os._exit(2)

    def _publish_pairs(self, pairs) -> None:
        for pair in pairs:
            self._publish_pair(pair)

    def _publish_pair(self, pair) -> None:
        bgr = np.ascontiguousarray(pair.rgb.payload.getCvFrame(), dtype=np.uint8)
        if self._device_aligned_depth:
            import cv2
            bgr = cv2.remap(bgr, *self._rgb_rectify_maps, cv2.INTER_LINEAR)
        raw_depth = sanitize_depth_mm(
            pair.depth.payload.getFrame(),
            min_depth_mm=self.min_depth_mm,
            max_depth_mm=self.max_depth_mm,
        )
        raw_depth = filter_depth_edge_bleeding(
            raw_depth,
            max_step_mm=self.edge_bleeding_mm,
            border_px=self.depth_border_px,
            dilate_px=self.edge_bleed_dilate_px,
        )
        started = time.perf_counter()
        aligned_depth = raw_depth if self._device_aligned_depth else reproject_depth_to_rgb(
            raw_depth,
            self.calibration,
            output_size=(self.rgb_width, self.rgb_height),
        )
        aligned_depth = filter_depth_edge_bleeding(
            aligned_depth,
            max_step_mm=self.edge_bleeding_mm,
            border_px=self.depth_border_px,
            dilate_px=self.edge_bleed_dilate_px,
        )
        self.last_reprojection_ms = (
            time.perf_counter() - started) * 1000.0
        stamp_ns = acquisition_stamp_to_ros_nanoseconds(
            packet_clock_seconds=pair.rgb.timestamp_seconds,
            depthai_clock_now_seconds=self._dai.Clock.now().total_seconds(),
            ros_clock_now_ns=self.get_clock().now().nanoseconds,
        )
        header = Header()
        header.stamp.sec = stamp_ns // 1_000_000_000
        header.stamp.nanosec = stamp_ns % 1_000_000_000
        header.frame_id = self.frame_id
        self.rgb_publisher.publish(self._rgb_message(bgr, header))
        self.depth_publisher.publish(self._depth_message(aligned_depth, header))
        self.camera_info_publisher.publish(self._camera_info(header))
        self.paired_count += 1
        self.last_pair_delta_ms = pair.delta_seconds * 1000.0
        self.last_valid_ratio_raw = (
            float(np.count_nonzero(raw_depth)) / raw_depth.size)
        self.last_valid_ratio_aligned = (
            float(np.count_nonzero(aligned_depth)) / aligned_depth.size)

    @staticmethod
    def _rgb_message(bgr: np.ndarray, header: Header) -> Image:
        message = Image()
        message.header = header
        message.height = int(bgr.shape[0])
        message.width = int(bgr.shape[1])
        message.encoding = 'bgr8'
        message.is_bigendian = False
        message.step = message.width * 3
        message.data = array('B', bgr.tobytes())
        return message

    @staticmethod
    def _depth_message(depth: np.ndarray, header: Header) -> Image:
        message = Image()
        message.header = header
        message.height = int(depth.shape[0])
        message.width = int(depth.shape[1])
        message.encoding = '16UC1'
        message.is_bigendian = False
        message.step = message.width * 2
        message.data = array('B', np.ascontiguousarray(depth, dtype=np.uint16).tobytes())
        return message

    def _camera_info(self, header: Header) -> CameraInfo:
        intrinsics = self.calibration.rgb_intrinsics
        message = CameraInfo()
        message.header = header
        message.width = self.rgb_width
        message.height = self.rgb_height
        message.distortion_model = 'plumb_bob'
        message.d = [0.0] * 5
        message.k = [
            intrinsics.fx, 0.0, intrinsics.cx,
            0.0, intrinsics.fy, intrinsics.cy,
            0.0, 0.0, 1.0,
        ]
        message.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        message.p = [
            intrinsics.fx, 0.0, intrinsics.cx, 0.0,
            0.0, intrinsics.fy, intrinsics.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return message

    def _publish_diagnostics(self) -> None:
        mismatch_drops = (
            self.pairer.rgb_mismatch_drops
            + self.pairer.depth_mismatch_drops
        )
        recent_mismatch_drops = (
            mismatch_drops - self._last_diagnostic_mismatch_drops)
        self._last_diagnostic_mismatch_drops = mismatch_drops
        status = DiagnosticStatus()
        status.name = 'washbot_sight/oak_usb2_rgbd'
        if self.publish_failures:
            status.level = DiagnosticStatus.ERROR
            status.message = 'PUBLISH_FAILURE'
        elif recent_mismatch_drops:
            status.level = DiagnosticStatus.WARN
            status.message = 'PAIRING_DROPS'
        elif self.paired_count == 0:
            status.level = DiagnosticStatus.WARN
            status.message = 'WAITING_FOR_PAIR'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'OK'
        values = {
            'usb_speed': self.usb_speed,
            'depthai_version': self._dai.__version__,
            'alignment_backend': 'device' if self._device_aligned_depth else 'host',
            'rgb_received': self.rgb_received,
            'depth_received': self.depth_received,
            'paired_count': self.paired_count,
            'rgb_mismatch_drops': self.pairer.rgb_mismatch_drops,
            'depth_mismatch_drops': self.pairer.depth_mismatch_drops,
            'rgb_overflow_drops': self.pairer.rgb_overflow_drops,
            'depth_overflow_drops': self.pairer.depth_overflow_drops,
            'pending_rgb': self.pairer.pending_rgb,
            'pending_depth': self.pairer.pending_depth,
            'publish_failures': self.publish_failures,
            'last_pair_delta_ms': f'{self.last_pair_delta_ms:.3f}',
            'last_reprojection_ms': f'{self.last_reprojection_ms:.3f}',
            'last_valid_ratio_raw': f'{self.last_valid_ratio_raw:.6f}',
            'last_valid_ratio_aligned': f'{self.last_valid_ratio_aligned:.6f}',
        }
        status.values = [
            KeyValue(key=str(key), value=str(value))
            for key, value in values.items()
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diagnostics_publisher.publish(message)

def main(args=None):
    rclpy.init(args=args)
    node = OakUsb2RgbdNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        os._exit(0)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
