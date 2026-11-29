"""Opt-in real OAK + SegFormer BPU mask/metric-point static audit.

The tool deliberately stops before a ground footprint because the real optical
frame name and camera-to-ground plane are not calibrated. It publishes nothing.

Default model is SegFormer-B2 merged8 640x640. Override with
WASHBOT_SIGHT_BPU_MODEL / WASHBOT_SIGHT_INPUT_WIDTH / WASHBOT_SIGHT_INPUT_HEIGHT
/ WASHBOT_SIGHT_NUM_CLASSES.
"""

from __future__ import annotations

from datetime import timedelta
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from .camera_geometry import (
    CameraIntrinsics,
    project_pixels_to_camera,
    robust_depth_for_pixels,
)
from .frame_context import acquisition_stamp_to_ros_nanoseconds


_PACKAGE_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = _PACKAGE_ROOT / 'models' / 'bpu' / 'merged8_b2_6_640_bayese_v2.bin'


def _mask_from_output(
    output, properties, *, num_classes: int, height: int, width: int,
) -> np.ndarray:
    logits = np.array(output.buffer, copy=True)
    layout = str(getattr(properties, 'layout', 'NCHW')).upper()
    if np.issubdtype(logits.dtype, np.integer):
        scales = np.asarray(getattr(properties, 'scale_data', []), dtype=np.float32)
        if scales.size == 0:
            raise RuntimeError('integer BPU output has no quantization scale')
        if scales.size == 1:
            logits = logits.astype(np.float32) * scales.item()
        else:
            axis = 3 if layout == 'NHWC' else 1
            shape = [1] * logits.ndim
            shape[axis] = scales.size
            logits = logits.astype(np.float32) * scales.reshape(shape)
    if logits.ndim == 4:
        logits = logits[0]
    class_axis = 2 if layout == 'NHWC' else 0
    if logits.ndim != 3 or logits.shape[class_axis] != num_classes:
        raise RuntimeError(
            f'unexpected output shape/layout for C={num_classes}: '
            f'{logits.shape} {layout}')
    mask = np.argmax(logits, axis=class_axis).astype(np.uint8)
    if mask.shape != (height, width):
        mask = cv2.resize(mask, (width, height), interpolation=cv2.INTER_NEAREST)
    return mask


def main(args=None):
    if os.environ.get('WASHBOT_ALLOW_STATIC_OAK_TEST') != '1':
        raise RuntimeError('static OAK test requires explicit opt-in')
    import depthai as dai
    from hobot_dnn import pyeasy_dnn as dnn

    model_path = Path(os.environ.get('WASHBOT_SIGHT_BPU_MODEL', str(DEFAULT_MODEL)))
    if not model_path.is_file():
        raise RuntimeError(f'SegFormer BPU model not found: {model_path}')
    models = dnn.load(str(model_path))
    if len(models) != 1:
        raise RuntimeError(f'expected one BPU model, found {len(models)}')
    model = models[0]
    if len(model.inputs) != 1 or len(model.outputs) != 1:
        raise RuntimeError('expected one BPU input/output')

    width = int(os.environ.get('WASHBOT_SIGHT_INPUT_WIDTH', '640'))
    height = int(os.environ.get('WASHBOT_SIGHT_INPUT_HEIGHT', '640'))
    num_classes = int(os.environ.get('WASHBOT_SIGHT_NUM_CLASSES', '8'))
    fps = 15.0
    pipeline = dai.Pipeline()
    color = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
    left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
    stereo = pipeline.create(dai.node.StereoDepth)
    sync = pipeline.create(dai.node.Sync)
    sync.setSyncThreshold(timedelta(milliseconds=20))
    stereo.setLeftRightCheck(True)
    color_output = color.requestOutput(
        (width, height), type=dai.ImgFrame.Type.BGR888p,
        resizeMode=dai.ImgResizeMode.CROP, fps=fps, enableUndistortion=True)
    left.requestOutput((640, 400), fps=fps).link(stereo.left)
    right.requestOutput((640, 400), fps=fps).link(stereo.right)
    color_output.link(stereo.inputAlignTo)
    color_output.link(sync.inputs['rgb'])
    stereo.depth.link(sync.inputs['depth_aligned'])
    queue = sync.out.createOutputQueue(maxSize=4, blocking=True)

    records = []
    with pipeline:
        pipeline.start()
        calibration = pipeline.getDefaultDevice().readCalibration()
        matrix = calibration.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_A, width, height, keepAspectRatio=True)
        intrinsics = CameraIntrinsics(
            width, height,
            float(matrix[0][0]), float(matrix[1][1]),
            float(matrix[0][2]), float(matrix[1][2]))
        accepted = 0
        stale_context_drops = 0
        deadline = time.monotonic() + 40.0
        while len(records) < 5 and time.monotonic() < deadline:
            group = queue.get()
            rgb_packet = group['rgb']
            depth_packet = group['depth_aligned']
            # Lock acquisition time before inference. The BPU completion time
            # must never overwrite or age out the source image timestamp.
            packet_seconds = rgb_packet.getTimestamp().total_seconds()
            depthai_now_seconds = dai.Clock.now().total_seconds()
            packet_age_seconds = depthai_now_seconds - packet_seconds
            if packet_age_seconds > 1.0:
                stale_context_drops += 1
                continue
            mapped_stamp_ns = acquisition_stamp_to_ros_nanoseconds(
                packet_clock_seconds=packet_seconds,
                depthai_clock_now_seconds=depthai_now_seconds,
                ros_clock_now_ns=time.time_ns(),
            )
            bgr = rgb_packet.getCvFrame()
            depth = depth_packet.getFrame()
            rgb = np.ascontiguousarray(
                np.expand_dims(bgr[:, :, ::-1], axis=0), dtype=np.uint8)
            started = time.perf_counter()
            outputs = model.forward(rgb)
            inference_ms = (time.perf_counter() - started) * 1000.0
            mask = _mask_from_output(
                outputs[0], model.outputs[0].properties,
                num_classes=num_classes, height=height, width=width)
            vehicle = mask != 0
            y, x = np.nonzero(vehicle)
            sample_keep = (x % 8 == 0) & (y % 8 == 0)
            uv = np.column_stack((x[sample_keep], y[sample_keep])).astype(np.float64)
            depth_valid, median_depths, _, _ = robust_depth_for_pixels(
                depth,
                uv,
                scale_to_m=0.001,
                window_radius=2,
                min_valid_samples=3,
                min_depth_m=0.3,
                max_depth_m=15.0,
                max_mad_m=0.2,
            )
            metric = project_pixels_to_camera(
                uv[depth_valid], median_depths[depth_valid], intrinsics) \
                if np.count_nonzero(depth_valid) else np.empty((0, 3))
            if accepted >= 3:
                records.append({
                    'sequence': int(rgb_packet.getSequenceNum()),
                    'source_stamp_ns': mapped_stamp_ns,
                    'rgb_depth_dt_ms': abs(
                        packet_seconds - depth_packet.getTimestamp().total_seconds()) * 1000.0,
                    'inference_ms': inference_ms,
                    'vehicle_pixels_non_background_union': int(np.count_nonzero(vehicle)),
                    'sampled_pixels': len(uv),
                    'valid_metric_points': len(metric),
                    'valid_metric_ratio': len(metric) / max(len(uv), 1),
                    'class_ids_present': [int(value) for value in np.unique(mask)],
                })
            accepted += 1
        if len(records) < 5:
            raise RuntimeError(
                f'only collected {len(records)}/5 fresh inference contexts')
    vehicle_detected = any(
        record['vehicle_pixels_non_background_union'] > 0 for record in records)
    metric_surface_status = (
        'NOT_TESTED' if not vehicle_detected else (
            'PASS_REAL_CAMERA_STATIC'
            if any(record['valid_metric_points'] >= 3 for record in records)
            else 'BLOCKED_BY_DEPTH'))
    result = {
        'rgbd_status': 'PASS_REAL_CAMERA_STATIC',
        'mask_status': 'PASS_REAL_CAMERA_STATIC',
        'scene_a_no_vehicle_behavior_status': (
            'PASS_REAL_CAMERA_STATIC' if not vehicle_detected else 'NOT_TESTED'),
        'metric_surface_points_status': metric_surface_status,
        'vehicle_ground_footprint_status': 'BLOCKED_BY_CALIBRATION',
        'polygon_status': 'NOT_TESTED',
        'drop_reason': 'NO_VEHICLE_MASK' if not vehicle_detected else 'NO_GROUND_PLANE',
        'frame': 'UNASSIGNED_TEST_CAMERA_FRAME',
        'model_path': str(model_path),
        'model_classes': (
            f'0 background; 1..{num_classes - 1} SegFormer-B2 merged8 union '
            f'(C={num_classes})'),
        'intrinsics': matrix,
        'records': records,
        'stale_context_drops': stale_context_drops,
        'publishes_ros_or_motion': False,
    }
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
