"""Opt-in, static-only OAK RGB-D alignment/calibration preflight.

This tool never runs a model or publishes ROS/motion topics. It is intentionally
separate from acceptance so a shared camera cannot be silently seized.
"""

from __future__ import annotations

from datetime import timedelta
import json
import os
import time

import numpy as np


def main(args=None):
    if os.environ.get('WASHBOT_ALLOW_STATIC_OAK_TEST') != '1':
        raise RuntimeError(
            'set WASHBOT_ALLOW_STATIC_OAK_TEST=1 only after confirming OAK is idle')
    import depthai as dai

    width = 640
    height = 640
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
        (width, height),
        type=dai.ImgFrame.Type.BGR888p,
        resizeMode=dai.ImgResizeMode.CROP,
        fps=fps,
        enableUndistortion=True,
    )
    left.requestOutput((640, 400), fps=fps).link(stereo.left)
    right.requestOutput((640, 400), fps=fps).link(stereo.right)
    color_output.link(stereo.inputAlignTo)
    color_output.link(sync.inputs['rgb'])
    stereo.depth.link(sync.inputs['depth_aligned'])
    queue = sync.out.createOutputQueue(maxSize=4, blocking=True)

    with pipeline:
        pipeline.start()
        device = pipeline.getDefaultDevice()
        calibration = device.readCalibration()
        if not calibration.hasCameraCalibration(dai.CameraBoardSocket.CAM_A):
            raise RuntimeError('OAK CAM_A has no compatible EEPROM calibration')
        intrinsics = calibration.getCameraIntrinsics(
            dai.CameraBoardSocket.CAM_A, width, height, keepAspectRatio=True)
        samples = []
        deadline = time.monotonic() + 15.0
        while len(samples) < 10 and time.monotonic() < deadline:
            group = queue.get()
            rgb = group['rgb']
            depth = group['depth_aligned']
            rgb_array = rgb.getCvFrame()
            depth_array = depth.getFrame()
            dt_ms = abs(
                rgb.getTimestamp().total_seconds()
                - depth.getTimestamp().total_seconds()) * 1000.0
            samples.append({
                'rgb_shape': list(rgb_array.shape),
                'depth_shape': list(depth_array.shape),
                'rgb_sequence': int(rgb.getSequenceNum()),
                'depth_sequence': int(depth.getSequenceNum()),
                'dt_ms': dt_ms,
                'valid_depth_ratio': float(np.count_nonzero(depth_array)) / depth_array.size,
                'rgb_transform_valid': bool(rgb.validateTransformations()),
                'depth_transform_valid': bool(depth.validateTransformations()),
            })
        if len(samples) < 10:
            raise RuntimeError(f'only received {len(samples)}/10 synchronized groups')
        result = {
            'status': 'PASS_REAL_CAMERA_STATIC',
            'depthai_version': dai.__version__,
            'frame': 'UNASSIGNED_TEST_CAMERA_FRAME',
            'rgb_resolution': [width, height],
            'depth_resolution': samples[-1]['depth_shape'],
            'depth_unit': 'millimeter (StereoDepth RAW16 default)',
            'invalid_depth': 0,
            'intrinsics': intrinsics,
            'max_rgb_depth_dt_ms': max(item['dt_ms'] for item in samples),
            'samples': samples,
            'model_or_polygon_tested': False,
        }
        print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
