"""ARM64 benchmark for geometry only; excludes model inference."""

from __future__ import annotations

import json
import os
import statistics
import time

import numpy as np

from .camera_geometry import CameraIntrinsics
from .extractor import ExtractorConfig, GeometryDrop, VehiclePolygonExtractor
from .footprint import GroundPlane
from .frame_context import PreprocessMetadata


def main(args=None):
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise RuntimeError('benchmark refuses ROS_DOMAIN_ID=0')
    frames = int(os.environ.get('WASHBOT_GEOMETRY_BENCHMARK_FRAMES', '60'))
    mask = np.zeros((640, 640), dtype=np.uint8)
    mask[280:361, 220:421] = 1
    depth = np.zeros((640, 640), dtype=np.uint16)
    depth[278:363, 218:423] = 5000
    extractor = VehiclePolygonExtractor(ExtractorConfig(
        min_component_area_px=500,
        min_contour_area_px=500.0,
        sample_stride_px=4,
        min_metric_points=30,
        min_polygon_area_m2=0.5,
        max_polygon_area_m2=40.0,
    ))
    intrinsics = CameraIntrinsics(640, 640, 200.0, 200.0, 320.0, 320.0)
    preprocess = PreprocessMetadata.from_sizes(640, 640, 640, 640, 'stretch')
    plane = GroundPlane((0.0, 0.0, 1.0), -5.0)
    durations = []
    drops = 0
    for index in range(frames + 3):
        started = time.perf_counter()
        try:
            extractor.extract(
                mask=mask,
                depth=depth,
                depth_encoding='16UC1',
                intrinsics=intrinsics,
                preprocess=preprocess,
                image_stamp_ns=10_000_000_000 + index,
                depth_stamp_ns=10_000_000_000 + index,
                image_frame='test_camera_color_optical_frame',
                depth_frame='test_camera_color_optical_frame',
                camera_info_frame='test_camera_color_optical_frame',
                depth_aligned_to_rgb=True,
                ground_plane=plane,
            )
        except GeometryDrop:
            drops += 1
        elapsed = (time.perf_counter() - started) * 1000.0
        if index >= 3:
            durations.append(elapsed)
    ordered = sorted(durations)
    percentile_index = max(0, int(round(0.95 * (len(ordered) - 1))))
    mean_ms = statistics.mean(durations)
    result = {
        'status': 'PASS_ARM64' if drops == 0 else 'FAIL',
        'frames': frames,
        'drops': drops,
        'drop_rate': drops / (frames + 3),
        'mean_ms': mean_ms,
        'p50_ms': statistics.median(durations),
        'p95_ms': ordered[percentile_index],
        'max_ms': max(durations),
        'input_mask_fps': 1000.0 / mean_ms,
        'polygon_output_fps': (frames - min(drops, frames)) / (
            sum(durations) / 1000.0),
        'model_inference_included': False,
    }
    print(json.dumps(result, indent=2, sort_keys=True))
    if drops:
        raise RuntimeError(f'geometry benchmark dropped {drops} frames')


if __name__ == '__main__':
    main()
