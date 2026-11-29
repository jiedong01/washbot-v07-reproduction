import queue

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped

from washbot_sight.geometry.camera_geometry import CameraIntrinsics
from washbot_sight.geometry.frame_context import PreprocessMetadata
from washbot_sight.geometry.part_cloud_extractor import (
    PartCloudDrop,
    PartCloudExtractorConfig,
    PartTaggedCloudExtractor,
)
from washbot_sight.geometry.voxel_cloud_accumulator import VoxelCloudAccumulator


LABELS = [
    'background', 'foreground', 'plate', 'wheel',
    'front_window', 'back_window', 'side_window', 'door',
]


def test_part_extractor_wheel_centroid():
    mask = np.zeros((640, 640), dtype=np.uint8)
    mask[320:360, 300:340] = 3
    depth = np.zeros((640, 640), dtype=np.uint16)
    depth[320:360, 300:340] = 10_000
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'camera_optical'
    transform.transform.rotation.w = 1.0

    extractor = PartTaggedCloudExtractor(
        PartCloudExtractorConfig(
            part_class_ids=(3,),
            sample_stride_px=4,
            min_part_pixels=50,
            min_part_points=5,
        ),
        LABELS,
    )
    result = extractor.extract(
        mask=mask,
        bgr=np.zeros((640, 640, 3), dtype=np.uint8),
        depth=depth,
        depth_encoding='16UC1',
        intrinsics=CameraIntrinsics(640, 640, 100.0, 100.0, 320.0, 320.0),
        preprocess=PreprocessMetadata.from_sizes(640, 640, 640, 640, 'stretch'),
        transform_map_camera=transform,
        image_stamp_ns=1,
        depth_stamp_ns=1,
        image_frame='camera_optical',
        depth_frame='camera_optical',
        camera_info_frame='camera_optical',
        depth_aligned_to_rgb=True,
        map_frame='map',
    )
    assert 'wheel' in result.parts
    assert result.parts['wheel'].centroid_map[2] == pytest.approx(10.0, abs=0.5)


def test_fusion_point_count_monotonic():
    acc = VoxelCloudAccumulator(voxel_size_m=0.05)
    for offset in (0.0, 0.20, 0.40):
        points = np.array([[offset + 0.02, 0.02, 0.02]], dtype=np.float64)
        acc.update(points, np.array([[1, 2, 3]], dtype=np.uint8), np.array([3], dtype=np.uint8))
        total = len(acc.to_arrays()[0])
        assert total >= 1
    assert len(acc) == 3


def test_fifo_queue_accepts_until_full():
    q: queue.Queue[int] = queue.Queue(maxsize=3)
    q.put(1)
    q.put(2)
    assert q.qsize() == 2
    q.put(3)
    with pytest.raises(queue.Full):
        q.put(4, block=False)
