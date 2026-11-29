import numpy as np
import pytest

from washbot_sight.geometry.voxel_cloud_accumulator import VoxelCloudAccumulator


def test_majority_vote_tag_in_same_voxel():
    acc = VoxelCloudAccumulator(voxel_size_m=0.05)
    points_a = np.array([[0.02, 0.02, 0.02]], dtype=np.float64)
    points_b = np.array([[0.03, 0.01, 0.04]], dtype=np.float64)
    acc.update(points_a, np.array([[255, 0, 0]], dtype=np.uint8), np.array([3], dtype=np.uint8))
    acc.update(points_b, np.array([[0, 255, 0]], dtype=np.uint8), np.array([7], dtype=np.uint8))
    acc.update(points_b, np.array([[0, 255, 0]], dtype=np.uint8), np.array([7], dtype=np.uint8))
    points, colors, tags = acc.to_arrays()
    assert len(points) == 1
    assert int(tags[0]) == 7


def test_accumulator_grows_with_new_voxels():
    acc = VoxelCloudAccumulator(voxel_size_m=0.05)
    acc.update(
        np.array([[0.02, 0.02, 0.02], [0.20, 0.20, 0.20]], dtype=np.float64),
        np.array([[10, 10, 10], [20, 20, 20]], dtype=np.uint8),
        np.array([3, 4], dtype=np.uint8),
    )
    assert len(acc) == 2
    points, _, tags = acc.to_arrays()
    assert len(points) == 2
    assert set(tags.tolist()) == {3, 4}


def test_clear_resets_accumulator():
    acc = VoxelCloudAccumulator(voxel_size_m=0.05)
    acc.update(
        np.array([[0.02, 0.02, 0.02]], dtype=np.float64),
        np.array([[1, 2, 3]], dtype=np.uint8),
        np.array([2], dtype=np.uint8),
    )
    acc.clear()
    points, colors, tags = acc.to_arrays()
    assert len(points) == 0
    assert len(colors) == 0
    assert len(tags) == 0
