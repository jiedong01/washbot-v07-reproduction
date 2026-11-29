import math

import numpy as np
import pytest

from washbot_sight.geometry.camera_geometry import (
    CameraIntrinsics,
    depth_scale_for_encoding,
    project_pixels_to_camera,
    robust_depth_at,
    robust_depth_for_pixels,
)


def test_depth_encoding_units_are_explicit():
    assert depth_scale_for_encoding('16UC1') == pytest.approx(0.001)
    assert depth_scale_for_encoding('32FC1') == pytest.approx(1.0)
    with pytest.raises(ValueError, match='unsupported'):
        depth_scale_for_encoding('8UC1')


@pytest.mark.parametrize(
    'uv,depth,expected',
    [
        ((320.0, 240.0), 2.0, (0.0, 0.0, 2.0)),
        ((220.0, 140.0), 2.0, (-0.4, -0.4, 2.0)),
        ((420.0, 340.0), 4.0, (0.8, 0.8, 4.0)),
    ],
)
def test_known_pinhole_projection(uv, depth, expected):
    intrinsics = CameraIntrinsics(640, 480, 500.0, 500.0, 320.0, 240.0)
    result = project_pixels_to_camera(np.array([uv]), np.array([depth]), intrinsics)
    assert result[0] == pytest.approx(expected)


def test_depth_neighborhood_uses_median_not_wrong_center():
    depth = np.full((5, 5), 2000, dtype=np.uint16)
    depth[2, 2] = 9000
    sample = robust_depth_at(
        depth, 2, 2, scale_to_m=0.001, window_radius=1,
        min_valid_samples=5, min_depth_m=0.3, max_depth_m=10.0,
        max_mad_m=0.2)
    assert sample.valid
    assert sample.depth_m == pytest.approx(2.0)


def test_invalid_depth_values_and_range_are_rejected():
    depth = np.array([
        [0.0, math.nan, math.inf],
        [0.1, 25.0, 0.0],
        [math.nan, 0.0, math.inf],
    ], dtype=np.float32)
    sample = robust_depth_at(
        depth, 1, 1, scale_to_m=1.0, window_radius=1,
        min_valid_samples=1, min_depth_m=0.3, max_depth_m=15.0,
        max_mad_m=0.2)
    assert not sample.valid
    assert sample.valid_count == 0


def test_depth_window_requires_enough_valid_samples():
    depth = np.zeros((5, 5), dtype=np.uint16)
    depth[2, 2] = 1000
    sample = robust_depth_at(
        depth, 2, 2, scale_to_m=0.001, window_radius=1,
        min_valid_samples=3, min_depth_m=0.3, max_depth_m=15.0,
        max_mad_m=0.2)
    assert not sample.valid
    assert sample.valid_count == 1


def test_vectorized_depth_matches_scalar_median_and_invalid_rules():
    depth = np.full((7, 7), 2000, dtype=np.uint16)
    depth[3, 3] = 9000
    depth[0:3, 0:3] = 0
    valid, medians, counts, mads = robust_depth_for_pixels(
        depth,
        np.array([[3.0, 3.0], [0.0, 0.0]]),
        scale_to_m=0.001,
        window_radius=1,
        min_valid_samples=5,
        min_depth_m=0.3,
        max_depth_m=10.0,
        max_mad_m=0.2,
    )
    assert valid.tolist() == [True, False]
    assert medians[0] == pytest.approx(2.0)
    assert counts.tolist() == [8, 0]
    assert mads[0] == pytest.approx(0.0)
