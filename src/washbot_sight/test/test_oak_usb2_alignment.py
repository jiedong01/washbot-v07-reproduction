from pathlib import Path

import numpy as np
import pytest

from washbot_sight.geometry.oak_usb2_alignment import (
    Intrinsics,
    StereoCalibration,
    TimestampPairer,
    filter_depth_edge_bleeding,
    reproject_depth_to_rgb,
    sanitize_depth_mm,
)


PACKAGE = Path(__file__).resolve().parents[1]


def calibration(
    *,
    size=(4, 3),
    depth_intrinsics=None,
    rgb_intrinsics=None,
    transform=None,
):
    return StereoCalibration(
        rgb_size=size,
        depth_size=size,
        depth_intrinsics=depth_intrinsics or Intrinsics(100.0, 100.0, 1.5, 1.0),
        rgb_intrinsics=rgb_intrinsics or Intrinsics(100.0, 100.0, 1.5, 1.0),
        transform_rgb_from_depth=(
            np.eye(4, dtype=np.float64) if transform is None else transform),
    )


def test_timestamp_pairer_pairs_only_within_tolerance():
    pairer = TimestampPairer[str](0.020, max_queue_size=4)
    assert pairer.add_rgb(1.000, 'rgb-1') == []
    pairs = pairer.add_depth(1.015, 'depth-1')
    assert len(pairs) == 1
    assert pairs[0].rgb.payload == 'rgb-1'
    assert pairs[0].depth.payload == 'depth-1'
    assert pairs[0].delta_seconds == pytest.approx(0.015)


def test_timestamp_pairer_drops_stale_frame_instead_of_reusing_latest():
    pairer = TimestampPairer[str](0.010, max_queue_size=4)
    pairer.add_depth(1.000, 'stale-depth')
    assert pairer.add_rgb(1.050, 'rgb') == []
    assert pairer.depth_mismatch_drops == 1
    pairs = pairer.add_depth(1.055, 'matched-depth')
    assert len(pairs) == 1
    assert pairs[0].depth.payload == 'matched-depth'


def test_timestamp_pairer_bounds_unmatched_queue():
    pairer = TimestampPairer[str](0.010, max_queue_size=2)
    pairer.add_rgb(1.0, 'a')
    pairer.add_rgb(1.1, 'b')
    pairer.add_rgb(1.2, 'c')
    assert pairer.pending_rgb == 2
    assert pairer.rgb_overflow_drops == 1


def test_identity_reprojection_preserves_depth_pixels():
    depth = np.zeros((3, 4), dtype=np.uint16)
    depth[0, 0] = 1000
    depth[1, 2] = 2500
    output = reproject_depth_to_rgb(depth, calibration())
    np.testing.assert_array_equal(output, depth)


def test_reprojection_applies_depth_to_rgb_extrinsics():
    transform = np.eye(4, dtype=np.float64)
    transform[0, 3] = 0.01
    depth = np.zeros((3, 4), dtype=np.uint16)
    depth[1, 1] = 1000
    output = reproject_depth_to_rgb(depth, calibration(transform=transform))
    assert output[1, 2] == 1000
    assert output[1, 1] == 0


def test_reprojection_z_buffer_keeps_nearest_surface():
    intrinsics_depth = Intrinsics(1000.0, 1000.0, 0.0, 0.0)
    intrinsics_rgb = Intrinsics(0.1, 1000.0, 0.0, 0.0)
    depth = np.array([[1000, 2000]], dtype=np.uint16)
    output = reproject_depth_to_rgb(
        depth,
        calibration(
            size=(2, 1),
            depth_intrinsics=intrinsics_depth,
            rgb_intrinsics=intrinsics_rgb,
        ),
    )
    assert output[0, 0] == 1000


def test_sanitize_depth_rejects_invalid_and_out_of_range_values():
    depth = np.array([[0, 199, 200, 8000, 8001, 65535]], dtype=np.uint16)
    output = sanitize_depth_mm(depth, min_depth_mm=200, max_depth_mm=8000)
    np.testing.assert_array_equal(
        output,
        np.array([[0, 0, 200, 8000, 0, 0]], dtype=np.uint16),
    )


def test_filter_depth_edge_bleeding_zeros_discontinuity_and_border():
    depth = np.array(
        [
            [1000, 1000, 1000, 1000, 1000, 1000],
            [1000, 1000, 1000, 3000, 3000, 3000],
            [1000, 1000, 1000, 3000, 3000, 3000],
            [1000, 1000, 1000, 3000, 3000, 3000],
            [1000, 1000, 1000, 3000, 3000, 3000],
            [1000, 1000, 1000, 3000, 3000, 3000],
        ],
        dtype=np.uint16,
    )
    output = filter_depth_edge_bleeding(
        depth, max_step_mm=80, border_px=1, dilate_px=0
    )
    assert output[0, 0] == 0
    assert output[-1, -1] == 0
    assert output[2, 2] == 0
    assert output[2, 3] == 0
    assert output[3, 1] == 1000
    assert output[3, 4] == 3000


def test_filter_depth_edge_bleeding_keeps_smooth_surface():
    depth = np.full((5, 5), 1200, dtype=np.uint16)
    output = filter_depth_edge_bleeding(
        depth, max_step_mm=80, border_px=0, dilate_px=1
    )
    np.testing.assert_array_equal(output, depth)


def test_node_contract_forces_usb2_and_avoids_device_depth_alignment():
    source = (
        PACKAGE / 'washbot_sight' / 'geometry' / 'oak_usb2_rgbd_node.py'
    ).read_text()
    assert 'maxUsbSpeed=dai.UsbSpeed.HIGH' in source
    assert 'inputAlignTo' not in source
    assert 'setDepthAlign' not in source
    assert "'bilateral_sigma', 0" in source
    assert "'speckle_range', 28" in source
    assert 'setMaxReconnectionAttempts(0)' in source
    assert 'stream_stall_timeout_sec' in source
    assert 'os._exit(2)' in source
    assert 'os._exit(0)' in source
    assert 'filter_depth_edge_bleeding' in source
    assert "'edge_bleeding_mm', 80" in source
