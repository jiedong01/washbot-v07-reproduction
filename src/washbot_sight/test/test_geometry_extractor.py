import numpy as np
import pytest

from washbot_sight.geometry.camera_geometry import CameraIntrinsics
from washbot_sight.geometry.extractor import (
    ExtractorConfig,
    GeometryDrop,
    VehiclePolygonExtractor,
)
from washbot_sight.geometry.footprint import GroundPlane, signed_area
from washbot_sight.geometry.frame_context import PreprocessMetadata


def fixture():
    mask = np.zeros((640, 640), dtype=np.uint8)
    mask[310:331, 296:345] = 1
    mask[20:24, 20:24] = 1
    depth = np.zeros((640, 640), dtype=np.uint16)
    depth[308:333, 294:347] = 10_000
    depth[320, 320] = 14_000
    config = ExtractorConfig(
        vehicle_class_ids=(1,),
        min_component_area_px=100,
        min_contour_area_px=100.0,
        contour_epsilon_px=1.0,
        depth_window_radius_px=1,
        min_depth_window_samples=3,
        sample_stride_px=2,
        min_valid_depth_ratio=0.5,
        min_metric_points=30,
        outlier_grid_cell_m=0.25,
        min_grid_neighbors=2,
        hull_epsilon_m=0.01,
        min_polygon_area_m2=8.5,
        max_polygon_area_m2=10.5,
    )
    common = dict(
        mask=mask,
        depth=depth,
        depth_encoding='16UC1',
        intrinsics=CameraIntrinsics(640, 640, 100.0, 100.0, 320.0, 320.0),
        preprocess=PreprocessMetadata.from_sizes(640, 640, 640, 640, 'stretch'),
        image_stamp_ns=10_000_000_000,
        depth_stamp_ns=10_000_000_000,
        image_frame='test_camera_color_optical_frame',
        depth_frame='test_camera_color_optical_frame',
        camera_info_frame='test_camera_color_optical_frame',
        depth_aligned_to_rgb=True,
        ground_plane=GroundPlane((0.0, 0.0, 1.0), -10.0),
    )
    return VehiclePolygonExtractor(config), common


def test_full_synthetic_mask_to_metric_polygon_and_timestamp():
    extractor, common = fixture()
    result = extractor.extract(**common)
    assert result.stamp_ns == common['image_stamp_ns']
    assert result.frame_id == common['image_frame']
    assert abs(signed_area(result.ground_polygon_uv)) == pytest.approx(9.6, abs=0.1)
    assert np.ptp(result.polygon_xyz[:, 0]) == pytest.approx(4.8, abs=0.1)
    assert np.ptp(result.polygon_xyz[:, 1]) == pytest.approx(2.0, abs=0.1)
    assert result.diagnostics['valid_depth_ratio'] >= 0.9


@pytest.mark.parametrize(
    'change,reason',
    [
        ({'image_stamp_ns': 0}, 'INVALID_TIMESTAMP'),
        ({'depth_stamp_ns': 10_100_000_000}, 'RGB_DEPTH_TIME_MISMATCH'),
        ({'depth_aligned_to_rgb': False}, 'DEPTH_NOT_ALIGNED'),
        ({'depth_frame': 'wrong_frame'}, 'INVALID_FRAME'),
        ({'ground_plane': None}, 'NO_GROUND_PLANE'),
    ],
)
def test_context_quality_gate_drop_reasons(change, reason):
    extractor, common = fixture()
    common.update(change)
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == reason


def test_no_vehicle_mask_drops():
    extractor, common = fixture()
    common['mask'][:] = 0
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'NO_VEHICLE_MASK'


def test_all_invalid_depth_drops_not_camera_origin():
    extractor, common = fixture()
    common['depth'][:] = 0
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'INSUFFICIENT_DEPTH'


def test_depth_resolution_mismatch_drops():
    extractor, common = fixture()
    common['depth'] = np.zeros((400, 640), dtype=np.uint16)
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'DEPTH_NOT_ALIGNED'


def test_camera_info_source_size_mismatch_drops():
    extractor, common = fixture()
    common['intrinsics'] = CameraIntrinsics(
        320, 320, 100.0, 100.0, 160.0, 160.0)
    common['depth'] = np.zeros((320, 320), dtype=np.uint16)
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'NO_CAMERA_INFO'


def test_mask_shape_mismatch_drops():
    extractor, common = fixture()
    common['mask'] = common['mask'][:320, :320]
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'INVALID_MASK'


def test_polygon_area_quality_gate_drops_implausible_result():
    _, common = fixture()
    extractor = VehiclePolygonExtractor(ExtractorConfig(
        vehicle_class_ids=(1,),
        min_component_area_px=100,
        min_contour_area_px=100.0,
        sample_stride_px=2,
        min_valid_depth_ratio=0.5,
        min_metric_points=30,
        outlier_grid_cell_m=0.25,
        min_grid_neighbors=2,
        min_polygon_area_m2=12.0,
        max_polygon_area_m2=20.0,
    ))
    with pytest.raises(GeometryDrop) as caught:
        extractor.extract(**common)
    assert caught.value.reason == 'POLYGON_INVALID'
