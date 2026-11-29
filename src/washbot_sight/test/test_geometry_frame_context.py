import numpy as np
import pytest

from washbot_sight.geometry.frame_context import (
    BoundedFrameContextCache,
    PerceptionFrameContext,
    PreprocessMetadata,
    acquisition_stamp_to_ros_nanoseconds,
)


@pytest.mark.parametrize('mode', ['stretch', 'letterbox', 'crop'])
def test_coordinate_mapping_round_trip(mode):
    metadata = PreprocessMetadata.from_sizes(1280, 720, 640, 640, mode)
    source = np.array([[0.0, 0.0], [640.0, 360.0], [1279.0, 719.0]])
    model = metadata.source_uv_to_model_uv(source)
    restored, valid = metadata.model_uv_to_source_uv(model)
    assert np.all(valid)
    assert restored == pytest.approx(source)


def test_letterbox_padding_is_not_source_image():
    metadata = PreprocessMetadata.from_sizes(1280, 720, 640, 640, 'letterbox')
    source, valid = metadata.model_uv_to_source_uv(np.array([[320.0, 10.0]]))
    assert source[0, 1] < 0.0
    assert not valid[0]
    assert metadata.pad_top == pytest.approx(140.0)


def test_audited_640_square_mapping_is_identity():
    metadata = PreprocessMetadata.from_sizes(640, 640, 640, 640, 'stretch')
    points = np.array([[0.0, 0.0], [319.0, 400.0], [639.0, 639.0]])
    mapped, valid = metadata.model_uv_to_source_uv(points)
    assert np.all(valid)
    assert mapped == pytest.approx(points)


def test_depthai_monotonic_stamp_maps_by_measured_age():
    result = acquisition_stamp_to_ros_nanoseconds(
        packet_clock_seconds=100.0,
        depthai_clock_now_seconds=100.125,
        ros_clock_now_ns=1_700_000_000_500_000_000,
    )
    assert result == 1_700_000_000_375_000_000


def make_context(stamp, sequence):
    return PerceptionFrameContext(
        rgb_stamp_ns=stamp,
        rgb_frame_id='camera_color_optical_frame',
        sequence_id=sequence,
        rgb_width=640,
        rgb_height=640,
        preprocess=PreprocessMetadata.from_sizes(640, 640, 640, 640, 'stretch'),
    )


def test_bounded_cache_evicts_by_size():
    cache = BoundedFrameContextCache(max_size=2, max_age_ns=1000)
    cache.put(make_context(100, 1))
    cache.put(make_context(200, 2))
    cache.put(make_context(300, 3))
    assert len(cache) == 2
    assert cache.pop(100, 1) is None
    assert cache.evicted_count == 1


def test_bounded_cache_evicts_by_age():
    cache = BoundedFrameContextCache(max_size=10, max_age_ns=50)
    cache.put(make_context(100, 1))
    cache.put(make_context(200, 2))
    assert cache.pop(100, 1) is None
    assert len(cache) == 1
