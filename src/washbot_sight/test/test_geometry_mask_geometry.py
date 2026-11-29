import cv2
import numpy as np
import pytest

from washbot_sight.geometry.mask_geometry import (
    sample_component_pixels,
    select_vehicle_component,
)


def selection(mask, strategy='largest'):
    return select_vehicle_component(
        mask,
        vehicle_class_ids=[1, 2],
        min_component_area_px=20,
        min_contour_area_px=10.0,
        contour_epsilon_px=1.0,
        strategy=strategy,
    )


def test_main_vehicle_component_beats_fragments():
    mask = np.zeros((100, 100), dtype=np.uint8)
    mask[30:70, 20:80] = 1
    mask[3:6, 3:6] = 2
    mask[90:93, 90:93] = 1
    result = selection(mask)
    assert result.component_area_px == 2400
    assert result.vehicle_pixels == 2418
    assert len(result.simplified_contour) >= 4


def test_vehicle_mask_is_union_of_configured_part_classes():
    mask = np.zeros((80, 80), dtype=np.uint8)
    mask[10:50, 10:30] = 1
    mask[10:50, 30:50] = 2
    result = selection(mask)
    assert result.component_area_px == 1600


def test_central_strategy_is_explicit():
    mask = np.zeros((100, 100), dtype=np.uint8)
    mask[5:35, 5:35] = 1
    mask[40:60, 40:60] = 1
    result = selection(mask, strategy='central')
    assert result.component_area_px == 400


def test_no_vehicle_returns_none():
    assert selection(np.zeros((50, 50), dtype=np.uint8)) is None


def test_non_integer_mask_is_invalid():
    with pytest.raises(ValueError, match='integer'):
        selection(np.zeros((50, 50), dtype=np.float32))


def test_sample_stride_is_deterministic():
    component = np.ones((6, 6), dtype=bool)
    samples = sample_component_pixels(component, 2)
    assert len(samples) == 9
    assert [0.0, 0.0] in samples.tolist()
    assert [4.0, 4.0] in samples.tolist()
