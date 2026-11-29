"""Small numerical tests for the error-prone geometry/output contract."""
import math

import numpy as np
import pytest

from washbot_vehicle_detector.postprocessing import decode_heads, nms
from washbot_vehicle_detector.preprocessing import bgr_to_nv12, letterbox_bgr


def test_letterbox_round_trip_non_square_and_odd_dimensions():
    image = np.zeros((333, 601, 3), np.uint8)
    _, transform = letterbox_bgr(image, 320)
    original = np.array([[10, 20, 590, 320]], np.float32)
    network = original.copy()
    network[:, [0, 2]] = network[:, [0, 2]] * transform.resized_width / 601 + transform.left
    network[:, [1, 3]] = network[:, [1, 3]] * transform.resized_height / 333 + transform.top
    np.testing.assert_allclose(transform.restore(network), original, atol=0.0001)
    restored = transform.restore(np.array([[-100, -100, 900, 900]], np.float32))
    np.testing.assert_allclose(restored, [[0, 0, 601, 333]])


def test_objectness_class_score_and_original_pixel_coordinates():
    _, geometry = letterbox_bgr(np.zeros((400, 640, 3), np.uint8), 320)
    heads = [np.full((1, 320 // stride, 320 // stride, 18), -30, np.float32) for stride in (8, 16, 32)]
    heads[0][0, 12, 10, :6] = [0, 0, 0, 0, math.log(9), math.log(4)]
    result = decode_heads(heads, 320, geometry, 0.35, 0.45, strides=(8.0, 16.0, 32.0))
    assert result["present"] is True
    assert len(result["detections"]) == 1
    np.testing.assert_allclose(result["detections"][0]["bbox"], [158, 67, 178, 93], atol=0.0001)
    assert result["detections"][0]["score"] == pytest.approx(0.72)
    assert result["detections"][0]["class_name"] == "vehicle"


def test_nms_suppresses_duplicates_but_keeps_separate_vehicle():
    boxes = np.array([[0, 0, 100, 100], [2, 2, 102, 102], [150, 0, 250, 100]], np.float32)
    scores = np.array([0.8, 0.9, 0.7])
    assert nms(boxes, scores, 0.45).tolist() == [1, 2]


def test_invalid_outputs_raise_instead_of_returning_no_vehicle():
    _, geometry = letterbox_bgr(np.zeros((400, 640, 3), np.uint8), 320)
    heads = [np.full((1, 320 // s, 320 // s, 18), -30, np.float32) for s in (8, 16, 32)]
    assert decode_heads(heads, 320, geometry, 0.35, 0.45) == {"present": False, "detections": []}
    heads[0][0, 0, 0, 0] = np.nan
    with pytest.raises(RuntimeError):
        decode_heads(heads, 320, geometry, 0.35, 0.45)
    with pytest.raises(RuntimeError):
        decode_heads(heads[:2], 320, geometry, 0.35, 0.45)


def test_nv12_packing_preserves_y_plane_and_interleaves_uv():
    import cv2
    image = np.full((4, 4, 3), (200, 40, 10), np.uint8)
    i420 = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    packed = bgr_to_nv12(image)
    assert packed.dtype == np.uint8
    assert packed.shape == (24,)
    np.testing.assert_array_equal(packed[:16], i420[:16])
    np.testing.assert_array_equal(packed[16::2], i420[16:20])
    np.testing.assert_array_equal(packed[17::2], i420[20:24])


def test_nv12_range_matches_compiler_contract_for_black_and_white():
    for level, expected_video, expected_full in ((0,16,0),(255,235,255)):
        image = np.full((4,4,3), level, np.uint8)
        video = bgr_to_nv12(image)
        full = bgr_to_nv12(image, full_range=True)
        np.testing.assert_array_equal(video[:16], np.full(16, expected_video))
        np.testing.assert_array_equal(full[:16], np.full(16, expected_full))
        np.testing.assert_array_equal(video[16:], np.full(8,128))
        np.testing.assert_array_equal(full[16:], np.full(8,128))
