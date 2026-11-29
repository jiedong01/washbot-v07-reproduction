"""Unit tests for rectangle vehicle fit and synthetic wheel stops."""

import math

import pytest

from washbot_decision.rectangle_wheel_stops import (
    envelope_dict_to_rect,
    fit_vehicle_rect_from_path,
    rectangle_result_to_dict,
    rectangle_to_wheel_stops,
    washbay_dict_to_rect,
)


def _square_loop(cx: float, cy: float, half: float, n_per_edge: int = 5):
    """Axis-aligned square path centered at (cx, cy)."""
    pts = []
    # Bottom edge left->right
    for i in range(n_per_edge):
        t = i / float(n_per_edge)
        pts.append((cx - half + 2.0 * half * t, cy - half))
    # Right edge bottom->top
    for i in range(n_per_edge):
        t = i / float(n_per_edge)
        pts.append((cx + half, cy - half + 2.0 * half * t))
    # Top edge right->left
    for i in range(n_per_edge):
        t = i / float(n_per_edge)
        pts.append((cx + half - 2.0 * half * t, cy + half))
    # Left edge top->bottom
    for i in range(n_per_edge):
        t = i / float(n_per_edge)
        pts.append((cx - half, cy + half - 2.0 * half * t))
    return pts


def test_fit_vehicle_rect_from_path_square_shrink():
    # Robot path at half=2.0; shrink 0.3 → body half ≈ 1.7 → L/W ≈ 3.4
    path = _square_loop(10.0, 5.0, half=2.0, n_per_edge=8)
    rect = fit_vehicle_rect_from_path(path, shrink_m=0.3, min_points=8)
    assert abs(rect.center_x - 10.0) < 0.15
    assert abs(rect.center_y - 5.0) < 0.15
    assert abs(rect.length_m - 3.4) < 0.25
    assert abs(rect.width_m - 3.4) < 0.25


def test_fit_vehicle_rect_from_path_too_short():
    with pytest.raises(ValueError, match='path_too_short'):
        fit_vehicle_rect_from_path([(0.0, 0.0), (1.0, 0.0)], shrink_m=0.3)


def test_rectangle_to_wheel_stops_axis_aligned_order_and_standoff():
    result = rectangle_to_wheel_stops(
        center_x=0.0,
        center_y=0.0,
        yaw=0.0,
        length_m=4.0,
        width_m=2.0,
        standoff_m=0.3,
    )
    assert result.ok
    assert [name for name, *_ in result.stops] == [
        'wheel_FL', 'wheel_RL', 'wheel_RR', 'wheel_FR'
    ]
    # length=4 → wheelbase=clip(2.2,1.8,3.4)=2.2; width=2 → track=clip(1.7,1.2,2)=1.7
    assert abs(result.wheelbase_m - 2.2) < 1e-9
    assert abs(result.track_m - 1.7) < 1e-9

    by_name = {w['name']: w for w in result.wheels}
    # FL stop should be left of wheel (+Y when yaw=0)
    assert by_name['FL']['stop_y'] > by_name['FL']['wheel_y']
    assert abs(by_name['FL']['stop_y'] - by_name['FL']['wheel_y'] - 0.3) < 1e-9
    assert by_name['FR']['stop_y'] < by_name['FR']['wheel_y']
    assert abs(by_name['FR']['wheel_y'] - by_name['FR']['stop_y'] - 0.3) < 1e-9

    # yaw of stop points toward wheel (from stop to wheel)
    for wheel in result.wheels:
        dx = wheel['wheel_x'] - wheel['stop_x']
        dy = wheel['wheel_y'] - wheel['stop_y']
        assert abs(normalize_diff(wheel['yaw'], math.atan2(dy, dx))) < 1e-9


def normalize_diff(a: float, b: float) -> float:
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


def test_rectangle_result_to_dict_has_envelope_fields():
    result = rectangle_to_wheel_stops(1.0, 2.0, 0.1, 4.0, 2.0)
    payload = rectangle_result_to_dict(result)
    assert payload['ok'] is True
    assert payload['vehicle_center'] == [1.0, 2.0]
    assert payload['body_length_m'] == 4.0
    assert payload['body_width_m'] == 2.0
    assert len(payload['stops']) == 4


def test_washbay_and_envelope_parsers():
    rect = washbay_dict_to_rect(
        {'center_x': 1.0, 'center_y': 2.0, 'yaw': 0.0, 'length': 5.0, 'width': 3.0}
    )
    assert rect.length_m == 5.0
    assert rect.width_m == 3.0
    env = envelope_dict_to_rect(
        {
            'vehicle_center': [1.0, 2.0],
            'vehicle_yaw': 0.5,
            'body_length_m': 4.5,
            'body_width_m': 1.8,
            'source': 'path',
        }
    )
    assert env.length_m == 4.5
    assert abs(env.yaw - 0.5) < 1e-9
