"""Unit tests for rectangle patrol path generation."""

import pytest

from washbot_decision.patrol_path import (
    build_patrol_from_configs,
    generate_rect_path,
    vehicle_envelope_to_geometry,
)


def test_generate_rect_path_closed_loop():
    path = generate_rect_path(0.0, 0.0, 0.0, 4.0, 6.0, points_per_edge=2)
    assert len(path) == 9  # 4 edges * 2 + close
    assert path[0][1:] == path[-1][1:]


def test_build_from_geometry_preferred():
    task = {
        'washbay': {'center_x': 99.0, 'center_y': 99.0, 'yaw': 0.0},
        'patrol': {'width': 3.0, 'length': 5.0, 'points_per_edge': 1},
    }
    geometry = {
        'center': [1.0, 2.0],
        'yaw': 0.0,
        'width': 4.0,
        'length': 6.0,
    }
    path = build_patrol_from_configs(task, geometry)
    xs = [item[1] for item in path]
    ys = [item[2] for item in path]
    assert min(xs) < 1.0 < max(xs)
    assert min(ys) < 2.0 < max(ys)


def test_vehicle_envelope_to_geometry_applies_margins():
    snapshot = {
        'vehicle_center': [10.0, 5.0],
        'vehicle_yaw': 0.25,
        'body_length_m': 4.0,
        'body_width_m': 1.8,
    }
    geometry = vehicle_envelope_to_geometry(
        snapshot, margin_lon_m=0.6, margin_lat_m=0.5
    )
    assert geometry['source'] == 'vehicle_envelope'
    assert geometry['center'] == [10.0, 5.0]
    assert geometry['yaw'] == 0.25
    # width spans yaw (body length + margins); length spans lateral.
    assert abs(geometry['width'] - 5.2) < 1e-9
    assert abs(geometry['length'] - 2.8) < 1e-9


def test_vehicle_envelope_missing_fields_raise():
    with pytest.raises(ValueError, match='vehicle_envelope_missing'):
        vehicle_envelope_to_geometry({'vehicle_yaw': 0.0})
    with pytest.raises(ValueError, match='vehicle_envelope_missing'):
        vehicle_envelope_to_geometry(
            {'vehicle_center': [1.0, 2.0], 'body_length_m': 0.0, 'body_width_m': 1.0}
        )


def test_build_patrol_from_vehicle_envelope_uses_envelope_size():
    task = {
        'washbay': {'center_x': 0.0, 'center_y': 0.0, 'yaw': 0.0},
        'patrol': {
            'width': 99.0,
            'length': 99.0,
            'points_per_edge': 1,
            'face_mode': 'path_direction',
        },
    }
    snapshot = {
        'vehicle_center': [2.0, 3.0],
        'vehicle_yaw': 0.0,
        'body_length_m': 4.0,
        'body_width_m': 2.0,
    }
    geometry = vehicle_envelope_to_geometry(
        snapshot, margin_lon_m=0.5, margin_lat_m=0.5
    )
    path = build_patrol_from_configs(task, geometry)
    xs = [item[1] for item in path]
    ys = [item[2] for item in path]
    # At yaw=0: width(=body_length+margin)=5 along x; length(=body_width+margin)=3 along y.
    assert min(xs) == pytest.approx(2.0 - 2.5, abs=1e-6)
    assert max(xs) == pytest.approx(2.0 + 2.5, abs=1e-6)
    assert min(ys) == pytest.approx(3.0 - 1.5, abs=1e-6)
    assert max(ys) == pytest.approx(3.0 + 1.5, abs=1e-6)
    assert min(xs) < 2.0 < max(xs)
    assert min(ys) < 3.0 < max(ys)
