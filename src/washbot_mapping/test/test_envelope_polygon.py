"""Unit tests for envelope -> vehicle polygon conversion."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
import yaml

from washbot_mapping.envelope_polygon import (
    envelope_corners,
    load_snapshot_file,
    snapshot_to_polygon,
)


def test_envelope_corners_axis_aligned():
    corners = envelope_corners(2.0, 3.0, 0.0, 4.0, 2.0)
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    assert min(xs) == pytest.approx(0.0)
    assert max(xs) == pytest.approx(4.0)
    assert min(ys) == pytest.approx(2.0)
    assert max(ys) == pytest.approx(4.0)


def test_snapshot_to_polygon_map_frame():
    snapshot = {
        'vehicle_center': [1.0, 2.0],
        'vehicle_yaw': math.pi / 2.0,
        'body_length_m': 4.0,
        'body_width_m': 2.0,
    }
    polygon = snapshot_to_polygon(snapshot, frame_id='map')
    assert polygon.header.frame_id == 'map'
    assert len(polygon.polygon.points) == 4


def test_snapshot_missing_fields_raise():
    with pytest.raises(ValueError, match='vehicle_envelope_missing'):
        snapshot_to_polygon({'vehicle_yaw': 0.0})


def test_load_snapshot_file_yaml_to_polygon(tmp_path: Path):
    payload = {
        'vehicle_center': [10.0, 5.0],
        'vehicle_yaw': 0.0,
        'body_length_m': 4.8,
        'body_width_m': 2.0,
        'stops': [],
    }
    path = tmp_path / 'demo_wheel_stops.yaml'
    path.write_text(yaml.safe_dump(payload), encoding='utf-8')
    loaded = load_snapshot_file(path)
    polygon = snapshot_to_polygon(loaded, frame_id='map')
    assert len(polygon.polygon.points) == 4
    xs = [p.x for p in polygon.polygon.points]
    ys = [p.y for p in polygon.polygon.points]
    assert min(xs) == pytest.approx(7.6)
    assert max(xs) == pytest.approx(12.4)
    assert min(ys) == pytest.approx(4.0)
    assert max(ys) == pytest.approx(6.0)


def test_load_snapshot_file_missing_raises(tmp_path: Path):
    missing = tmp_path / 'absent_wheel_stops.yaml'
    with pytest.raises(FileNotFoundError, match='snapshot_file_missing'):
        load_snapshot_file(missing)
