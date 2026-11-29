"""Unit tests for wheel stop localization from tagged map clouds."""

from __future__ import annotations

import math

import numpy as np

from washbot_sight.geometry.wheel_stop_localizer import (
    WheelStopConfig,
    localize_wheel_stops,
    result_to_dict,
)


def _make_body_box(center, yaw, length=4.0, width=1.8, z=0.3, step=0.15):
    c = math.cos(yaw)
    s = math.sin(yaw)
    points = []
    tags = []
    half_l = 0.5 * length
    half_w = 0.5 * width
    for lon in np.arange(-half_l, half_l + 1e-6, step):
        for lat in np.arange(-half_w, half_w + 1e-6, step):
            x = center[0] + lon * c - lat * s
            y = center[1] + lon * s + lat * c
            points.append([x, y, z])
            tags.append(1)  # foreground
    # plate near front
    for lat in np.arange(-0.3, 0.31, 0.1):
        lon = half_l - 0.1
        x = center[0] + lon * c - lat * s
        y = center[1] + lon * s + lat * c
        points.append([x, y, 0.35])
        tags.append(2)
    return np.asarray(points, dtype=np.float64), np.asarray(tags, dtype=np.uint8)


def _make_wheel_strip(center_xy, yaw, side_sign, along=0.35, across=0.12, z=0.2, n=40):
    """Dense middle, sparse sides along vehicle long axis."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    ux = np.array([c, s])
    vx = np.array([-s, c]) * side_sign
    points = []
    # denser near center of strip
    for i in range(n):
        t = (i / (n - 1) - 0.5) * 2.0 * along
        density = math.exp(-((t / along) ** 2) * 2.0)
        if density < 0.25 and (i % 3) != 0:
            continue
        noise = (np.random.RandomState(i).rand() - 0.5) * across
        xy = center_xy + ux * t + vx * noise
        points.append([xy[0], xy[1], z + 0.01 * (i % 3)])
    return np.asarray(points, dtype=np.float64)


def test_four_wheels_produce_four_stops_at_standoff():
    center = np.array([10.0, 5.0])
    yaw = 0.2
    body_pts, body_tags = _make_body_box(center, yaw)
    wheelbase = 2.6
    track = 1.6
    c = math.cos(yaw)
    s = math.sin(yaw)
    ux = np.array([c, s])
    vx = np.array([-s, c])
    wheel_centers = {
        'FL': center + ux * (0.5 * wheelbase) + vx * (0.5 * track),
        'FR': center + ux * (0.5 * wheelbase) - vx * (0.5 * track),
        'RL': center - ux * (0.5 * wheelbase) + vx * (0.5 * track),
        'RR': center - ux * (0.5 * wheelbase) - vx * (0.5 * track),
    }
    wheel_pts = []
    for name, wxy in wheel_centers.items():
        side = 1.0 if name in ('FL', 'RL') else -1.0
        strip = _make_wheel_strip(wxy, yaw, side)
        wheel_pts.append(strip)
    wheels = np.vstack(wheel_pts)
    tags = np.concatenate(
        [body_tags, np.full(len(wheels), 3, dtype=np.uint8)]
    )
    points = np.vstack([body_pts, wheels])

    cfg = WheelStopConfig(standoff_m=0.3, cluster_min_points=5, min_cluster_points=4)
    result = localize_wheel_stops(points, tags, cfg)
    assert result.ok, result.reason
    assert len(result.stops) == 4
    assert [s[0] for s in result.stops] == [
        'wheel_FL', 'wheel_RL', 'wheel_RR', 'wheel_FR'
    ]

    for wheel in result.wheels:
        dist = float(np.linalg.norm(wheel.stop_xy - wheel.wheel_xy))
        assert abs(dist - 0.3) < 0.05
        # Heading should point toward wheel from stop.
        direction = wheel.wheel_xy - wheel.stop_xy
        expected_yaw = math.atan2(direction[1], direction[0])
        assert abs(math.atan2(
            math.sin(wheel.yaw - expected_yaw),
            math.cos(wheel.yaw - expected_yaw),
        )) < 0.2


def test_two_near_side_wheels_still_ok_with_symmetry():
    center = np.array([0.0, 0.0])
    yaw = 0.0
    body_pts, body_tags = _make_body_box(center, yaw)
    # Only left side wheels observed.
    fl = _make_wheel_strip(np.array([1.3, 0.8]), yaw, 1.0)
    rl = _make_wheel_strip(np.array([-1.3, 0.8]), yaw, 1.0)
    wheels = np.vstack([fl, rl])
    tags = np.concatenate([body_tags, np.full(len(wheels), 3, dtype=np.uint8)])
    points = np.vstack([body_pts, wheels])
    cfg = WheelStopConfig(
        standoff_m=0.3,
        cluster_min_points=5,
        min_cluster_points=4,
        min_observed_wheels=2,
    )
    result = localize_wheel_stops(points, tags, cfg)
    assert result.ok, result.reason
    assert len(result.stops) == 4
    observed = sum(1 for wheel in result.wheels if wheel.observed)
    assert observed >= 2


def test_too_few_points_fails():
    points = np.array([[0.0, 0.0, 0.2], [0.1, 0.0, 0.2]], dtype=np.float64)
    tags = np.array([3, 3], dtype=np.uint8)
    result = localize_wheel_stops(points, tags, WheelStopConfig(min_body_points=30))
    assert not result.ok


def test_body_envelope_size_exposed_in_result_and_dict():
    center = np.array([3.0, -2.0])
    yaw = 0.0
    true_length = 4.0
    true_width = 1.8
    body_pts, body_tags = _make_body_box(
        center, yaw, length=true_length, width=true_width, step=0.12
    )
    fl = _make_wheel_strip(np.array([center[0] + 1.3, center[1] + 0.8]), yaw, 1.0)
    fr = _make_wheel_strip(np.array([center[0] + 1.3, center[1] - 0.8]), yaw, -1.0)
    rl = _make_wheel_strip(np.array([center[0] - 1.3, center[1] + 0.8]), yaw, 1.0)
    rr = _make_wheel_strip(np.array([center[0] - 1.3, center[1] - 0.8]), yaw, -1.0)
    wheels = np.vstack([fl, fr, rl, rr])
    tags = np.concatenate([body_tags, np.full(len(wheels), 3, dtype=np.uint8)])
    points = np.vstack([body_pts, wheels])

    result = localize_wheel_stops(
        points,
        tags,
        WheelStopConfig(standoff_m=0.3, cluster_min_points=5, min_cluster_points=4),
    )
    assert result.ok, result.reason
    assert abs(result.body_length_m - true_length) < 0.25
    assert abs(result.body_width_m - true_width) < 0.25
    assert result.vehicle_center is not None

    payload = result_to_dict(result)
    assert abs(float(payload['body_length_m']) - true_length) < 0.25
    assert abs(float(payload['body_width_m']) - true_width) < 0.25
    assert 'vehicle_center' in payload
    assert abs(float(payload['vehicle_center'][0]) - float(result.vehicle_center[0])) < 1e-6
