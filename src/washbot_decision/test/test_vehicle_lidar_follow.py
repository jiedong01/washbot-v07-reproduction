"""Tests for side lidar vehicle follow controller."""

import math

import pytest

from washbot_decision.vehicle_lidar_follow import (
    FollowConfig,
    FollowController,
    FollowPhase,
    FollowState,
    scan_from_arrays,
)


def _scan_at(distance_m: float, count: int = 40):
    """Uniform ranges across ±0.5 rad."""
    return scan_from_arrays(
        angle_min=-0.5,
        angle_increment=1.0 / max(1, count - 1),
        range_min=0.05,
        range_max=10.0,
        ranges=[distance_m] * count,
    )


def _scan_wall(
    distance_m: float,
    bearing_rad: float = 0.0,
    *,
    count: int = 41,
    fov_half_rad: float = math.radians(90.0),
    bump_m: float = 0.02,
):
    """Mostly flat wall at distance_m; nearest slightly closer at bearing_rad."""
    angle_min = -fov_half_rad
    angle_increment = (2.0 * fov_half_rad) / max(1, count - 1)
    ranges = []
    for index in range(count):
        angle = angle_min + index * angle_increment
        if abs(angle - bearing_rad) <= angle_increment * 0.51:
            ranges.append(max(0.06, distance_m - bump_m))
        else:
            ranges.append(distance_m)
    return scan_from_arrays(
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.05,
        range_max=10.0,
        ranges=ranges,
    )


def test_estimate_lateral_from_sector():
    controller = FollowController(config=FollowConfig())
    scan = _scan_at(0.31)
    lateral, ok = controller.estimate_lateral_m(scan)
    assert ok
    assert lateral == pytest.approx(0.31, abs=0.02)


def test_start_without_nfc_waits():
    controller = FollowController(expected_tag_id='bay_start')
    controller.update_motion_allowed(True)
    ok, message = controller.request_start()
    assert ok
    assert message == 'wait_nfc'
    assert controller.state == FollowState.WAIT_NFC


def test_start_with_nfc_enters_approach():
    controller = FollowController(expected_tag_id='bay_start')
    controller.update_motion_allowed(True)
    controller.update_nfc('bay_start')
    ok, message = controller.request_start()
    assert ok
    assert message == 'following'
    assert controller.state == FollowState.FOLLOWING
    assert controller.phase == FollowPhase.APPROACH


def test_lost_target_aborts_after_timeout_on_empty_scan():
    controller = FollowController(
        config=FollowConfig(lost_target_timeout_sec=0.2),
        expected_tag_id='bay_start',
    )
    controller.update_motion_allowed(True)
    controller.update_nfc('bay_start')
    controller.request_start()
    # First empty tick still approaches; accumulate timeout.
    linear, angular, _snap = controller.compute_cmd(None, 0.25)
    assert controller.state == FollowState.ABORTED
    assert linear == 0.0
    assert angular == 0.0


def test_finish_after_yaw_and_nfc():
    cfg = FollowConfig(finish_yaw_rad=math.radians(330.0))
    controller = FollowController(config=cfg, expected_tag_id='bay_start')
    controller.update_motion_allowed(True)
    controller.update_nfc('bay_start')
    controller.request_start()
    controller.update_odom(0.0, 0.0, 0.0)
    for step in range(40):
        controller.update_odom(
            math.cos(step * 0.2) * 2.0,
            math.sin(step * 0.2) * 2.0,
            step * 0.2,
        )
    controller.update_nfc('bay_start')
    controller.update_odom(0.05, 0.02, 2.0 * math.pi * 0.95)
    assert controller.state == FollowState.COMPLETED


def test_too_close_standoff_stops_and_turns_away():
    """Inside min_lateral → vx=0 and −ω (away from left wall)."""
    cfg = FollowConfig(
        target_lateral_m=0.15,
        min_lateral_m=0.10,
        bearing_ema_alpha=1.0,
        forward_speed=0.0375,
    )
    controller = FollowController(config=cfg)
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.06, 0.0), 0.02)
    assert linear == 0.0
    assert angular < 0.0
    assert snap.reason == 'standoff'


def test_approach_slows_when_closing():
    cfg = FollowConfig(
        approach_speed=0.0375,
        approach_radius_m=2.0,
        approach_slow_lateral_m=0.45,
        target_lateral_m=0.15,
        acquire_lateral_m=0.27,
        bearing_ema_alpha=1.0,
    )
    controller = FollowController(config=cfg)
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.APPROACH
    controller.motion_allowed = True
    # 0.35 m is between target and slow threshold → tapered vx
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.35, 0.0), 0.02)
    assert controller.phase == FollowPhase.APPROACH
    assert 0.0 < linear < 0.0375
    assert snap.reason == 'approaching_left'


def test_approach_left_forward_arc_when_far():
    """Far lateral → APPROACH: vx>0 and 0 < ω <= v/R (not yaw-only)."""
    cfg = FollowConfig(
        target_lateral_m=0.15,
        approach_speed=0.0375,
        approach_radius_m=2.0,
        acquire_lateral_m=0.27,
        approach_slow_lateral_m=0.45,
        bearing_ema_alpha=1.0,
    )
    controller = FollowController(config=cfg)
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.APPROACH
    controller.motion_allowed = True
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.80, 0.0), 0.02)
    assert controller.phase == FollowPhase.APPROACH
    assert linear == pytest.approx(0.0375)
    assert angular > 0.0
    assert angular <= 0.0375 / 2.0 + 1e-9
    assert snap.reason == 'approaching_left'


def test_acquire_centered_enters_follow():
    """Close enough + bearing≈0 → FOLLOW."""
    cfg = FollowConfig(
        target_lateral_m=0.15,
        acquire_lateral_m=0.27,
        straighten_exit_rad=math.radians(12.0),
        bearing_ema_alpha=1.0,
        forward_speed=0.15,
    )
    controller = FollowController(config=cfg)
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.APPROACH
    controller.motion_allowed = True
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.22, 0.0), 0.02)
    assert controller.phase == FollowPhase.FOLLOW
    assert linear > 0.0
    assert snap.reason == 'following_ccw'


def test_acquire_off_bearing_enters_straighten_then_follow():
    """Close enough but bearing off → STRAIGHTEN (vx≈0), then FOLLOW."""
    cfg = FollowConfig(
        target_lateral_m=0.15,
        acquire_lateral_m=0.27,
        straighten_exit_rad=math.radians(12.0),
        align_omega_max=0.12,
        kp_bearing=0.9,
        bearing_ema_alpha=1.0,
        bearing_near_band=1.15,
    )
    controller = FollowController(config=cfg)
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.APPROACH
    controller.motion_allowed = True
    # Near cluster only around -20° (inside ±25°, beyond straighten_exit).
    bearing = math.radians(-20.0)
    count = 41
    fov = math.radians(90.0)
    amin = -fov
    ainc = (2.0 * fov) / (count - 1)
    ranges = []
    for i in range(count):
        angle = amin + i * ainc
        if abs(angle - bearing) <= math.radians(8.0):
            ranges.append(0.20)
        elif abs(angle) <= math.radians(25.0):
            ranges.append(0.26)  # still acquire-close for lateral p20
        else:
            ranges.append(5.0)
    scan = scan_from_arrays(
        angle_min=amin,
        angle_increment=ainc,
        range_min=0.05,
        range_max=10.0,
        ranges=ranges,
    )
    linear, angular, snap = controller.compute_cmd(scan, 0.02)
    assert controller.phase == FollowPhase.STRAIGHTEN, (
        snap.bearing_rad,
        snap.lateral_m,
        snap.reason,
    )
    assert linear == 0.0
    assert angular > 0.0
    assert snap.reason == 'straightening'

    linear2, _angular2, snap2 = controller.compute_cmd(
        _scan_wall(0.22, 0.0), 0.02
    )
    assert controller.phase == FollowPhase.FOLLOW
    assert linear2 > 0.0
    assert snap2.reason == 'following_ccw'


def test_follow_ccw_when_farther_than_target():
    """In FOLLOW with lateral > target → +ω (CCW toward car)."""
    controller = FollowController(
        config=FollowConfig(
            target_lateral_m=0.15,
            forward_speed=0.15,
            bearing_ema_alpha=1.0,
        ),
    )
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.30, 0.0), 0.02)
    assert controller.phase == FollowPhase.FOLLOW
    assert linear > 0.0
    assert angular > 0.0
    assert snap.reason == 'following_ccw'


def test_follow_lost_lateral_returns_to_approach():
    controller = FollowController(
        config=FollowConfig(bearing_ema_alpha=1.0, approach_radius_m=2.0)
    )
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    # Empty lateral sector (nan in ±25°), but wide FOV has a return.
    count = 41
    fov = math.radians(90.0)
    amin = -fov
    ainc = (2.0 * fov) / (count - 1)
    ranges = []
    bearing = math.radians(-40.0)
    for i in range(count):
        angle = amin + i * ainc
        if abs(angle) <= math.radians(25.0):
            ranges.append(float('nan'))
        elif abs(angle - bearing) <= ainc * 0.51:
            ranges.append(0.50)
        else:
            ranges.append(5.0)
    scan = scan_from_arrays(
        angle_min=amin,
        angle_increment=ainc,
        range_min=0.05,
        range_max=10.0,
        ranges=ranges,
    )
    linear, angular, snap = controller.compute_cmd(scan, 0.02)
    assert controller.phase == FollowPhase.APPROACH
    assert linear > 0.0
    assert angular > 0.0
    assert snap.reason == 'approaching_left'


def test_capture_hold_stops_motion():
    controller = FollowController(
        config=FollowConfig(target_lateral_m=0.15, forward_speed=0.15),
    )
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    controller.arc_length_m = 0.9
    assert controller.capture_due(0.8)
    controller.begin_capture_hold()
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.3, 0.0), 0.02)
    assert linear == 0.0
    assert angular == 0.0
    assert snap.reason == 'capture_hold'
    controller.mark_capture(0.8)
    controller.end_capture_hold()
    assert controller.arc_length_m == pytest.approx(0.1, abs=1e-6)
    linear, _angular, _snap = controller.compute_cmd(_scan_wall(0.3, 0.0), 0.02)
    assert linear == pytest.approx(0.15)


def _scan_wall_with_edge(
    wall_distance_m: float = 0.15,
    edge_angle_rad: float = math.radians(8.0),
    *,
    open_range_m: float = 3.0,
    count: int = 81,
):
    """Near wall up to edge_angle; open range beyond (simulates 90° outer corner)."""
    fov_half = math.radians(55.0)
    angle_min = -fov_half
    angle_increment = (2.0 * fov_half) / max(1, count - 1)
    ranges = []
    for index in range(count):
        angle = angle_min + index * angle_increment
        if angle <= edge_angle_rad:
            ranges.append(wall_distance_m)
        else:
            ranges.append(open_range_m)
    return scan_from_arrays(
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.05,
        range_max=10.0,
        ranges=ranges,
    )


def _corner_cfg(**kwargs):
    defaults = {
        'target_lateral_m': 0.15,
        'forward_speed': 0.0375,
        'bearing_ema_alpha': 1.0,
        'corner_trigger_frames': 2,
        'corner_turn_omega': 0.06,
        'corner_reacquire_frames': 3,
        'corner_turn_max_sec': 1.0,
    }
    defaults.update(kwargs)
    return FollowConfig(**defaults)


def test_corner_turn_triggers_from_edge():
    controller = FollowController(config=_corner_cfg())
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    scan = _scan_wall_with_edge()
    for _ in range(2):
        linear, angular, snap = controller.compute_cmd(scan, 0.02)
    assert controller.phase == FollowPhase.CORNER_TURN
    assert snap.reason == 'corner_turn'
    assert linear > 0.0
    assert angular >= 0.06 * 0.5 - 1e-9
    assert snap.edge_valid


def test_corner_turn_triggers_from_lat_jump():
    controller = FollowController(config=_corner_cfg())
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.FOLLOW
    controller.motion_allowed = True
    controller.compute_cmd(_scan_wall(0.15, 0.0), 0.02)
    for _ in range(2):
        linear, angular, snap = controller.compute_cmd(_scan_wall(0.35, 0.0), 0.02)
    assert controller.phase == FollowPhase.CORNER_TURN
    assert snap.reason == 'corner_turn'
    assert angular > 0.0


def test_corner_turn_reacquires_new_wall():
    controller = FollowController(config=_corner_cfg(corner_reacquire_frames=2))
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.CORNER_TURN
    controller.motion_allowed = True
    for _ in range(2):
        controller.compute_cmd(_scan_wall(0.22, 0.0), 0.02)
    assert controller.phase == FollowPhase.FOLLOW
    assert controller.reason == 'following_ccw'


def test_corner_turn_timeout_to_approach():
    controller = FollowController(config=_corner_cfg(corner_turn_max_sec=0.04))
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.CORNER_TURN
    controller.motion_allowed = True
    scan = _scan_wall(0.50, 0.0)
    controller.compute_cmd(scan, 0.03)
    linear, angular, snap = controller.compute_cmd(scan, 0.03)
    assert controller.phase == FollowPhase.APPROACH
    assert linear > 0.0
    assert angular > 0.0
    assert snap.reason == 'approaching_left'


def test_corner_turn_standoff_still_applies():
    controller = FollowController(config=_corner_cfg(min_lateral_m=0.10))
    controller.state = FollowState.FOLLOWING
    controller.phase = FollowPhase.CORNER_TURN
    controller.motion_allowed = True
    linear, angular, snap = controller.compute_cmd(_scan_wall(0.06, 0.0), 0.02)
    assert linear == 0.0
    assert angular < 0.0
    assert snap.reason == 'standoff'


def test_disable_semantic_capture_forces_zero_interval():
    enable_semantic_capture = False
    capture_interval_m = 0.8
    if not enable_semantic_capture:
        capture_interval_m = 0.0
    controller = FollowController(
        config=FollowConfig(target_lateral_m=0.15, forward_speed=0.15),
    )
    controller.state = FollowState.FOLLOWING
    controller.motion_allowed = True
    controller.arc_length_m = 5.0
    assert not controller.capture_due(capture_interval_m)
    assert enable_semantic_capture is False
