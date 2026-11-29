"""Synthetic, ROS-free tests for workbay geometry extraction."""

from dataclasses import replace
import math

import numpy as np
import pytest

from washbot_decision.workbay_geometry import (
    GeometryConfig,
    GeometryStabilityTracker,
    ObservationPoint,
    OccupancyGridData,
    detect_workbay,
    generate_wall_goals,
    provisional_geometry_is_usable,
)


@pytest.fixture
def config():
    return GeometryConfig(
        ransac_distance_threshold=0.055,
        ransac_iterations=500,
        ransac_min_inliers=18,
        minimum_segment_points=10,
        minimum_segment_length=0.30,
        segment_split_gap=0.24,
        wall_merge_distance=0.42,
        wall_angle_tolerance=10.0,
        parallel_angle_tolerance=10.0,
        perpendicular_angle_tolerance=12.0,
        corner_tolerance=0.25,
        entrance_closure_tolerance=0.30,
        minimum_wall_length=2.0,
        minimum_observation_count=3,
        minimum_observer_position_count=3,
        minimum_observer_separation=0.20,
        coverage_bin_size=0.25,
        minimum_wall_coverage=0.70,
        minimum_wall_confidence=0.65,
        wall_follow_distance=0.65,
        corner_clearance=0.60,
        entrance_clearance=0.60,
        goal_spacing=0.90,
        robot_radius=0.20,
        inflation_margin=0.15,
        path_check_step=0.05,
        stability_required_updates=3,
        stability_position_tolerance=0.06,
        stability_angle_tolerance=1.5,
        random_seed=13,
    )


def _wall_points(
    start,
    end,
    observation_count=5,
    points_per_observation=30,
    noise=0.012,
    seed=31,
):
    rng = np.random.default_rng(seed)
    output = []
    start_array = np.asarray(start, dtype=float)
    end_array = np.asarray(end, dtype=float)
    for observation_id in range(observation_count):
        observer = (
            1.0 + observation_id * 0.43,
            0.7 + observation_id * 0.62,
        )
        values = np.linspace(0.0, 1.0, points_per_observation)
        values += rng.normal(0.0, 0.002, size=len(values))
        points = (
            start_array
            + values[:, None] * (end_array - start_array)
            + rng.normal(0.0, noise, size=(len(values), 2))
        )
        output.extend(
            ObservationPoint(
                point[0],
                point[1],
                observation_id,
                observer[0],
                observer[1],
            )
            for point in points
        )
    return output


def _u_observations(
    observation_count=5,
    include_left=True,
    include_rear=True,
    include_right=True,
    include_front=False,
    include_outliers=True,
):
    observations = []
    if include_left:
        observations += _wall_points(
            (0.0, 0.0),
            (0.0, 6.0),
            observation_count,
            seed=11,
        )
    if include_rear:
        observations += _wall_points(
            (0.0, 6.0),
            (4.0, 6.0),
            observation_count,
            seed=17,
        )
    if include_right:
        observations += _wall_points(
            (4.0, 6.0),
            (4.0, 0.0),
            observation_count,
            seed=23,
        )
    if include_front:
        observations += _wall_points(
            (4.0, 0.0),
            (0.0, 0.0),
            observation_count,
            seed=29,
        )
    if include_outliers:
        rng = np.random.default_rng(47)
        for index, point in enumerate(
            rng.uniform((-1.0, -0.5), (5.0, 6.5), size=(35, 2))
        ):
            observations.append(ObservationPoint(
                point[0],
                point[1],
                "outlier-%d" % index,
                2.0,
                2.0,
            ))
    return observations


def _detected_geometry(config):
    result = detect_workbay(_u_observations(), config)
    assert result.accepted, result.reason
    assert result.geometry is not None
    return result.geometry


def _free_bay_grid():
    resolution = 0.10
    width = 70
    height = 90
    origin_x = -1.0
    origin_y = -1.0
    data = np.full((height, width), -1, dtype=np.int16)
    for row in range(height):
        for column in range(width):
            x = origin_x + (column + 0.5) * resolution
            y = origin_y + (row + 0.5) * resolution
            if 0.08 < x < 3.92 and 0.08 < y < 5.92:
                data[row, column] = 0
            if (
                -0.08 <= x <= 0.08
                or 3.92 <= x <= 4.08
            ) and -0.08 <= y <= 6.08:
                data[row, column] = 100
            if 5.92 <= y <= 6.08 and -0.08 <= x <= 4.08:
                data[row, column] = 100
    return OccupancyGridData(
        data,
        width,
        height,
        resolution,
        origin_x,
        origin_y,
    )


def _shift_wall(wall, dx, dy):
    return replace(
        wall,
        start=(wall.start[0] + dx, wall.start[1] + dy),
        end=(wall.end[0] + dx, wall.end[1] + dy),
    )


def _shift_geometry(geometry, dx, dy):
    def shift(point):
        return point[0] + dx, point[1] + dy

    return replace(
        geometry,
        left_wall=_shift_wall(geometry.left_wall, dx, dy),
        rear_wall=_shift_wall(geometry.rear_wall, dx, dy),
        right_wall=_shift_wall(geometry.right_wall, dx, dy),
        rear_left_corner=shift(geometry.rear_left_corner),
        rear_right_corner=shift(geometry.rear_right_corner),
        entrance_left=shift(geometry.entrance_left),
        entrance_right=shift(geometry.entrance_right),
        bay_polygon=tuple(shift(point) for point in geometry.bay_polygon),
    )


def test_noisy_multiframe_u_shape_with_outliers_is_detected(config):
    result = detect_workbay(_u_observations(), config)

    assert result.accepted, result.reason
    geometry = result.geometry
    assert geometry is not None
    assert geometry.is_complete
    assert geometry.entrance_direction[1] < -0.95
    assert geometry.rear_left_corner[0] < geometry.rear_right_corner[0]
    assert geometry.entrance_left[0] < geometry.entrance_right[0]
    for wall in geometry.walls:
        assert wall.length >= config.minimum_wall_length
        assert wall.observation_count >= config.minimum_observation_count
        assert (
            wall.observer_position_count
            >= config.minimum_observer_position_count
        )
        assert wall.coverage >= config.minimum_wall_coverage
        assert wall.confidence >= config.minimum_wall_confidence
    output = geometry.to_dict()
    assert output["frame_id"] == "map"
    assert output["validation"]["accepted"] is True


def test_missing_wall_does_not_form_complete_workbay(config):
    observations = _u_observations(include_right=False)
    result = detect_workbay(observations, config)

    assert not result.accepted
    assert result.geometry is None
    assert result.reason in ("three_walls_not_found", "u_shape_not_found")


def test_four_closed_walls_are_rejected(config):
    observations = _u_observations(include_front=True)
    result = detect_workbay(observations, config)

    assert not result.accepted
    assert result.geometry is None
    assert result.reason == "closed_bay_detected"


def test_split_occluded_front_wall_is_still_rejected(config):
    observations = _u_observations()
    observations += _wall_points((0.0, 0.0), (1.75, 0.0), seed=53)
    observations += _wall_points((2.25, 0.0), (4.0, 0.0), seed=59)

    result = detect_workbay(observations, config)

    assert not result.accepted
    assert result.reason in ("closed_bay_detected", "wall_too_short")


def test_observation_count_and_positions_gate_completion(config):
    observations = _u_observations(
        observation_count=1,
        include_outliers=False,
    )
    result = detect_workbay(observations, config)

    assert not result.accepted
    assert result.geometry is not None
    assert result.reason == "insufficient_observations"
    assert not result.geometry.is_complete
    assert all(wall.observation_count == 1 for wall in result.geometry.walls)


def test_fixed_observer_geometry_can_seed_but_not_complete(config):
    observations = [
        replace(point, observer_x=2.0, observer_y=1.0)
        for point in _u_observations()
    ]
    result = detect_workbay(observations, config)

    assert not result.accepted
    assert result.reason == "insufficient_observer_positions"
    assert provisional_geometry_is_usable(result, config)


def test_safe_offset_goals_stay_in_known_free_interior(config):
    geometry = _detected_geometry(config)
    grid = _free_bay_grid()
    goals = generate_wall_goals(geometry, grid, (2.0, 0.8, 0.0), config)

    assert goals
    assert {goal.wall_name for goal in goals} == {
        "left_wall",
        "rear_wall",
        "right_wall",
    }
    safe_goals = [goal for goal in goals if goal.safe]
    assert safe_goals
    assert {goal.wall_name for goal in safe_goals} == {
        "left_wall",
        "rear_wall",
        "right_wall",
    }
    assert all(
        goal.reason == "duplicate_goal" for goal in goals if not goal.safe
    )
    for goal in safe_goals:
        column, row = grid.world_to_cell(goal.x, goal.y)
        assert grid.array[row, column] == 0
        assert 0.0 < goal.x < 4.0
        assert 0.0 < goal.y < 6.0


def test_delivery_clearance_values_keep_safe_goals(config):
    delivery_config = replace(
        config,
        wall_follow_distance=0.95,
        corner_clearance=0.65,
        entrance_clearance=0.70,
        goal_spacing=0.75,
        robot_radius=0.20,
        inflation_margin=0.55,
    )
    geometry = _detected_geometry(delivery_config)
    goals = generate_wall_goals(
        geometry,
        _free_bay_grid(),
        (2.0, 1.0, 0.0),
        delivery_config,
    )

    safe_walls = {goal.wall_name for goal in goals if goal.safe}
    assert safe_walls == {"left_wall", "rear_wall", "right_wall"}


def test_unknown_strip_rejects_paths_instead_of_crossing_it(config):
    geometry = _detected_geometry(config)
    grid = _free_bay_grid()
    data = np.array(grid.array, copy=True)
    for column in range(grid.width):
        x, _ = grid.cell_to_world(column, 0)
        if 1.15 < x < 1.35:
            data[:, column] = -1
    blocked_grid = replace(grid, data=data)

    goals = generate_wall_goals(
        geometry,
        blocked_grid,
        (2.0, 0.8, 0.0),
        config,
    )

    assert any(not goal.safe for goal in goals)
    assert any("unknown_space" in goal.reason for goal in goals)


def test_stability_requires_consecutive_low_drift_updates(config):
    geometry = _detected_geometry(config)
    tracker = GeometryStabilityTracker(config)

    first = tracker.update(geometry)
    second = tracker.update(_shift_geometry(geometry, 0.01, -0.01))
    third = tracker.update(_shift_geometry(geometry, 0.02, -0.01))

    assert not first.stable
    assert not second.stable
    assert third.stable
    shifted = tracker.update(_shift_geometry(geometry, 0.20, 0.0))
    assert not shifted.stable
    assert shifted.consecutive_updates == 1


def test_config_mapping_accepts_radian_alias_and_rejects_unknown_key():
    config = GeometryConfig.from_mapping({
        "wall_angle_tolerance_radians": math.pi / 12.0,
        "goal_spacing": 0.75,
    })

    assert config.wall_angle_tolerance == pytest.approx(15.0)
    assert config.goal_spacing == pytest.approx(0.75)
    with pytest.raises(ValueError, match="unknown geometry config"):
        GeometryConfig.from_mapping({"hard_coded_bay_width": 4.0})
