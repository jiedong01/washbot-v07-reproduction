import numpy as np
import pytest

from washbot_sight.geometry.footprint import (
    GroundPlane,
    build_convex_footprint,
    filter_isolated_grid_points,
    has_self_intersection,
    project_to_ground,
    signed_area,
)


def test_orthogonal_ground_projection_is_explicit_3d():
    points = np.array([[1.0, 2.0, 3.0], [-1.0, -2.0, 4.0]])
    projected, uv, _ = project_to_ground(
        points, GroundPlane((0.0, 0.0, 1.0), 0.0))
    assert projected[:, 2] == pytest.approx([0.0, 0.0])
    assert np.abs(uv).max() > 0.0


def test_known_4p8_by_2m_points_form_expected_hull():
    x = np.linspace(-2.4, 2.4, 25)
    y = np.linspace(-1.0, 1.0, 11)
    xx, yy = np.meshgrid(x, y)
    points = np.column_stack((xx.ravel(), yy.ravel(), np.ones(xx.size)))
    polygon, uv, kept = build_convex_footprint(
        points,
        GroundPlane((0.0, 0.0, 1.0), 0.0),
        cell_size_m=0.25,
        min_neighbors=2,
        hull_epsilon_m=0.01,
    )
    assert kept == len(points)
    assert abs(signed_area(uv)) == pytest.approx(9.6, abs=0.05)
    assert np.ptp(polygon[:, 0]) == pytest.approx(4.8, abs=0.05)
    assert np.ptp(polygon[:, 1]) == pytest.approx(2.0, abs=0.05)


def test_isolated_extreme_point_does_not_expand_hull():
    grid = np.array([[x, y] for x in np.linspace(0, 2, 9)
                     for y in np.linspace(0, 1, 5)])
    points = np.column_stack((grid, np.zeros(len(grid))))
    points = np.vstack((points, [100.0, 100.0, 0.0]))
    polygon, _, kept = build_convex_footprint(
        points,
        GroundPlane((0.0, 0.0, 1.0), 0.0),
        cell_size_m=0.3,
        min_neighbors=2,
        hull_epsilon_m=0.0,
    )
    assert np.max(polygon[:, 0]) <= 2.01
    assert np.max(polygon[:, 1]) <= 1.01
    assert kept == len(points) - 1


def test_bow_tie_polygon_is_self_intersecting():
    bow_tie = np.array([[0, 0], [1, 1], [0, 1], [1, 0]], dtype=float)
    assert has_self_intersection(bow_tie)


def test_grid_filter_rejects_singleton():
    points = np.array([[0.0, 0.0], [0.05, 0.05], [10.0, 10.0]])
    keep = filter_isolated_grid_points(points, cell_size_m=0.1, min_neighbors=2)
    assert keep.tolist() == [True, True, False]
