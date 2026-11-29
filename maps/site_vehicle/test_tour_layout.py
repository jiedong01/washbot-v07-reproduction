import math

import numpy as np

from maps.site_geometry.grid import OccupancyMap
from maps.site_vehicle.tour_layout import (
    PERIMETER, SweptClearance, best_order, footprint_centers, rectangle,
)


FOOT = rectangle([0, 0], 0, 0.4, 0.4)


def test_directed_order_uses_complete_route_and_prefers_perimeter_on_cost_tie():
    expected = list(PERIMETER)
    cost = {("@start", expected[0]): 1, ("@start", expected[3]): 0.1}
    cost.update({(a, b): 1 for a, b in zip(expected, expected[1:])})
    assert best_order(expected, cost) == expected
    assert best_order(expected, cost, terminal="final") == []
    cost[(expected[-1], "final")] = 0.5
    assert best_order(expected, cost, terminal="final") == expected
    assert best_order(expected, {edge: 1 for edge in cost if edge[0] != "@start"}) == []


def test_swept_clearance_checks_between_safe_endpoints_and_full_turn_radius():
    cells = np.zeros((120, 160), np.int8)
    grid = OccupancyMap(cells, 0.05, (-4, -3, 0))
    body = rectangle([0, 0], 0, 4.15, 1.78)
    clearance = SweptClearance(grid, FOOT, 0.01, [body])
    assert np.all(clearance.at([[-2.7, 0], [2.7, 0]]) > 0)
    assert clearance.path_gap([[-2.7, 0], [2.7, 0]]) < 0
    assert clearance.path_gap([[-2.7, 0], [-2.7, 1.55], [2.7, 1.55], [2.7, 0]]) > 0
    assert clearance.groups([[-2.7, 0], [2.7, 0]]) == [1, 1]
    cells[:, 79:81] = -1
    divided = SweptClearance(grid, FOOT, 0.01, [body])
    left, right = divided.groups([[-2.7, 0], [2.7, 0]])
    assert left > 0 and right > 0 and left != right


def test_raster_rectangle_filter_accounts_for_touching_cells():
    cells = np.zeros((20, 36), np.int8)
    cells[:, 18] = -1
    grid = OccupancyMap(cells, 0.05, (0, 0, 0))
    centers = footprint_centers(grid, 0.40, 0.40, math.pi/4)
    assert centers[10, 10] and centers[10, 26]
    assert not centers[10, 12] and not centers[10, 24]
