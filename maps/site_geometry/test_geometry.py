"""Coordinate, area, and candidate-count checks on the real grid and tiny fixtures."""

import hashlib
import math
import unittest

import cv2
import numpy as np
import yaml

from src.washbot_decision.washbot_decision.workbay_geometry import OccupancyGridData
from .generate import PRIORS, ROOT, infer
from .grid import OccupancyMap, polygon_iou, quad_metrics


class GridGeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.site = ROOT / 'maps/real_world/20261124_site_v1'
        cls.map = OccupancyMap.load(cls.site / 'occupancy/map.yaml')

    def test_all_archived_cell_centers(self):
        grid = self.map
        uv = np.indices((grid.height, grid.width))[::-1].transpose(1, 2, 0)
        xy = grid.pixel_to_map(uv)
        np.testing.assert_allclose(grid.map_to_pixel(xy), uv, rtol=0, atol=1e-12)
        ros_order = np.ascontiguousarray(grid.data[::-1])
        meta = yaml.safe_load((self.site / 'metadata.yaml').read_text())
        self.assertEqual(hashlib.sha256(ros_order.tobytes()).hexdigest(),
                         meta['occupancy']['ros_data_sha256'])
        legacy = OccupancyGridData(ros_order, grid.width, grid.height,
                                   grid.resolution, *grid.origin)
        for u, v in [(0, 0), (38, 73), (grid.width - 1, grid.height - 1)]:
            np.testing.assert_allclose(xy[v, u], legacy.cell_to_world(u, grid.height - v - 1))
            self.assertEqual(legacy.world_to_cell(*xy[v, u]), (u, grid.height - v - 1))

    def test_pixel_corners_rotated_map_and_outside(self):
        grid = OccupancyMap(np.array([[100, 0], [0, -1]], np.int8),
                            0.25, (4., -2., math.pi / 3))
        np.testing.assert_allclose(grid.pixel_to_map([-.5, 1.5]), [4, -2])
        # (u, v) bounds cover half of each upper cell plus an equally large
        # unobserved strip above the image.
        q = grid.pixel_to_map([[0., -1.], [1., -1.], [1., 0.], [0., 0.]])
        fractions = grid.coverage(q)
        for k, expected in dict(free_ratio=.25, occupied_ratio=.25, unknown_ratio=.5,
                                outside_map_ratio=.5).items():
            self.assertAlmostEqual(fractions[k], expected)
        np.testing.assert_allclose(grid.map_to_pixel(q)[0], [0, -1], atol=1e-12)
        far = grid.coverage(q - 20)
        self.assertEqual(far, dict(free_ratio=0, occupied_ratio=0, unknown_ratio=1,
                                   outside_map_ratio=1))

    def test_diagonal_cell_areas_concavity_and_iou(self):
        grid = OccupancyMap(np.array([[100, -1], [0, 0]], np.int8), 1., (0, 0, 0))
        diamond = [[0, 1], [1, 0], [2, 1], [1, 2]]
        areas = grid.coverage(diamond)
        self.assertAlmostEqual(areas['free_ratio'], .5)
        self.assertAlmostEqual(areas['occupied_ratio'], .25)
        self.assertAlmostEqual(areas['unknown_ratio'], .25)
        # Concave shape inside a 2 x 2 square, with area 1.6.
        concave = [[0, 0], [2, 0], [.6, 1.0], [0, 2]]
        box = [[0, 0], [2, 0], [2, 2], [0, 2]]
        self.assertAlmostEqual(quad_metrics(concave)['area_m2'], 1.6)
        self.assertAlmostEqual(polygon_iou(box, concave), .4, places=6)
        self.assertAlmostEqual(polygon_iou(concave[::-1], concave), 1, places=6)
        self.assertAlmostEqual(grid.coverage(concave)['outside_map_ratio'], 0.)
        self.assertAlmostEqual(polygon_iou(box, np.asarray(box) + [2, 0]), 0)
        with self.assertRaisesRegex(ValueError, 'Self-intersecting'):
            quad_metrics([[0, 0], [2, 2], [0, 2], [2, 0]])

    def test_site_candidate_and_unobserved_counts(self):
        first = infer(self.map, self.site.name, yaml.safe_load(PRIORS.read_text()))
        self.assertEqual(first['cell_counts'], dict(free=11279, occupied=577, unknown=22045))
        self.assertEqual(len(first['bays']), 1)
        bay = first['bays'][0]
        self.assertTrue(bay['requires_manual_confirmation'])
        self.assertEqual(bay['status'], 'pending')
        self.assertEqual(first['detector']['reason'], 'insufficient_observations')
        self.assertEqual(len(bay['segment_ids']), 2)
        self.assertGreater(bay['coverage']['free_ratio'], .9)
        self.assertGreater(bay['coverage']['unknown_ratio'], 0)
        self.assertLess(bay['coverage']['occupied_ratio'], .01)
        self.assertAlmostEqual(bay['score'], math.prod(bay['score_components'].values()) ** (1 / 6))

    def test_independently_supported_second_bay_and_no_evidence(self):
        cells = np.zeros((180, 220), dtype=np.int8)
        priors = yaml.safe_load(PRIORS.read_text())
        grid = OccupancyMap(cells, .05, (0, 0, 0))
        self.assertEqual(infer(grid, 'empty', priors)['bays'], [])
        # Three parallel observed rails in a synthetic map support two bays
        # with one shared boundary. The outer-pair proposal overlaps both.
        for y in (20, 80, 140):
            cv2.line(cells, (40, y), (160, y), 100, 1)
        cv2.line(cells, (160, 20), (160, 140), 100, 1)
        result = infer(grid, 'fixture', priors)
        self.assertEqual(len(result['bays']), 2)
        a, b = result['bays']
        self.assertLess(polygon_iou(a['corners_m'], b['corners_m']), 1e-6)
        self.assertTrue(any(not pair['compatible']
                            for pair in result['count_evidence']['pair_comparisons']))


if __name__ == '__main__':
    unittest.main()
