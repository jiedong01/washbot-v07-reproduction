"""Regression tests for rotated map origins, optical rays, and missing-depth support."""
import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground_projection import (ground_observations, image_to_raster, pixels_to_floor,
                               raster_affine, world_plane)


class ProjectionTest(unittest.TestCase):
    def setUp(self):
        self.k = np.array([[160, 0, 95], [0, 160, 60], [0, 0, 1.]])
        self.tf = np.diag([1., -1., -1., 1.])
        self.tf[:3, 3] = [0.6, -0.1, 2.0]

    def test_map_pixel_center_rotated_origin(self):
        grid = raster_affine([-1.35, -2.5, 0.31], 0.05, 167)
        uv = np.array([[5.5, 8.2], [70., 62.5], [100.25, 80.]])
        plane = np.array([-0.1, 0.02, 0.98, -0.1])
        xyz = pixels_to_floor(uv, self.k, self.tf, plane)
        self.assertLess(abs(xyz @ plane[:3] + plane[3]).max(), 1e-12)
        matrix = image_to_raster(self.k, self.tf, plane, grid)
        pixels = np.column_stack((uv, np.ones(len(uv)))) @ matrix.T
        ortho = pixels / pixels[:, 2, None]
        np.testing.assert_allclose((ortho @ grid.T)[:, :2], xyz[:, :2], atol=1e-12)
        np.testing.assert_allclose((grid @ [-0.5, 166.5, 1])[:2], [-1.35, -2.5])

    def test_rgb_holes_require_local_floor_and_exclude_occluders(self):
        depth = np.full((128, 200), 2000, np.uint16)
        rgb = np.full((128, 200, 3), 55, np.uint8)
        depth[43:46, 40:43] = 0
        depth[35:75, 65:106] = 0
        depth[36:78, 135:165] = 1300
        f = ground_observations(rgb, depth, self.k, self.tf, 37)
        self.assertIsNotNone(f)
        np.testing.assert_allclose(world_plane(f, self.tf), [0, 0, 1, 0], atol=5e-7)
        self.assertTrue(f.supported[44, 41])
        self.assertFalse(f.supported[54, 83])
        self.assertFalse(f.direct[54, 150] or f.supported[54, 150])
        self.assertFalse((f.direct & f.supported).any())
        self.assertFalse((f.confidence[99:, :] > 0).any())


if __name__ == "__main__":
    unittest.main()
