"""Field map geometry shared by offline inference and the human editor.

Continuous image coordinates use integer pixel centres, including for rotated
Nav2 map origins. The exterior of the map has no occupancy observations.
"""

from dataclasses import dataclass
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def _quad(corners):
    p = np.asarray(corners, dtype=np.float64)
    if p.shape != (4, 2) or not np.isfinite(p).all():
        raise ValueError("A bay requires four finite XY corners in perimeter order")
    edges = np.roll(p, -1, axis=0) - p
    turns = np.cross(edges, np.roll(edges, -1, axis=0))
    tolerance = max(float(np.max(np.abs(edges))) ** 2, 1.) * 1e-12
    if np.any(np.abs(turns) <= tolerance):
        raise ValueError("Coincident or collinear bay corners")
    # Every pair of nonadjacent edges must be disjoint. A simple concave
    # polygon has one opposite turn; a crossed quad has two.
    if np.count_nonzero(turns > 0) == 2:
        raise ValueError("Self-intersecting bay quadrilateral")
    return p


def _signed_area(p):
    local = p - p[0]
    return 0.5 * np.sum(np.cross(local, np.roll(local, -1, axis=0)))


def quad_metrics(corners_m):
    """Return area centroid, axis modulo pi, and mean opposite edge lengths."""
    p = _quad(corners_m)
    local = p - p[0]
    nxt = np.roll(local, -1, axis=0)
    cross = np.cross(local, nxt)
    twice_area = cross.sum()
    centroid = p[0] + ((local + nxt) * cross[:, None]).sum(axis=0) / (3 * twice_area)
    edges = nxt - local
    lengths = np.linalg.norm(edges, axis=1)
    dims = (lengths[:2] + lengths[2:]) / 2
    longest = int(np.argmax(dims))
    axis = edges[longest] - edges[longest + 2]
    yaw = (math.atan2(axis[1], axis[0]) + math.pi / 2) % math.pi - math.pi / 2
    return dict(center_m=centroid.tolist(), length_m=float(dims[longest]),
                width_m=float(dims[1 - longest]), yaw_rad=yaw,
                area_m2=float(abs(twice_area) * 0.5))


def _triangles(p):
    total = _signed_area(p)
    pair = (p[[0, 1, 2]], p[[0, 2, 3]])
    if any(_signed_area(t) * total < 0 for t in pair):
        return p[[1, 2, 3]], p[[1, 3, 0]]
    return pair


def polygon_iou(first, second):
    """Intersection over union for two simple quadrilaterals in the same frame."""
    a, b = _quad(first), _quad(second)
    base = a.mean(axis=0)
    intersection = 0.
    for t in _triangles(a - base):
        for u in _triangles(b - base):
            area, _ = cv2.intersectConvexConvex(t.astype('float32'), u.astype('float32'))
            intersection += area
    intersection = max(0., min(intersection, abs(_signed_area(a)), abs(_signed_area(b))))
    return float(intersection / (abs(_signed_area(a)) + abs(_signed_area(b)) - intersection))


def _clamp_integral(y):
    # Antiderivative of clip(y, 0, 1), with continuous slope at the cell edges.
    return np.maximum(y - 1., 0.) + 0.5 * np.clip(y, 0., 1.) ** 2


@dataclass
class OccupancyMap:
    data: np.ndarray  # image row order, cells encoded as Nav2 -1/0/100
    resolution: float
    origin: tuple

    @classmethod
    def load(cls, yaml_path):
        path = Path(yaml_path)
        cfg = yaml.safe_load(path.read_text())
        if cfg.get('mode', 'trinary') != 'trinary':
            raise ValueError("Semantic coverage requires a trinary occupancy map")
        gray = cv2.imread(str(path.parent / cfg['image']), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError(f"Cannot read occupancy image from {path}")
        probability = gray.astype('float64') / 255.
        if not int(cfg['negate']):
            probability = 1. - probability
        cells = np.full(gray.shape, -1, dtype=np.int8)
        cells[probability < cfg['free_thresh']] = 0
        cells[probability > cfg['occupied_thresh']] = 100
        return cls(cells, float(cfg['resolution']), tuple(map(float, cfg['origin'])))

    @property
    def width(self):
        return self.data.shape[1]

    @property
    def height(self):
        return self.data.shape[0]

    @property
    def _rotation(self):
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return np.array([[c, -s], [s, c]])

    def pixel_to_map(self, uv):
        p = np.asarray(uv, dtype='float64')
        local = np.stack((p[..., 0] + 0.5, self.height - 0.5 - p[..., 1]), axis=-1)
        return (local * self.resolution) @ self._rotation.T + self.origin[:2]

    def map_to_pixel(self, xy):
        local = (np.asarray(xy, dtype='float64') - self.origin[:2]) @ self._rotation
        local /= self.resolution
        return np.stack((local[..., 0] - 0.5, self.height - 0.5 - local[..., 1]), axis=-1)

    def coverage(self, corners_m):
        """Fraction of actual polygon area per class, including fractional cells.

        Integrate each oriented polygon edge in every intersected pixel column
        using Green's theorem. Clamping the height to the unit cell gives the
        exact covered area in each row, including concave quads and cut cells.
        """
        p = self.map_to_pixel(_quad(corners_m)) + 0.5  # raster outer-edge coordinates
        polygon_area = abs(_signed_area(p))
        left = max(0, math.floor(p[:, 0].min()))
        right = min(self.width, math.ceil(p[:, 0].max()))
        top = max(0, math.floor(p[:, 1].min()))
        bottom = min(self.height, math.ceil(p[:, 1].max()))
        columns = np.arange(left, right, dtype=float)
        rows = np.arange(top, bottom, dtype=float)[:, None]
        areas = np.zeros((len(rows), len(columns)))
        for a, b in zip(p, np.roll(p, -1, axis=0)):
            dx = b[0] - a[0]
            if dx == 0:
                continue
            lo = np.maximum(columns, min(a[0], b[0]))
            hi = np.minimum(columns + 1, max(a[0], b[0]))
            active = hi > lo
            width = hi[active] - lo[active]
            slope = (b[1] - a[1]) / dx
            y0 = a[1] + (lo[active] - a[0]) * slope - rows
            dy = width * slope
            y1 = y0 + dy
            change = np.abs(dy) > 1e-9
            mean = np.clip((y0 + y1) * 0.5, 0., 1.)
            mean[:, change] = ((_clamp_integral(y1[:, change]) -
                                _clamp_integral(y0[:, change])) / dy[change])
            areas[:, active] += math.copysign(1., dx) * width * mean
        areas = np.abs(areas) / polygon_area
        cells = self.data[top:top + len(rows), left:left + len(columns)]
        free = float(np.clip(areas[cells == 0].sum(), 0, 1))
        occupied = float(np.clip(areas[cells == 100].sum(), 0, 1 - free))
        unknown = 1 - free - occupied
        return dict(free_ratio=free, occupied_ratio=occupied, unknown_ratio=unknown,
                    outside_map_ratio=float(np.clip(1 - areas.sum(), 0, unknown)))
