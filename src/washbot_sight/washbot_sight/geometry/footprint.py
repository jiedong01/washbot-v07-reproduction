"""Explicit ground-plane projection and robust convex vehicle footprint."""

from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class GroundPlane:
    normal_xyz: tuple[float, float, float]
    offset_m: float
    axis_hint_xyz: tuple[float, float, float] = (1.0, 0.0, 0.0)

    def normalized(self) -> tuple[np.ndarray, float, np.ndarray, np.ndarray, np.ndarray]:
        normal = np.asarray(self.normal_xyz, dtype=np.float64)
        hint = np.asarray(self.axis_hint_xyz, dtype=np.float64)
        if normal.shape != (3,) or hint.shape != (3,):
            raise ValueError('ground vectors must contain three values')
        if not np.isfinite(normal).all() or not np.isfinite(hint).all() \
                or not math.isfinite(self.offset_m):
            raise ValueError('ground plane contains NaN or Inf')
        norm = float(np.linalg.norm(normal))
        if norm <= 1e-9:
            raise ValueError('ground normal has zero norm')
        normal /= norm
        offset = float(self.offset_m) / norm
        axis_u = hint - normal * float(np.dot(hint, normal))
        if np.linalg.norm(axis_u) <= 1e-9:
            candidates = (np.array([1.0, 0.0, 0.0]),
                          np.array([0.0, 1.0, 0.0]),
                          np.array([0.0, 0.0, 1.0]))
            axis_u = min(candidates, key=lambda item: abs(float(np.dot(item, normal))))
            axis_u = axis_u - normal * float(np.dot(axis_u, normal))
        axis_u /= np.linalg.norm(axis_u)
        axis_v = np.cross(normal, axis_u)
        axis_v /= np.linalg.norm(axis_v)
        origin = -offset * normal
        return normal, offset, axis_u, axis_v, origin


def project_to_ground(
    points_xyz: np.ndarray,
    plane: GroundPlane,
) -> tuple[np.ndarray, np.ndarray, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    points = np.asarray(points_xyz, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('metric points must be finite Nx3')
    normal, offset, axis_u, axis_v, origin = plane.normalized()
    distances = points @ normal + offset
    projected = points - distances[:, None] * normal[None, :]
    relative = projected - origin[None, :]
    uv = np.column_stack((relative @ axis_u, relative @ axis_v))
    return projected, uv, (axis_u, axis_v, origin)


def filter_isolated_grid_points(
    uv: np.ndarray,
    *,
    cell_size_m: float,
    min_neighbors: int,
) -> np.ndarray:
    points = np.asarray(uv, dtype=np.float64)
    if cell_size_m <= 0.0 or min_neighbors < 1:
        raise ValueError('invalid grid outlier configuration')
    if len(points) == 0:
        return np.zeros(0, dtype=bool)
    cells = np.floor(points / cell_size_m).astype(np.int64)
    counts: dict[tuple[int, int], int] = {}
    for cell in cells:
        key = (int(cell[0]), int(cell[1]))
        counts[key] = counts.get(key, 0) + 1
    keep = np.zeros(len(points), dtype=bool)
    for index, cell in enumerate(cells):
        neighbors = 0
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                neighbors += counts.get((int(cell[0] + dx), int(cell[1] + dy)), 0)
        keep[index] = neighbors >= min_neighbors
    return keep


def signed_area(uv: np.ndarray) -> float:
    points = np.asarray(uv, dtype=np.float64)
    if len(points) < 3:
        return 0.0
    following = np.roll(points, -1, axis=0)
    return 0.5 * float(np.sum(
        points[:, 0] * following[:, 1] - following[:, 0] * points[:, 1]))


def has_self_intersection(uv: np.ndarray) -> bool:
    points = np.asarray(uv, dtype=np.float64)
    count = len(points)
    if count < 4:
        return False

    def orientation(a, b, c):
        return float(np.cross(b - a, c - a))

    for first in range(count):
        a = points[first]
        b = points[(first + 1) % count]
        for second in range(first + 1, count):
            if second in (first, (first + 1) % count) \
                    or (second + 1) % count in (first, (first + 1) % count):
                continue
            c = points[second]
            d = points[(second + 1) % count]
            o1 = orientation(a, b, c)
            o2 = orientation(a, b, d)
            o3 = orientation(c, d, a)
            o4 = orientation(c, d, b)
            if o1 * o2 < 0.0 and o3 * o4 < 0.0:
                return True
    return False


def build_convex_footprint(
    points_xyz: np.ndarray,
    plane: GroundPlane,
    *,
    cell_size_m: float,
    min_neighbors: int,
    hull_epsilon_m: float,
) -> tuple[np.ndarray, np.ndarray, int]:
    _, uv, basis = project_to_ground(points_xyz, plane)
    keep = filter_isolated_grid_points(
        uv, cell_size_m=cell_size_m, min_neighbors=min_neighbors)
    filtered = uv[keep]
    if len(filtered) < 3:
        raise ValueError('fewer than three ground points after outlier filtering')
    hull = cv2.convexHull(filtered.astype(np.float32)).reshape(-1, 2).astype(np.float64)
    if hull_epsilon_m > 0.0 and len(hull) > 3:
        simplified = cv2.approxPolyDP(
            hull.astype(np.float32).reshape(-1, 1, 2),
            hull_epsilon_m,
            closed=True,
        ).reshape(-1, 2).astype(np.float64)
        if len(simplified) >= 3:
            hull = simplified
    if len(hull) < 3 or abs(signed_area(hull)) <= 1e-9 \
            or has_self_intersection(hull):
        raise ValueError('invalid or degenerate convex hull')
    axis_u, axis_v, origin = basis
    polygon_xyz = (
        origin[None, :]
        + hull[:, 0, None] * axis_u[None, :]
        + hull[:, 1, None] * axis_v[None, :]
    )
    return polygon_xyz, hull, int(np.count_nonzero(keep))
