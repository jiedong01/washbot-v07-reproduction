"""Majority-vote voxel accumulator for map-frame tagged point clouds."""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np


@dataclass
class _VoxelState:
    tag_votes: dict[int, int] = field(default_factory=dict)
    rgb_sum: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rgb_count: int = 0

    def add(self, tag: int, rgb: np.ndarray) -> None:
        tag_int = int(tag)
        self.tag_votes[tag_int] = self.tag_votes.get(tag_int, 0) + 1
        self.rgb_sum += np.asarray(rgb, dtype=np.float64)
        self.rgb_count += 1

    def dominant_tag(self) -> int:
        if not self.tag_votes:
            return 0
        return max(self.tag_votes.items(), key=lambda item: item[1])[0]

    def mean_rgb_for_tag(self, tag: int) -> np.ndarray:
        if self.rgb_count <= 0:
            return np.zeros(3, dtype=np.uint8)
        return np.clip(self.rgb_sum / self.rgb_count, 0, 255).astype(np.uint8)


class VoxelCloudAccumulator:
    """Fuse tagged points into a fixed-size voxel grid using majority vote."""

    def __init__(self, voxel_size_m: float = 0.05) -> None:
        if voxel_size_m <= 0.0:
            raise ValueError('voxel_size_m must be positive')
        self.voxel_size_m = float(voxel_size_m)
        self._voxels: dict[tuple[int, int, int], _VoxelState] = {}

    def clear(self) -> None:
        self._voxels.clear()

    def __len__(self) -> int:
        return len(self._voxels)

    def _key(self, point: np.ndarray) -> tuple[int, int, int]:
        scaled = np.floor(np.asarray(point, dtype=np.float64) / self.voxel_size_m).astype(int)
        return int(scaled[0]), int(scaled[1]), int(scaled[2])

    def update(
        self,
        points_map: np.ndarray,
        colors_rgb: np.ndarray,
        tags: np.ndarray,
    ) -> None:
        points = np.asarray(points_map, dtype=np.float64)
        colors = np.asarray(colors_rgb, dtype=np.uint8)
        tag_values = np.asarray(tags, dtype=np.uint8).reshape(-1)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError('points_map must have shape Nx3')
        if len(points) != len(colors) or len(points) != len(tag_values):
            raise ValueError('points/colors/tags length mismatch')
        for point, rgb, tag in zip(points, colors, tag_values):
            if not np.isfinite(point).all():
                continue
            key = self._key(point)
            state = self._voxels.get(key)
            if state is None:
                state = _VoxelState()
                self._voxels[key] = state
            state.add(int(tag), rgb)

    def to_arrays(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if not self._voxels:
            return (
                np.zeros((0, 3), dtype=np.float32),
                np.zeros((0, 3), dtype=np.uint8),
                np.zeros(0, dtype=np.uint8),
            )
        points = []
        colors = []
        tags = []
        scale = self.voxel_size_m
        for key, state in self._voxels.items():
            tag = state.dominant_tag()
            center = np.array(
                [(key[0] + 0.5) * scale, (key[1] + 0.5) * scale, (key[2] + 0.5) * scale],
                dtype=np.float32,
            )
            points.append(center)
            colors.append(state.mean_rgb_for_tag(tag))
            tags.append(tag)
        return (
            np.vstack(points),
            np.vstack(colors),
            np.asarray(tags, dtype=np.uint8),
        )
