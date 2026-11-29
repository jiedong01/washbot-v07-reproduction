"""Depth validation, robust neighborhood sampling, and pinhole projection."""

from __future__ import annotations

from dataclasses import dataclass
import math
import warnings

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def validate(self) -> None:
        values = (self.fx, self.fy, self.cx, self.cy)
        if self.width <= 0 or self.height <= 0:
            raise ValueError('camera dimensions must be positive')
        if not all(math.isfinite(value) for value in values):
            raise ValueError('camera intrinsics contain NaN or Inf')
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError('camera focal lengths must be positive')


@dataclass(frozen=True)
class DepthSample:
    valid: bool
    depth_m: float = math.nan
    valid_count: int = 0
    mad_m: float = math.nan


def depth_scale_for_encoding(encoding: str) -> float:
    normalized = encoding.upper()
    if normalized in ('16UC1', 'MONO16'):
        return 0.001
    if normalized == '32FC1':
        return 1.0
    raise ValueError(f'unsupported depth encoding: {encoding}')


def robust_depth_at(
    depth: np.ndarray,
    u: float,
    v: float,
    *,
    scale_to_m: float,
    window_radius: int,
    min_valid_samples: int,
    min_depth_m: float,
    max_depth_m: float,
    max_mad_m: float,
) -> DepthSample:
    if depth.ndim != 2:
        raise ValueError('depth image must be 2D')
    if window_radius < 0 or min_valid_samples < 1:
        raise ValueError('invalid depth window configuration')
    center_u = int(round(float(u)))
    center_v = int(round(float(v)))
    if center_u < 0 or center_u >= depth.shape[1] \
            or center_v < 0 or center_v >= depth.shape[0]:
        return DepthSample(False)
    x0 = max(0, center_u - window_radius)
    x1 = min(depth.shape[1], center_u + window_radius + 1)
    y0 = max(0, center_v - window_radius)
    y1 = min(depth.shape[0], center_v + window_radius + 1)
    values = np.asarray(depth[y0:y1, x0:x1], dtype=np.float64) * scale_to_m
    valid = (
        np.isfinite(values)
        & (values > 0.0)
        & (values >= min_depth_m)
        & (values <= max_depth_m)
    )
    samples = values[valid]
    if samples.size < min_valid_samples:
        return DepthSample(False, valid_count=int(samples.size))
    median = float(np.median(samples))
    mad = float(np.median(np.abs(samples - median)))
    if not math.isfinite(median) or not math.isfinite(mad) or mad > max_mad_m:
        return DepthSample(False, median, int(samples.size), mad)
    return DepthSample(True, median, int(samples.size), mad)


def robust_depth_for_pixels(
    depth: np.ndarray,
    uv: np.ndarray,
    *,
    scale_to_m: float,
    window_radius: int,
    min_valid_samples: int,
    min_depth_m: float,
    max_depth_m: float,
    max_mad_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized median/MAD sampling for many image coordinates."""
    values = np.asarray(depth)
    pixels = np.asarray(uv, dtype=np.float64)
    if values.ndim != 2 or pixels.ndim != 2 or pixels.shape[1] != 2:
        raise ValueError('depth must be 2D and uv must be Nx2')
    if window_radius < 0 or min_valid_samples < 1:
        raise ValueError('invalid depth window configuration')
    if len(pixels) == 0:
        return (
            np.zeros(0, dtype=bool), np.zeros(0),
            np.zeros(0, dtype=np.int64), np.zeros(0))
    centers_u = np.rint(pixels[:, 0]).astype(np.int64)
    centers_v = np.rint(pixels[:, 1]).astype(np.int64)
    offsets_y, offsets_x = np.meshgrid(
        np.arange(-window_radius, window_radius + 1),
        np.arange(-window_radius, window_radius + 1),
        indexing='ij',
    )
    sample_u = centers_u[:, None] + offsets_x.reshape(1, -1)
    sample_v = centers_v[:, None] + offsets_y.reshape(1, -1)
    in_bounds = (
        (sample_u >= 0) & (sample_u < values.shape[1])
        & (sample_v >= 0) & (sample_v < values.shape[0]))
    clipped_u = np.clip(sample_u, 0, values.shape[1] - 1)
    clipped_v = np.clip(sample_v, 0, values.shape[0] - 1)
    windows = values[clipped_v, clipped_u].astype(np.float64) * scale_to_m
    sample_valid = (
        in_bounds & np.isfinite(windows) & (windows > 0.0)
        & (windows >= min_depth_m) & (windows <= max_depth_m))
    windows[~sample_valid] = np.nan
    counts = np.count_nonzero(sample_valid, axis=1)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', category=RuntimeWarning)
        medians = np.nanmedian(windows, axis=1)
        mads = np.nanmedian(np.abs(windows - medians[:, None]), axis=1)
    valid = (
        (counts >= min_valid_samples)
        & np.isfinite(medians)
        & np.isfinite(mads)
        & (mads <= max_mad_m)
    )
    return valid, medians, counts, mads


def project_pixels_to_camera(
    uv: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
) -> np.ndarray:
    intrinsics.validate()
    pixels = np.asarray(uv, dtype=np.float64)
    depths = np.asarray(depth_m, dtype=np.float64).reshape(-1)
    if pixels.ndim != 2 or pixels.shape[1] != 2:
        raise ValueError('uv must have shape Nx2')
    if pixels.shape[0] != depths.shape[0]:
        raise ValueError('uv/depth length mismatch')
    if not np.isfinite(pixels).all() or not np.isfinite(depths).all():
        raise ValueError('uv/depth contains NaN or Inf')
    if np.any(depths <= 0.0):
        raise ValueError('depth must be positive')
    points = np.empty((pixels.shape[0], 3), dtype=np.float64)
    points[:, 2] = depths
    points[:, 0] = (pixels[:, 0] - intrinsics.cx) * depths / intrinsics.fx
    points[:, 1] = (pixels[:, 1] - intrinsics.cy) * depths / intrinsics.fy
    return points
