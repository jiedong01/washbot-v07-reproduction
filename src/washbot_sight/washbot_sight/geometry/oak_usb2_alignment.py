"""Timestamp pairing and calibrated left-depth to RGB reprojection."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Generic, TypeVar

import numpy as np


Payload = TypeVar('Payload')


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    def validate(self) -> None:
        values = (self.fx, self.fy, self.cx, self.cy)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('intrinsics contain NaN or Inf')
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError('focal lengths must be positive')

    def scaled(
        self,
        from_size: tuple[int, int],
        to_size: tuple[int, int],
    ) -> 'Intrinsics':
        self.validate()
        from_width, from_height = from_size
        to_width, to_height = to_size
        if min(from_width, from_height, to_width, to_height) <= 0:
            raise ValueError('image dimensions must be positive')
        if from_size == to_size:
            return self
        scale_x = to_width / float(from_width)
        scale_y = to_height / float(from_height)
        return Intrinsics(
            fx=self.fx * scale_x,
            fy=self.fy * scale_y,
            cx=self.cx * scale_x,
            cy=self.cy * scale_y,
        )


@dataclass(frozen=True)
class StereoCalibration:
    rgb_size: tuple[int, int]
    depth_size: tuple[int, int]
    rgb_intrinsics: Intrinsics
    depth_intrinsics: Intrinsics
    transform_rgb_from_depth: np.ndarray

    def validate(self) -> None:
        if min(*self.rgb_size, *self.depth_size) <= 0:
            raise ValueError('calibration image dimensions must be positive')
        self.rgb_intrinsics.validate()
        self.depth_intrinsics.validate()
        transform = np.asarray(self.transform_rgb_from_depth, dtype=np.float64)
        if transform.shape != (4, 4):
            raise ValueError('depth-to-RGB transform must be 4x4')
        if not np.isfinite(transform).all():
            raise ValueError('depth-to-RGB transform contains NaN or Inf')


@dataclass(frozen=True)
class TimestampedFrame(Generic[Payload]):
    timestamp_seconds: float
    payload: Payload


@dataclass(frozen=True)
class FramePair(Generic[Payload]):
    rgb: TimestampedFrame[Payload]
    depth: TimestampedFrame[Payload]

    @property
    def delta_seconds(self) -> float:
        return abs(self.rgb.timestamp_seconds - self.depth.timestamp_seconds)


class TimestampPairer(Generic[Payload]):
    """Pair two monotonic streams without reusing stale latest frames."""

    def __init__(self, max_delta_seconds: float, max_queue_size: int = 8):
        if not math.isfinite(max_delta_seconds) or max_delta_seconds < 0.0:
            raise ValueError('max timestamp delta must be finite and non-negative')
        if max_queue_size < 1:
            raise ValueError('pairing queue size must be positive')
        self.max_delta_seconds = float(max_delta_seconds)
        self.max_queue_size = int(max_queue_size)
        self._rgb: deque[TimestampedFrame[Payload]] = deque()
        self._depth: deque[TimestampedFrame[Payload]] = deque()
        self.rgb_mismatch_drops = 0
        self.depth_mismatch_drops = 0
        self.rgb_overflow_drops = 0
        self.depth_overflow_drops = 0

    def add_rgb(
        self,
        timestamp_seconds: float,
        payload: Payload,
    ) -> list[FramePair[Payload]]:
        self._append(self._rgb, timestamp_seconds, payload, stream='rgb')
        return self._match()

    def add_depth(
        self,
        timestamp_seconds: float,
        payload: Payload,
    ) -> list[FramePair[Payload]]:
        self._append(self._depth, timestamp_seconds, payload, stream='depth')
        return self._match()

    def _append(
        self,
        target: deque[TimestampedFrame[Payload]],
        timestamp_seconds: float,
        payload: Payload,
        *,
        stream: str,
    ) -> None:
        timestamp = float(timestamp_seconds)
        if not math.isfinite(timestamp):
            raise ValueError('frame timestamp must be finite')
        if target and timestamp < target[-1].timestamp_seconds:
            raise ValueError(f'{stream} timestamps must be monotonic')
        target.append(TimestampedFrame(timestamp, payload))
        while len(target) > self.max_queue_size:
            target.popleft()
            if stream == 'rgb':
                self.rgb_overflow_drops += 1
            else:
                self.depth_overflow_drops += 1

    def _match(self) -> list[FramePair[Payload]]:
        pairs: list[FramePair[Payload]] = []
        while self._rgb and self._depth:
            rgb = self._rgb[0]
            depth = self._depth[0]
            delta = rgb.timestamp_seconds - depth.timestamp_seconds
            if abs(delta) <= self.max_delta_seconds:
                pairs.append(FramePair(self._rgb.popleft(), self._depth.popleft()))
            elif delta < 0.0:
                self._rgb.popleft()
                self.rgb_mismatch_drops += 1
            else:
                self._depth.popleft()
                self.depth_mismatch_drops += 1
        return pairs

    @property
    def pending_rgb(self) -> int:
        return len(self._rgb)

    @property
    def pending_depth(self) -> int:
        return len(self._depth)


def sanitize_depth_mm(
    depth_mm: np.ndarray,
    *,
    min_depth_mm: int,
    max_depth_mm: int,
) -> np.ndarray:
    if min_depth_mm < 1 or max_depth_mm <= min_depth_mm:
        raise ValueError('invalid depth range')
    values = np.asarray(depth_mm)
    if values.ndim != 2:
        raise ValueError('depth image must be 2D')
    output = np.asarray(values, dtype=np.uint16).copy()
    invalid = (
        (output < min_depth_mm)
        | (output > max_depth_mm)
        | (output == np.iinfo(np.uint16).max)
    )
    output[invalid] = 0
    return output


def _dilate_bool_mask(mask: np.ndarray, radius: int) -> np.ndarray:
    if radius <= 0:
        return mask
    dilated = mask.copy()
    height, width = mask.shape
    for shift in range(1, radius + 1):
        dilated[:, shift:] |= mask[:, :width - shift]
        dilated[:, :width - shift] |= mask[:, shift:]
        dilated[shift:, :] |= mask[:height - shift, :]
        dilated[:height - shift, :] |= mask[shift:, :]
    return dilated


def filter_depth_edge_bleeding(
    depth_mm: np.ndarray,
    *,
    max_step_mm: int = 80,
    border_px: int = 8,
    dilate_px: int = 1,
) -> np.ndarray:
    """Zero mixed pixels at depth jumps and an optional image border.

    Stereo/RGB-D edges interpolate foreground and background; those points
    show up as bright streaks when assembled into a colored cloud.
    """
    if max_step_mm < 0:
        raise ValueError('max_step_mm must be >= 0')
    if border_px < 0:
        raise ValueError('border_px must be >= 0')
    if dilate_px < 0:
        raise ValueError('dilate_px must be >= 0')
    output = np.asarray(depth_mm, dtype=np.uint16).copy()
    if output.ndim != 2:
        raise ValueError('depth image must be 2D')
    height, width = output.shape
    if border_px > 0:
        crop = min(int(border_px), height // 4, width // 4)
        if crop > 0:
            output[:crop, :] = 0
            output[-crop:, :] = 0
            output[:, :crop] = 0
            output[:, -crop:] = 0
    if max_step_mm <= 0 or height < 2 or width < 2:
        return output
    depth_i = output.astype(np.int32)
    valid = output > 0
    jump_x = (
        (np.abs(depth_i[:, 1:] - depth_i[:, :-1]) > max_step_mm)
        & valid[:, 1:]
        & valid[:, :-1]
    )
    jump_y = (
        (np.abs(depth_i[1:, :] - depth_i[:-1, :]) > max_step_mm)
        & valid[1:, :]
        & valid[:-1, :]
    )
    bleed = np.zeros((height, width), dtype=bool)
    bleed[:, 1:] |= jump_x
    bleed[:, :-1] |= jump_x
    bleed[1:, :] |= jump_y
    bleed[:-1, :] |= jump_y
    bleed = _dilate_bool_mask(bleed, dilate_px)
    output[bleed] = 0
    return output


def reproject_depth_to_rgb(
    depth_mm: np.ndarray,
    calibration: StereoCalibration,
    *,
    output_size: tuple[int, int] | None = None,
) -> np.ndarray:
    """Forward-splat depth into RGB pixels with a nearest-surface z-buffer."""
    calibration.validate()
    depth = np.asarray(depth_mm, dtype=np.uint16)
    if depth.ndim != 2:
        raise ValueError('depth image must be 2D')
    depth_height, depth_width = depth.shape
    output_width, output_height = output_size or calibration.rgb_size
    if output_width <= 0 or output_height <= 0:
        raise ValueError('output dimensions must be positive')

    depth_intrinsics = calibration.depth_intrinsics.scaled(
        calibration.depth_size, (depth_width, depth_height))
    rgb_intrinsics = calibration.rgb_intrinsics.scaled(
        calibration.rgb_size, (output_width, output_height))
    valid_y, valid_x = np.nonzero(depth)
    if valid_y.size == 0:
        return np.zeros((output_height, output_width), dtype=np.uint16)

    depth_z_m = depth[valid_y, valid_x].astype(np.float64) * 0.001
    depth_x_m = (
        (valid_x.astype(np.float64) - depth_intrinsics.cx)
        * depth_z_m / depth_intrinsics.fx
    )
    depth_y_m = (
        (valid_y.astype(np.float64) - depth_intrinsics.cy)
        * depth_z_m / depth_intrinsics.fy
    )
    points_depth = np.column_stack((depth_x_m, depth_y_m, depth_z_m))
    transform = np.asarray(
        calibration.transform_rgb_from_depth, dtype=np.float64)
    points_rgb = (
        transform[:3, :3] @ points_depth.T
    ).T + transform[:3, 3]
    rgb_z_m = points_rgb[:, 2]
    positive = np.isfinite(rgb_z_m) & (rgb_z_m > 0.01)
    if not np.any(positive):
        return np.zeros((output_height, output_width), dtype=np.uint16)

    points_rgb = points_rgb[positive]
    rgb_z_m = rgb_z_m[positive]
    projected_u = (
        rgb_intrinsics.fx * points_rgb[:, 0] / rgb_z_m
        + rgb_intrinsics.cx
    )
    projected_v = (
        rgb_intrinsics.fy * points_rgb[:, 1] / rgb_z_m
        + rgb_intrinsics.cy
    )
    pixel_u = np.rint(projected_u).astype(np.int64)
    pixel_v = np.rint(projected_v).astype(np.int64)
    depth_out_mm = np.rint(rgb_z_m * 1000.0).astype(np.int64)
    inside = (
        (pixel_u >= 0)
        & (pixel_u < output_width)
        & (pixel_v >= 0)
        & (pixel_v < output_height)
        & (depth_out_mm > 0)
        & (depth_out_mm < np.iinfo(np.uint16).max)
    )
    if not np.any(inside):
        return np.zeros((output_height, output_width), dtype=np.uint16)

    flat_indices = (
        pixel_v[inside] * output_width + pixel_u[inside]
    )
    z_buffer = np.full(
        output_width * output_height,
        np.iinfo(np.uint16).max,
        dtype=np.uint16,
    )
    np.minimum.at(
        z_buffer,
        flat_indices,
        depth_out_mm[inside].astype(np.uint16),
    )
    z_buffer[z_buffer == np.iinfo(np.uint16).max] = 0
    return z_buffer.reshape(output_height, output_width)
