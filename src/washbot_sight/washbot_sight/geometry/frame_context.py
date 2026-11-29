"""Explicit timestamp, frame, preprocess, and bounded-context primitives."""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import math

import numpy as np


def acquisition_stamp_to_ros_nanoseconds(
    *,
    packet_clock_seconds: float,
    depthai_clock_now_seconds: float,
    ros_clock_now_ns: int,
    max_age_seconds: float = 5.0,
) -> int:
    """Map DepthAI's host-steady acquisition time into the active ROS clock.

    DepthAI ``ImgFrame.getTimestamp()`` is related to ``dai.Clock.now()`` and
    is not a Unix epoch. Preserve the measured frame age and subtract it from
    the current ROS clock instead of writing monotonic seconds into Header.
    """
    values = (packet_clock_seconds, depthai_clock_now_seconds, max_age_seconds)
    if not all(math.isfinite(value) for value in values) or ros_clock_now_ns <= 0:
        raise ValueError('timestamp mapping inputs are invalid')
    age = depthai_clock_now_seconds - packet_clock_seconds
    if age < -0.001 or age > max_age_seconds:
        raise ValueError(f'packet age outside mapping bounds: {age:.6f}s')
    age = max(age, 0.0)
    mapped = int(ros_clock_now_ns - round(age * 1_000_000_000.0))
    if mapped <= 0:
        raise ValueError('mapped ROS acquisition stamp is non-positive')
    return mapped


@dataclass(frozen=True)
class PreprocessMetadata:
    source_width: int
    source_height: int
    model_width: int
    model_height: int
    resize_scale_x: float
    resize_scale_y: float
    crop_x: float = 0.0
    crop_y: float = 0.0
    pad_left: float = 0.0
    pad_top: float = 0.0
    mode: str = 'stretch'

    @classmethod
    def from_sizes(
        cls,
        source_width: int,
        source_height: int,
        model_width: int,
        model_height: int,
        mode: str,
    ) -> 'PreprocessMetadata':
        dimensions = (source_width, source_height, model_width, model_height)
        if any(int(value) <= 0 for value in dimensions):
            raise ValueError('source and model dimensions must be positive')
        normalized_mode = str(mode).lower()
        if normalized_mode == 'stretch':
            return cls(
                source_width, source_height, model_width, model_height,
                model_width / source_width,
                model_height / source_height,
                mode=normalized_mode,
            )
        if normalized_mode == 'letterbox':
            scale = min(model_width / source_width, model_height / source_height)
            resized_width = max(1, int(round(source_width * scale)))
            resized_height = max(1, int(round(source_height * scale)))
            return cls(
                source_width, source_height, model_width, model_height,
                resized_width / source_width,
                resized_height / source_height,
                pad_left=(model_width - resized_width) / 2.0,
                pad_top=(model_height - resized_height) / 2.0,
                mode=normalized_mode,
            )
        if normalized_mode == 'crop':
            scale = max(model_width / source_width, model_height / source_height)
            resized_width = max(1, int(round(source_width * scale)))
            resized_height = max(1, int(round(source_height * scale)))
            return cls(
                source_width, source_height, model_width, model_height,
                resized_width / source_width,
                resized_height / source_height,
                crop_x=(resized_width - model_width) / 2.0,
                crop_y=(resized_height - model_height) / 2.0,
                mode=normalized_mode,
            )
        raise ValueError(f'unsupported preprocess mode: {mode}')

    def _validate(self) -> None:
        values = (
            self.resize_scale_x, self.resize_scale_y,
            self.crop_x, self.crop_y, self.pad_left, self.pad_top,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError('preprocess metadata contains NaN or Inf')
        if self.resize_scale_x <= 0.0 or self.resize_scale_y <= 0.0:
            raise ValueError('resize scales must be positive')

    def source_uv_to_model_uv(self, uv: np.ndarray) -> np.ndarray:
        """Map continuous source pixel centers to model pixel centers."""
        self._validate()
        points = np.asarray(uv, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 2:
            raise ValueError('uv must have shape Nx2')
        result = np.empty_like(points)
        result[:, 0] = (
            (points[:, 0] + 0.5) * self.resize_scale_x - 0.5
            - self.crop_x + self.pad_left
        )
        result[:, 1] = (
            (points[:, 1] + 0.5) * self.resize_scale_y - 0.5
            - self.crop_y + self.pad_top
        )
        return result

    def model_uv_to_source_uv(self, uv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Invert model coordinates and return points plus in-source validity."""
        self._validate()
        points = np.asarray(uv, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 2:
            raise ValueError('uv must have shape Nx2')
        result = np.empty_like(points)
        result[:, 0] = (
            (points[:, 0] - self.pad_left + self.crop_x + 0.5)
            / self.resize_scale_x - 0.5
        )
        result[:, 1] = (
            (points[:, 1] - self.pad_top + self.crop_y + 0.5)
            / self.resize_scale_y - 0.5
        )
        valid = (
            (result[:, 0] >= -0.5)
            & (result[:, 0] < self.source_width - 0.5)
            & (result[:, 1] >= -0.5)
            & (result[:, 1] < self.source_height - 0.5)
        )
        return result, valid


@dataclass
class PerceptionFrameContext:
    rgb_stamp_ns: int
    rgb_frame_id: str
    sequence_id: int
    rgb_width: int
    rgb_height: int
    preprocess: PreprocessMetadata
    depth_stamp_ns: int | None = None
    depth_frame_id: str | None = None

    def validate_source(self) -> None:
        if self.rgb_stamp_ns <= 0:
            raise ValueError('INVALID_TIMESTAMP')
        if not self.rgb_frame_id or self.rgb_frame_id.startswith('/'):
            raise ValueError('INVALID_FRAME')
        if self.rgb_width <= 0 or self.rgb_height <= 0:
            raise ValueError('INVALID_RGB_SIZE')


class BoundedFrameContextCache:
    """Bound inference contexts by count and acquisition-time age."""

    def __init__(self, max_size: int = 12, max_age_ns: int = 2_000_000_000):
        if max_size < 1 or max_age_ns < 1:
            raise ValueError('cache limits must be positive')
        self.max_size = int(max_size)
        self.max_age_ns = int(max_age_ns)
        self._values: OrderedDict[tuple[int, int], PerceptionFrameContext] = (
            OrderedDict())
        self.evicted_count = 0

    def put(self, context: PerceptionFrameContext) -> tuple[int, int]:
        context.validate_source()
        key = (int(context.rgb_stamp_ns), int(context.sequence_id))
        self._values[key] = context
        self._values.move_to_end(key)
        newest = context.rgb_stamp_ns
        stale = [
            item_key for item_key, value in self._values.items()
            if newest - value.rgb_stamp_ns > self.max_age_ns
        ]
        for item_key in stale:
            self._values.pop(item_key, None)
            self.evicted_count += 1
        while len(self._values) > self.max_size:
            self._values.popitem(last=False)
            self.evicted_count += 1
        return key

    def pop(self, stamp_ns: int, sequence_id: int) -> PerceptionFrameContext | None:
        return self._values.pop((int(stamp_ns), int(sequence_id)), None)

    def __len__(self) -> int:
        return len(self._values)
