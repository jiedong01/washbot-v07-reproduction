"""Per-class mask pixels + aligned depth to map-frame tagged point clouds."""

from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Sequence

import numpy as np
from geometry_msgs.msg import Point32, TransformStamped

from washbot_sight.geometry.camera_geometry import (
    CameraIntrinsics,
    depth_scale_for_encoding,
    project_pixels_to_camera,
    robust_depth_for_pixels,
)
from washbot_sight.geometry.frame_context import PreprocessMetadata
from washbot_sight.geometry.mask_geometry import sample_component_pixels
from washbot_sight.perception.transform_utils import transform_point


class PartCloudDrop(RuntimeError):
    def __init__(self, reason: str, detail: str = ''):
        self.reason = reason
        self.detail = detail
        super().__init__(f'{reason}{": " + detail if detail else ""}')


@dataclass(frozen=True)
class PartCloudExtractorConfig:
    part_class_ids: tuple[int, ...] = (2, 3, 4, 5, 6, 7)
    sample_stride_px: int = 2
    min_part_pixels: int = 100
    max_rgb_depth_dt_ms: float = 20.0
    depth_window_radius_px: int = 2
    min_depth_window_samples: int = 3
    max_depth_window_mad_m: float = 0.20
    min_vehicle_depth_m: float = 0.30
    max_vehicle_depth_m: float = 15.0
    min_valid_depth_ratio: float = 0.10
    min_part_points: int = 10


@dataclass(frozen=True)
class PartSummary:
    class_id: int
    label: str
    point_count: int
    centroid_map: tuple[float, float, float]
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]


@dataclass
class PartCloudResult:
    stamp_ns: int
    camera_frame: str
    map_frame: str
    points_map: np.ndarray
    colors_rgb: np.ndarray
    tags: np.ndarray
    parts: dict[str, PartSummary] = field(default_factory=dict)
    diagnostics: dict[str, object] = field(default_factory=dict)


def transform_points_xyz(
    points: np.ndarray,
    transform: TransformStamped,
) -> np.ndarray:
    values = np.asarray(points, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 3:
        raise ValueError('points must have shape Nx3')
    if not np.isfinite(values).all():
        raise ValueError('points contain NaN or Inf')
    output = np.empty_like(values)
    for index, row in enumerate(values):
        source = Point32(
            x=float(row[0]), y=float(row[1]), z=float(row[2]))
        mapped = transform_point(source, transform)
        output[index, 0] = float(mapped.x)
        output[index, 1] = float(mapped.y)
        output[index, 2] = float(mapped.z)
    return output


def _sample_bgr_rgb(bgr: np.ndarray, uv: np.ndarray) -> np.ndarray:
    image = np.asarray(bgr)
    pixels = np.asarray(uv, dtype=np.float64)
    centers_u = np.rint(pixels[:, 0]).astype(np.int64)
    centers_v = np.rint(pixels[:, 1]).astype(np.int64)
    centers_u = np.clip(centers_u, 0, image.shape[1] - 1)
    centers_v = np.clip(centers_v, 0, image.shape[0] - 1)
    bgr_samples = image[centers_v, centers_u]
    return bgr_samples[:, ::-1].astype(np.uint8)


def _summarize_part(
    label: str,
    class_id: int,
    points_map: np.ndarray,
) -> PartSummary:
    centroid = np.mean(points_map, axis=0)
    bbox_min = np.min(points_map, axis=0)
    bbox_max = np.max(points_map, axis=0)
    return PartSummary(
        class_id=int(class_id),
        label=label,
        point_count=int(len(points_map)),
        centroid_map=(
            float(centroid[0]),
            float(centroid[1]),
            float(centroid[2]),
        ),
        bbox_min=(
            float(bbox_min[0]),
            float(bbox_min[1]),
            float(bbox_min[2]),
        ),
        bbox_max=(
            float(bbox_max[0]),
            float(bbox_max[1]),
            float(bbox_max[2]),
        ),
    )


class PartTaggedCloudExtractor:
    def __init__(
        self,
        config: PartCloudExtractorConfig,
        labels: Sequence[str],
    ) -> None:
        self.config = config
        self.labels = tuple(str(label) for label in labels)

    def _label_for_class(self, class_id: int) -> str:
        if 0 <= int(class_id) < len(self.labels):
            return self.labels[int(class_id)]
        return str(int(class_id))

    def extract(
        self,
        *,
        mask: np.ndarray,
        bgr: np.ndarray,
        depth: np.ndarray,
        depth_encoding: str,
        intrinsics: CameraIntrinsics,
        preprocess: PreprocessMetadata,
        transform_map_camera: TransformStamped,
        image_stamp_ns: int,
        depth_stamp_ns: int,
        image_frame: str,
        depth_frame: str,
        camera_info_frame: str,
        depth_aligned_to_rgb: bool,
        map_frame: str,
    ) -> PartCloudResult:
        started = time.perf_counter()
        if image_stamp_ns <= 0 or depth_stamp_ns <= 0:
            raise PartCloudDrop('INVALID_TIMESTAMP')
        if not image_frame or image_frame.startswith('/'):
            raise PartCloudDrop('INVALID_FRAME', f'image={image_frame!r}')
        if depth_frame != image_frame or camera_info_frame != image_frame:
            raise PartCloudDrop('INVALID_FRAME')
        delta_ms = abs(image_stamp_ns - depth_stamp_ns) / 1_000_000.0
        if delta_ms > self.config.max_rgb_depth_dt_ms:
            raise PartCloudDrop('RGB_DEPTH_TIME_MISMATCH', f'dt_ms={delta_ms:.3f}')
        if not depth_aligned_to_rgb:
            raise PartCloudDrop('DEPTH_NOT_ALIGNED')
        if depth is None or np.asarray(depth).size == 0:
            raise PartCloudDrop('NO_DEPTH')

        intrinsics.validate()
        mask_values = np.asarray(mask)
        if mask_values.shape != (
                preprocess.model_height, preprocess.model_width):
            raise PartCloudDrop('INVALID_MASK')
        if bgr.shape[:2] != (intrinsics.height, intrinsics.width):
            raise PartCloudDrop('INVALID_RGB')
        if depth.shape != (intrinsics.height, intrinsics.width):
            raise PartCloudDrop('DEPTH_NOT_ALIGNED')
        if transform_map_camera.header.frame_id != map_frame:
            raise PartCloudDrop('INVALID_TRANSFORM')
        if transform_map_camera.child_frame_id != image_frame:
            raise PartCloudDrop('INVALID_TRANSFORM')

        scale = depth_scale_for_encoding(depth_encoding)
        all_points: list[np.ndarray] = []
        all_colors: list[np.ndarray] = []
        all_tags: list[np.ndarray] = []
        parts: dict[str, PartSummary] = {}
        per_class: dict[str, object] = {}

        for class_id in self.config.part_class_ids:
            label = self._label_for_class(class_id)
            component_mask = (mask_values == int(class_id)).astype(np.uint8)
            pixel_count = int(np.count_nonzero(component_mask))
            if pixel_count < self.config.min_part_pixels:
                per_class[label] = {'status': 'INSUFFICIENT_MASK', 'pixel_count': pixel_count}
                continue

            model_uv = sample_component_pixels(
                component_mask, self.config.sample_stride_px)
            source_uv, in_source = preprocess.model_uv_to_source_uv(model_uv)
            source_uv = source_uv[in_source]
            if len(source_uv) == 0:
                continue

            depth_valid, median_depths, _, _ = robust_depth_for_pixels(
                depth,
                source_uv,
                scale_to_m=scale,
                window_radius=self.config.depth_window_radius_px,
                min_valid_samples=self.config.min_depth_window_samples,
                min_depth_m=self.config.min_vehicle_depth_m,
                max_depth_m=self.config.max_vehicle_depth_m,
                max_mad_m=self.config.max_depth_window_mad_m,
            )
            valid_uv = source_uv[depth_valid]
            valid_depth = median_depths[depth_valid]
            valid_ratio = len(valid_uv) / max(len(source_uv), 1)
            if (
                len(valid_uv) < self.config.min_part_points
                or valid_ratio < self.config.min_valid_depth_ratio
            ):
                per_class[label] = {
                    'status': 'INSUFFICIENT_DEPTH',
                    'valid_depth_points': len(valid_uv),
                }
                continue

            points_camera = project_pixels_to_camera(
                valid_uv, valid_depth, intrinsics)
            points_map = transform_points_xyz(points_camera, transform_map_camera)
            colors = _sample_bgr_rgb(bgr, valid_uv)
            tags = np.full(len(points_map), int(class_id), dtype=np.uint8)
            parts[label] = _summarize_part(label, class_id, points_map)
            all_points.append(points_map)
            all_colors.append(colors)
            all_tags.append(tags)
            per_class[label] = {'status': 'OK', 'valid_depth_points': len(valid_uv)}

        if not all_points:
            raise PartCloudDrop('NO_PART_POINTS')

        return PartCloudResult(
            stamp_ns=image_stamp_ns,
            camera_frame=image_frame,
            map_frame=map_frame,
            points_map=np.vstack(all_points),
            colors_rgb=np.vstack(all_colors),
            tags=np.concatenate(all_tags),
            parts=parts,
            diagnostics={
                'image_stamp_ns': image_stamp_ns,
                'processing_ms': (time.perf_counter() - started) * 1000.0,
                'per_class': per_class,
            },
        )


def result_to_snapshot_dict(
    result: PartCloudResult,
    *,
    model_name: str,
    input_size: Sequence[int],
    preprocess_mode: str,
    accumulated_total_points: int,
) -> dict[str, object]:
    parts_payload = {
        label: {
            'class_id': summary.class_id,
            'point_count': summary.point_count,
            'centroid_map': list(summary.centroid_map),
            'bbox_min': list(summary.bbox_min),
            'bbox_max': list(summary.bbox_max),
        }
        for label, summary in result.parts.items()
    }
    return {
        'map_frame': result.map_frame,
        'capture_stamp_ns': result.stamp_ns,
        'camera_frame': result.camera_frame,
        'model': model_name,
        'input_size': [int(v) for v in input_size],
        'preprocess_mode': preprocess_mode,
        'frame_points': int(len(result.points_map)),
        'accumulated_total_points': int(accumulated_total_points),
        'parts': parts_payload,
        'diagnostics': result.diagnostics,
    }


def snapshot_dict_to_yaml_text(payload: dict[str, object]) -> str:
    import yaml

    return yaml.safe_dump(payload, sort_keys=False, allow_unicode=True)
