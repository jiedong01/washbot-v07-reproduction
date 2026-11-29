"""Single-frame mask + aligned depth + intrinsics to metric footprint."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import time

import numpy as np

from .camera_geometry import (
    CameraIntrinsics,
    depth_scale_for_encoding,
    project_pixels_to_camera,
    robust_depth_for_pixels,
)
from .footprint import GroundPlane, build_convex_footprint, signed_area
from .frame_context import PreprocessMetadata
from .mask_geometry import sample_component_pixels, select_vehicle_component


class GeometryDrop(RuntimeError):
    def __init__(self, reason: str, detail: str = ''):
        self.reason = reason
        self.detail = detail
        super().__init__(f'{reason}{": " + detail if detail else ""}')


@dataclass(frozen=True)
class ExtractorConfig:
    vehicle_class_ids: tuple[int, ...] = tuple(range(1, 14))
    component_strategy: str = 'largest'
    min_component_area_px: int = 500
    min_contour_area_px: float = 500.0
    contour_epsilon_px: float = 2.0
    max_rgb_depth_dt_ms: float = 20.0
    depth_window_radius_px: int = 2
    min_depth_window_samples: int = 3
    max_depth_window_mad_m: float = 0.20
    min_vehicle_depth_m: float = 0.30
    max_vehicle_depth_m: float = 15.0
    sample_stride_px: int = 4
    min_valid_depth_ratio: float = 0.20
    min_metric_points: int = 30
    outlier_grid_cell_m: float = 0.15
    min_grid_neighbors: int = 3
    hull_epsilon_m: float = 0.03
    min_polygon_area_m2: float = 0.50
    max_polygon_area_m2: float = 40.0


@dataclass
class ExtractionResult:
    polygon_xyz: np.ndarray
    ground_polygon_uv: np.ndarray
    metric_points_xyz: np.ndarray
    selected_mask: np.ndarray
    contour_uv: np.ndarray
    stamp_ns: int
    frame_id: str
    diagnostics: dict[str, object] = field(default_factory=dict)


class VehiclePolygonExtractor:
    def __init__(self, config: ExtractorConfig):
        self.config = config
        self._validate_config()

    def _validate_config(self) -> None:
        cfg = self.config
        if not cfg.vehicle_class_ids:
            raise ValueError('vehicle class IDs are empty')
        if cfg.max_rgb_depth_dt_ms < 0.0:
            raise ValueError('timestamp tolerance must be non-negative')
        if not 0.0 <= cfg.min_valid_depth_ratio <= 1.0:
            raise ValueError('min_valid_depth_ratio must be in [0,1]')
        if cfg.min_metric_points < 3:
            raise ValueError('min_metric_points must be >= 3')
        if cfg.min_polygon_area_m2 <= 0.0 \
                or cfg.max_polygon_area_m2 <= cfg.min_polygon_area_m2:
            raise ValueError('polygon area gates are invalid')

    def extract(
        self,
        *,
        mask: np.ndarray,
        depth: np.ndarray,
        depth_encoding: str,
        intrinsics: CameraIntrinsics,
        preprocess: PreprocessMetadata,
        image_stamp_ns: int,
        depth_stamp_ns: int,
        image_frame: str,
        depth_frame: str,
        camera_info_frame: str,
        depth_aligned_to_rgb: bool,
        ground_plane: GroundPlane | None,
    ) -> ExtractionResult:
        started = time.perf_counter()
        if image_stamp_ns <= 0 or depth_stamp_ns <= 0:
            raise GeometryDrop('INVALID_TIMESTAMP')
        if not image_frame or image_frame.startswith('/') \
                or depth_frame != image_frame or camera_info_frame != image_frame:
            raise GeometryDrop('INVALID_FRAME', (
                f'image={image_frame!r} depth={depth_frame!r} '
                f'camera_info={camera_info_frame!r}'))
        delta_ms = abs(image_stamp_ns - depth_stamp_ns) / 1_000_000.0
        if delta_ms > self.config.max_rgb_depth_dt_ms:
            raise GeometryDrop(
                'RGB_DEPTH_TIME_MISMATCH', f'dt_ms={delta_ms:.3f}')
        if not depth_aligned_to_rgb:
            raise GeometryDrop('DEPTH_NOT_ALIGNED')
        if depth is None or np.asarray(depth).size == 0:
            raise GeometryDrop('NO_DEPTH')
        if ground_plane is None:
            raise GeometryDrop('NO_GROUND_PLANE')

        intrinsics.validate()
        if depth.shape != (intrinsics.height, intrinsics.width):
            raise GeometryDrop(
                'DEPTH_NOT_ALIGNED',
                f'depth={depth.shape} camera={intrinsics.height}x{intrinsics.width}')
        if (preprocess.source_width, preprocess.source_height) != (
                intrinsics.width, intrinsics.height):
            raise GeometryDrop('NO_CAMERA_INFO', 'CameraInfo/source size mismatch')
        if np.asarray(mask).shape != (
                preprocess.model_height, preprocess.model_width):
            raise GeometryDrop('INVALID_MASK', (
                f'mask={np.asarray(mask).shape} '
                f'model={preprocess.model_height}x{preprocess.model_width}'))

        try:
            selection = select_vehicle_component(
                mask,
                vehicle_class_ids=self.config.vehicle_class_ids,
                min_component_area_px=self.config.min_component_area_px,
                min_contour_area_px=self.config.min_contour_area_px,
                contour_epsilon_px=self.config.contour_epsilon_px,
                strategy=self.config.component_strategy,
            )
        except ValueError as exception:
            raise GeometryDrop('INVALID_MASK', str(exception)) from exception
        if selection is None:
            if np.count_nonzero(np.isin(mask, self.config.vehicle_class_ids)) == 0:
                raise GeometryDrop('NO_VEHICLE_MASK')
            raise GeometryDrop('GEOMETRY_DEGENERATE', 'no valid component/contour')

        model_uv = sample_component_pixels(
            selection.component_mask, self.config.sample_stride_px)
        if len(model_uv) == 0:
            raise GeometryDrop('INSUFFICIENT_DEPTH', 'no sampled vehicle pixels')
        source_uv, in_source = preprocess.model_uv_to_source_uv(model_uv)
        source_uv = source_uv[in_source]
        candidate_count = len(source_uv)
        if candidate_count == 0:
            raise GeometryDrop('INVALID_MASK', 'all samples map outside source RGB')

        try:
            scale = depth_scale_for_encoding(depth_encoding)
        except ValueError as exception:
            raise GeometryDrop('NO_DEPTH', str(exception)) from exception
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
        invalid_depth_points = int(candidate_count - len(valid_uv))
        valid_depth_ratio = len(valid_uv) / candidate_count
        if len(valid_uv) < self.config.min_metric_points \
                or valid_depth_ratio < self.config.min_valid_depth_ratio:
            raise GeometryDrop('INSUFFICIENT_DEPTH', (
                f'valid={len(valid_uv)}/{candidate_count} '
                f'ratio={valid_depth_ratio:.3f}'))

        try:
            metric_points = project_pixels_to_camera(
                valid_uv, valid_depth, intrinsics)
            polygon_xyz, polygon_uv, filtered_count = build_convex_footprint(
                metric_points,
                ground_plane,
                cell_size_m=self.config.outlier_grid_cell_m,
                min_neighbors=self.config.min_grid_neighbors,
                hull_epsilon_m=self.config.hull_epsilon_m,
            )
        except ValueError as exception:
            raise GeometryDrop('GEOMETRY_DEGENERATE', str(exception)) from exception

        area = abs(signed_area(polygon_uv))
        if not math.isfinite(area) or area < self.config.min_polygon_area_m2 \
                or area > self.config.max_polygon_area_m2:
            raise GeometryDrop('POLYGON_INVALID', f'area_m2={area:.6f}')
        if len(polygon_xyz) < 3 or not np.isfinite(polygon_xyz).all():
            raise GeometryDrop('POLYGON_INVALID', 'non-finite or fewer than 3 points')
        centroid = np.mean(polygon_xyz, axis=0)
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        diagnostics = {
            'image_stamp_ns': image_stamp_ns,
            'image_frame': image_frame,
            'mask_resolution': f'{mask.shape[1]}x{mask.shape[0]}',
            'source_resolution': (
                f'{preprocess.source_width}x{preprocess.source_height}'),
            'depth_resolution': f'{depth.shape[1]}x{depth.shape[0]}',
            'rgb_depth_dt_ms': delta_ms,
            'vehicle_pixels': selection.vehicle_pixels,
            'component_pixels': selection.component_area_px,
            'contour_points': len(selection.simplified_contour),
            'valid_depth_points': len(valid_uv),
            'invalid_depth_points': invalid_depth_points,
            'metric_points': len(metric_points),
            'filtered_metric_points': filtered_count,
            'polygon_points': len(polygon_xyz),
            'valid_depth_ratio': valid_depth_ratio,
            'processing_ms': elapsed_ms,
            'drop_reason': 'NONE',
            'polygon_area_m2': area,
            'polygon_centroid': ','.join(f'{value:.6f}' for value in centroid),
            'touches_image_border': selection.touches_border,
            'valid_component_count': selection.component_count,
        }
        return ExtractionResult(
            polygon_xyz=polygon_xyz,
            ground_polygon_uv=polygon_uv,
            metric_points_xyz=metric_points,
            selected_mask=selection.component_mask,
            contour_uv=selection.simplified_contour,
            stamp_ns=image_stamp_ns,
            frame_id=image_frame,
            diagnostics=diagnostics,
        )
