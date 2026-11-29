"""Vehicle class union, connected-component selection, and pixel sampling."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class MaskSelection:
    component_mask: np.ndarray
    component_area_px: int
    vehicle_pixels: int
    contour: np.ndarray
    simplified_contour: np.ndarray
    touches_border: bool
    component_count: int


def _validate_class_ids(class_ids: list[int] | tuple[int, ...]) -> np.ndarray:
    if not class_ids:
        raise ValueError('vehicle_class_ids must not be empty')
    values = np.asarray(class_ids, dtype=np.int64)
    if np.any(values < 0) or len(np.unique(values)) != len(values):
        raise ValueError('vehicle_class_ids must be unique and non-negative')
    return values


def select_vehicle_component(
    mask: np.ndarray,
    *,
    vehicle_class_ids: list[int] | tuple[int, ...],
    min_component_area_px: int,
    min_contour_area_px: float,
    contour_epsilon_px: float,
    strategy: str = 'largest',
) -> MaskSelection | None:
    values = np.asarray(mask)
    if values.ndim != 2 or values.size == 0:
        raise ValueError('mask must be a non-empty 2D array')
    if not np.issubdtype(values.dtype, np.integer):
        raise ValueError('mask must contain integer class IDs')
    if min_component_area_px < 1 or min_contour_area_px < 0.0:
        raise ValueError('component/contour thresholds are invalid')
    if contour_epsilon_px < 0.0:
        raise ValueError('contour epsilon must be non-negative')
    class_ids = _validate_class_ids(vehicle_class_ids)
    binary = np.isin(values, class_ids).astype(np.uint8)
    vehicle_pixels = int(np.count_nonzero(binary))
    if vehicle_pixels == 0:
        return None

    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        binary, connectivity=8)
    candidates = []
    image_center = np.array([values.shape[1] / 2.0, values.shape[0] / 2.0])
    for label in range(1, count):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < min_component_area_px:
            continue
        component = (labels == label).astype(np.uint8)
        contours, _ = cv2.findContours(
            component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        contour_area = float(cv2.contourArea(contour))
        if contour_area < min_contour_area_px or len(contour) < 3:
            continue
        center_distance = float(np.linalg.norm(centroids[label] - image_center))
        candidates.append((label, area, center_distance, component, contour))
    if not candidates:
        return None
    normalized_strategy = str(strategy).lower()
    if normalized_strategy == 'largest':
        chosen = max(candidates, key=lambda item: (item[1], -item[2]))
    elif normalized_strategy == 'central':
        chosen = min(candidates, key=lambda item: (item[2], -item[1]))
    else:
        raise ValueError(f'unsupported component strategy: {strategy}')

    _, area, _, component, contour = chosen
    simplified = cv2.approxPolyDP(contour, contour_epsilon_px, closed=True)
    if len(simplified) < 3:
        simplified = contour
    contour_xy = contour.reshape(-1, 2).astype(np.float64)
    simplified_xy = simplified.reshape(-1, 2).astype(np.float64)
    touches_border = bool(
        np.any(contour_xy[:, 0] <= 0)
        or np.any(contour_xy[:, 0] >= values.shape[1] - 1)
        or np.any(contour_xy[:, 1] <= 0)
        or np.any(contour_xy[:, 1] >= values.shape[0] - 1)
    )
    return MaskSelection(
        component_mask=component.astype(bool),
        component_area_px=area,
        vehicle_pixels=vehicle_pixels,
        contour=contour_xy,
        simplified_contour=simplified_xy,
        touches_border=touches_border,
        component_count=len(candidates),
    )


def sample_component_pixels(component_mask: np.ndarray, stride: int) -> np.ndarray:
    if stride < 1:
        raise ValueError('sample stride must be positive')
    values = np.asarray(component_mask, dtype=bool)
    if values.ndim != 2:
        raise ValueError('component mask must be 2D')
    y, x = np.nonzero(values)
    keep = (x % stride == 0) & (y % stride == 0)
    return np.column_stack((x[keep], y[keep])).astype(np.float64)
