"""Rectangle patrol path generation (no ROS / no cmd_vel)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

PoseXYZ = Tuple[float, float, float]
NamedPose = Tuple[str, float, float, float]


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def load_yaml(path: Path) -> Dict[str, Any]:
    with Path(path).open('r', encoding='utf-8') as stream:
        payload = yaml.safe_load(stream) or {}
    if not isinstance(payload, dict):
        raise ValueError('yaml root must be a mapping: %s' % path)
    return payload


def geometry_to_washbay(geometry: Dict[str, Any]) -> Dict[str, float]:
    """Derive washbay center/yaw from workbay geometry YAML when possible."""
    center = geometry.get('center') or geometry.get('bay_center')
    if isinstance(center, (list, tuple)) and len(center) >= 2:
        cx = float(center[0])
        cy = float(center[1])
    else:
        cx = float(geometry.get('center_x', 0.0))
        cy = float(geometry.get('center_y', 0.0))
    yaw = float(geometry.get('yaw', geometry.get('heading', 0.0)))
    width = float(geometry.get('width', geometry.get('bay_width', 4.0)))
    length = float(geometry.get('length', geometry.get('bay_length', 7.0)))
    return {
        'center_x': cx,
        'center_y': cy,
        'yaw': yaw,
        'width': width,
        'length': length,
    }


def vehicle_envelope_to_geometry(
    snapshot: Dict[str, Any],
    margin_lon_m: float = 0.6,
    margin_lat_m: float = 0.6,
) -> Dict[str, Any]:
    """Build washbay-compatible geometry from wheel-stop vehicle envelope.

    Requires ``vehicle_center``, ``body_length_m``, and ``body_width_m``.
    Patrol rectangle size is body outer envelope plus margins on each side.
    """
    center = snapshot.get('vehicle_center')
    if not isinstance(center, (list, tuple)) or len(center) < 2:
        raise ValueError('vehicle_envelope_missing:vehicle_center')
    body_length = float(snapshot.get('body_length_m', 0.0) or 0.0)
    body_width = float(snapshot.get('body_width_m', 0.0) or 0.0)
    if body_length <= 0.0 or body_width <= 0.0:
        raise ValueError(
            'vehicle_envelope_missing:body_length_m/body_width_m'
        )
    lon = max(0.0, float(margin_lon_m))
    lat = max(0.0, float(margin_lat_m))
    # generate_rect_path applies ``width`` along yaw and ``length`` laterally.
    return {
        'source': 'vehicle_envelope',
        'center': [float(center[0]), float(center[1])],
        'yaw': float(snapshot.get('vehicle_yaw', 0.0) or 0.0),
        'width': body_length + 2.0 * lon,
        'length': body_width + 2.0 * lat,
    }


def generate_rect_path(
    center_x: float,
    center_y: float,
    yaw: float,
    width: float,
    length: float,
    points_per_edge: int = 3,
    face_mode: str = 'path_direction',
) -> List[NamedPose]:
    """Generate a closed rectangle patrol as named (x, y, yaw) poses."""
    points_per_edge = max(1, int(points_per_edge))
    hw = 0.5 * float(width)
    hl = 0.5 * float(length)
    ux = math.cos(float(yaw))
    uy = math.sin(float(yaw))
    vx = -math.sin(float(yaw))
    vy = math.cos(float(yaw))
    cx = float(center_x)
    cy = float(center_y)
    corners = [
        (cx - hw * ux - hl * vx, cy - hw * uy - hl * vy),
        (cx + hw * ux - hl * vx, cy + hw * uy - hl * vy),
        (cx + hw * ux + hl * vx, cy + hw * uy + hl * vy),
        (cx - hw * ux + hl * vx, cy - hw * uy + hl * vy),
    ]
    raw_points: List[Tuple[float, float]] = []
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) % 4]
        for step in range(points_per_edge):
            ratio = step / float(points_per_edge)
            raw_points.append(
                (
                    x1 * (1.0 - ratio) + x2 * ratio,
                    y1 * (1.0 - ratio) + y2 * ratio,
                )
            )
    raw_points.append(raw_points[0])

    path: List[NamedPose] = []
    for index, (x, y) in enumerate(raw_points):
        if index < len(raw_points) - 1:
            nx, ny = raw_points[index + 1]
        else:
            nx, ny = raw_points[index]
        if face_mode == 'face_center':
            heading = math.atan2(cy - y, cx - x)
        else:
            heading = math.atan2(ny - y, nx - x)
        path.append(
            (
                'patrol_%02d' % (index + 1),
                x,
                y,
                normalize_angle(heading),
            )
        )
    return path


def build_patrol_from_configs(
    task_config: Dict[str, Any],
    geometry: Optional[Dict[str, Any]] = None,
) -> List[NamedPose]:
    """Prefer geometry-derived washbay; fall back to wash_task.yaml."""
    patrol = dict(task_config.get('patrol') or {})
    if geometry:
        washbay = geometry_to_washbay(geometry)
        # Vehicle envelope already encodes the patrol rectangle (body + margin).
        if str(geometry.get('source', '')).strip() == 'vehicle_envelope':
            width = float(washbay['width'])
            length = float(washbay['length'])
        else:
            # Shrink patrol relative to bay size when geometry provides dimensions.
            width = float(patrol.get('width', max(0.5, washbay['width'] - 0.3)))
            length = float(
                patrol.get('length', max(0.5, washbay['length'] - 0.3))
            )
        return generate_rect_path(
            washbay['center_x'],
            washbay['center_y'],
            washbay['yaw'],
            width,
            length,
            points_per_edge=int(patrol.get('points_per_edge', 3)),
            face_mode=str(patrol.get('face_mode', 'path_direction')),
        )
    washbay = dict(task_config.get('washbay') or {})
    return generate_rect_path(
        float(washbay.get('center_x', 0.0)),
        float(washbay.get('center_y', 0.0)),
        float(washbay.get('yaw', 0.0)),
        float(patrol.get('width', 3.7)),
        float(patrol.get('length', 6.7)),
        points_per_edge=int(patrol.get('points_per_edge', 3)),
        face_mode=str(patrol.get('face_mode', 'path_direction')),
    )
