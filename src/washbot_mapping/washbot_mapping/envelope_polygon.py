"""Build map-frame vehicle PolygonStamped from wheel-stop envelope snapshot."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Tuple, Union

import yaml

if TYPE_CHECKING:
    from geometry_msgs.msg import PolygonStamped


def envelope_corners(
    center_x: float,
    center_y: float,
    yaw: float,
    body_length_m: float,
    body_width_m: float,
) -> List[Tuple[float, float]]:
    """Return four body corners in map/xy order (FL, FR, RR, RL)."""
    half_l = 0.5 * float(body_length_m)
    half_w = 0.5 * float(body_width_m)
    c = math.cos(float(yaw))
    s = math.sin(float(yaw))
    local = (
        (half_l, half_w),
        (half_l, -half_w),
        (-half_l, -half_w),
        (-half_l, half_w),
    )
    corners: List[Tuple[float, float]] = []
    for lon, lat in local:
        x = float(center_x) + lon * c - lat * s
        y = float(center_y) + lon * s + lat * c
        corners.append((x, y))
    return corners


def snapshot_to_polygon(
    snapshot: Dict[str, Any],
    frame_id: str = 'map',
) -> PolygonStamped:
    """Convert wheel-stop snapshot JSON dict to PolygonStamped."""
    from geometry_msgs.msg import Point32, PolygonStamped

    center = snapshot.get('vehicle_center')
    if not isinstance(center, (list, tuple)) or len(center) < 2:
        raise ValueError('vehicle_envelope_missing:vehicle_center')
    body_length = float(snapshot.get('body_length_m', 0.0) or 0.0)
    body_width = float(snapshot.get('body_width_m', 0.0) or 0.0)
    if body_length <= 0.0 or body_width <= 0.0:
        raise ValueError('vehicle_envelope_missing:body_length_m/body_width_m')
    yaw = float(snapshot.get('vehicle_yaw', 0.0) or 0.0)
    message = PolygonStamped()
    message.header.frame_id = str(frame_id)
    for x, y in envelope_corners(
        float(center[0]), float(center[1]), yaw, body_length, body_width
    ):
        point = Point32()
        point.x = float(x)
        point.y = float(y)
        point.z = 0.0
        message.polygon.points.append(point)
    return message


def parse_snapshot_json(raw: str) -> Optional[Dict[str, Any]]:
    text = str(raw or '').strip()
    if not text:
        return None
    payload = json.loads(text)
    if not isinstance(payload, dict):
        raise ValueError('snapshot_not_object')
    return payload


def load_snapshot_file(path: Union[str, Path]) -> Dict[str, Any]:
    """Load a 48.3 wheel_stops YAML/JSON snapshot from disk."""
    file_path = Path(path).expanduser()
    if not file_path.is_file():
        raise FileNotFoundError('snapshot_file_missing:%s' % file_path)
    text = file_path.read_text(encoding='utf-8')
    suffix = file_path.suffix.lower()
    if suffix in ('.yaml', '.yml'):
        payload = yaml.safe_load(text)
    elif suffix == '.json':
        payload = json.loads(text)
    else:
        try:
            payload = yaml.safe_load(text)
        except yaml.YAMLError:
            payload = json.loads(text)
    if not isinstance(payload, dict):
        raise ValueError('snapshot_not_object:%s' % file_path)
    return payload
