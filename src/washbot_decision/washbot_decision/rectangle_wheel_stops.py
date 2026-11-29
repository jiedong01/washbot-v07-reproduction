"""Approximate vehicle rectangle and synthetic four-wheel stop poses."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

NamedPose = Tuple[str, float, float, float]
SLOT_ORDER = ('FL', 'RL', 'RR', 'FR')


@dataclass
class VehicleRect:
    center_x: float
    center_y: float
    yaw: float
    length_m: float
    width_m: float
    source: str = 'path'


@dataclass
class RectangleWheelStopResult:
    ok: bool
    reason: str
    stops: List[NamedPose] = field(default_factory=list)
    wheels: List[Dict[str, Any]] = field(default_factory=list)
    vehicle_center: Optional[List[float]] = None
    vehicle_yaw: float = 0.0
    wheelbase_m: float = 0.0
    track_m: float = 0.0
    body_length_m: float = 0.0
    body_width_m: float = 0.0
    source: str = 'rectangle'


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def fit_vehicle_rect_from_path(
    points_xy: Sequence[Sequence[float]],
    shrink_m: float = 0.3,
    min_points: int = 8,
) -> VehicleRect:
    """Fit an oriented bounding box to a loop path and shrink inward.

    The path is assumed to be the robot trajectory around the vehicle at
    roughly ``shrink_m`` lateral stand-off. Shrinking both half-extents by
    ``shrink_m`` yields an approximate vehicle body rectangle.
    """
    pts = [(float(p[0]), float(p[1])) for p in points_xy if len(p) >= 2]
    if len(pts) < int(min_points):
        raise ValueError('path_too_short:%d' % len(pts))

    cx = sum(p[0] for p in pts) / float(len(pts))
    cy = sum(p[1] for p in pts) / float(len(pts))
    var_xx = sum((p[0] - cx) ** 2 for p in pts) / float(len(pts))
    var_yy = sum((p[1] - cy) ** 2 for p in pts) / float(len(pts))
    var_xy = sum((p[0] - cx) * (p[1] - cy) for p in pts) / float(len(pts))

    # PCA: principal axis from 2x2 covariance.
    trace = var_xx + var_yy
    det = var_xx * var_yy - var_xy * var_xy
    disc = max(0.0, 0.25 * trace * trace - det)
    root = math.sqrt(disc)
    eig1 = 0.5 * trace + root
    if abs(var_xy) > 1e-12:
        yaw = math.atan2(eig1 - var_xx, var_xy)
    elif var_xx >= var_yy:
        yaw = 0.0
    else:
        yaw = 0.5 * math.pi
    yaw = normalize_angle(yaw)

    c = math.cos(yaw)
    s = math.sin(yaw)
    lons = []
    lats = []
    for x, y in pts:
        dx = x - cx
        dy = y - cy
        lons.append(dx * c + dy * s)
        lats.append(-dx * s + dy * c)

    half_l = 0.5 * (max(lons) - min(lons))
    half_w = 0.5 * (max(lats) - min(lats))
    shrink = max(0.0, float(shrink_m))
    half_l = max(0.05, half_l - shrink)
    half_w = max(0.05, half_w - shrink)

    # Re-center using mid of projected extents in world frame.
    mid_lon = 0.5 * (max(lons) + min(lons))
    mid_lat = 0.5 * (max(lats) + min(lats))
    center_x = cx + mid_lon * c - mid_lat * s
    center_y = cy + mid_lon * s + mid_lat * c

    return VehicleRect(
        center_x=float(center_x),
        center_y=float(center_y),
        yaw=float(yaw),
        length_m=float(2.0 * half_l),
        width_m=float(2.0 * half_w),
        source='path',
    )


def washbay_dict_to_rect(washbay: Dict[str, Any], source: str = 'wash_task') -> VehicleRect:
    """Build a VehicleRect from wash_task.yaml washbay / patrol fields."""
    center = washbay.get('center') or washbay.get('bay_center')
    if isinstance(center, (list, tuple)) and len(center) >= 2:
        cx = float(center[0])
        cy = float(center[1])
    else:
        cx = float(washbay.get('center_x', 0.0))
        cy = float(washbay.get('center_y', 0.0))
    yaw = float(washbay.get('yaw', washbay.get('heading', 0.0)))
    # washbay width/length are bay size; treat as body approx when used as fallback.
    length_m = float(
        washbay.get('length', washbay.get('bay_length', washbay.get('body_length_m', 4.0)))
    )
    width_m = float(
        washbay.get('width', washbay.get('bay_width', washbay.get('body_width_m', 2.0)))
    )
    return VehicleRect(
        center_x=cx,
        center_y=cy,
        yaw=normalize_angle(yaw),
        length_m=max(0.1, length_m),
        width_m=max(0.1, width_m),
        source=source,
    )


def envelope_dict_to_rect(envelope: Dict[str, Any]) -> VehicleRect:
    """Parse a published vehicle_envelope JSON dict."""
    center = envelope.get('vehicle_center') or envelope.get('center')
    if isinstance(center, (list, tuple)) and len(center) >= 2:
        cx = float(center[0])
        cy = float(center[1])
    else:
        cx = float(envelope.get('center_x', 0.0))
        cy = float(envelope.get('center_y', 0.0))
    length_m = float(
        envelope.get('body_length_m', envelope.get('length_m', envelope.get('length', 0.0)))
    )
    width_m = float(
        envelope.get('body_width_m', envelope.get('width_m', envelope.get('width', 0.0)))
    )
    if length_m <= 0.0 or width_m <= 0.0:
        raise ValueError('envelope_missing_size')
    yaw = float(envelope.get('vehicle_yaw', envelope.get('yaw', 0.0)) or 0.0)
    return VehicleRect(
        center_x=cx,
        center_y=cy,
        yaw=normalize_angle(yaw),
        length_m=length_m,
        width_m=width_m,
        source=str(envelope.get('source', 'envelope')),
    )


def vehicle_rect_to_envelope_dict(rect: VehicleRect) -> Dict[str, Any]:
    """Serialize a VehicleRect for /washbot/map/vehicle_envelope."""
    return {
        'source': rect.source,
        'vehicle_center': [float(rect.center_x), float(rect.center_y)],
        'vehicle_yaw': float(rect.yaw),
        'body_length_m': float(rect.length_m),
        'body_width_m': float(rect.width_m),
    }


def _derive_wheelbase_track(
    length_m: float,
    width_m: float,
    default_wheelbase_m: float = 2.6,
    default_track_m: float = 1.6,
) -> Tuple[float, float]:
    wheelbase = (
        float(max(1.8, min(3.4, length_m * 0.55)))
        if length_m > 1.0
        else float(default_wheelbase_m)
    )
    track = (
        float(max(1.2, min(2.0, width_m * 0.85)))
        if width_m > 0.8
        else float(default_track_m)
    )
    if length_m < 1.0:
        wheelbase = float(default_wheelbase_m)
    if width_m < 0.8:
        track = float(default_track_m)
    return wheelbase, track


def rectangle_to_wheel_stops(
    center_x: float,
    center_y: float,
    yaw: float,
    length_m: float,
    width_m: float,
    standoff_m: float = 0.3,
    default_wheelbase_m: float = 2.6,
    default_track_m: float = 1.6,
    source: str = 'rectangle',
) -> RectangleWheelStopResult:
    """Place four synthetic wheels in a body rectangle and extrude stop poses."""
    length_m = float(length_m)
    width_m = float(width_m)
    if length_m <= 0.0 or width_m <= 0.0:
        return RectangleWheelStopResult(ok=False, reason='invalid_rect_size')

    yaw = normalize_angle(float(yaw))
    center = (float(center_x), float(center_y))
    wheelbase, track = _derive_wheelbase_track(
        length_m, width_m, default_wheelbase_m, default_track_m
    )
    ux = (math.cos(yaw), math.sin(yaw))
    vx = (-math.sin(yaw), math.cos(yaw))
    half_wb = 0.5 * wheelbase
    half_tr = 0.5 * track
    slots = {
        'FL': (
            center[0] + ux[0] * half_wb + vx[0] * half_tr,
            center[1] + ux[1] * half_wb + vx[1] * half_tr,
        ),
        'RL': (
            center[0] - ux[0] * half_wb + vx[0] * half_tr,
            center[1] - ux[1] * half_wb + vx[1] * half_tr,
        ),
        'RR': (
            center[0] - ux[0] * half_wb - vx[0] * half_tr,
            center[1] - ux[1] * half_wb - vx[1] * half_tr,
        ),
        'FR': (
            center[0] + ux[0] * half_wb - vx[0] * half_tr,
            center[1] + ux[1] * half_wb - vx[1] * half_tr,
        ),
    }

    standoff = float(standoff_m)
    stops: List[NamedPose] = []
    wheels: List[Dict[str, Any]] = []
    for name in SLOT_ORDER:
        wheel_xy = slots[name]
        if name in ('FL', 'RL'):
            n_out = vx
        else:
            n_out = (-vx[0], -vx[1])
        stop_xy = (
            wheel_xy[0] + n_out[0] * standoff,
            wheel_xy[1] + n_out[1] * standoff,
        )
        yaw_stop = math.atan2(
            wheel_xy[1] - stop_xy[1],
            wheel_xy[0] - stop_xy[0],
        )
        stops.append(('wheel_%s' % name, stop_xy[0], stop_xy[1], yaw_stop))
        wheels.append(
            {
                'name': name,
                'wheel_x': float(wheel_xy[0]),
                'wheel_y': float(wheel_xy[1]),
                'stop_x': float(stop_xy[0]),
                'stop_y': float(stop_xy[1]),
                'yaw': float(yaw_stop),
                'score': 1.0,
                'observed': False,
                'point_count': 0,
                'synthetic': True,
            }
        )

    return RectangleWheelStopResult(
        ok=True,
        reason='ok',
        stops=stops,
        wheels=wheels,
        vehicle_center=[center[0], center[1]],
        vehicle_yaw=yaw,
        wheelbase_m=wheelbase,
        track_m=track,
        body_length_m=length_m,
        body_width_m=width_m,
        source=source,
    )


def rectangle_result_to_dict(result: RectangleWheelStopResult) -> Dict[str, Any]:
    """Snapshot payload compatible with vehicle_envelope_to_geometry."""
    payload: Dict[str, Any] = {
        'ok': bool(result.ok),
        'reason': result.reason,
        'source': result.source,
        'vehicle_yaw': float(result.vehicle_yaw),
        'wheelbase_m': float(result.wheelbase_m),
        'track_m': float(result.track_m),
        'body_length_m': float(result.body_length_m),
        'body_width_m': float(result.body_width_m),
        'stops': [
            {'name': name, 'x': x, 'y': y, 'yaw': yaw}
            for name, x, y, yaw in result.stops
        ],
        'wheels': list(result.wheels),
    }
    if result.vehicle_center is not None:
        payload['vehicle_center'] = [
            float(result.vehicle_center[0]),
            float(result.vehicle_center[1]),
        ]
    return payload
