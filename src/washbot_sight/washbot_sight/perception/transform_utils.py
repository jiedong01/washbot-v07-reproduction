"""Pure validation and rigid-transform helpers for PolygonStamped."""

from __future__ import annotations

import math
from typing import Iterable, Optional

from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped


def stamp_to_nanoseconds(stamp) -> int:
    """Convert a builtin_interfaces/Time-like message to integer nanoseconds."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def validate_polygon(message: PolygonStamped) -> Optional[str]:
    """Return a stable rejection reason, or None for a valid metric polygon."""
    frame_id = message.header.frame_id.strip()
    if not frame_id:
        return 'empty_frame_id'
    if frame_id.startswith('/'):
        return 'frame_id_must_not_start_with_slash'
    if stamp_to_nanoseconds(message.header.stamp) <= 0:
        return 'zero_or_negative_timestamp'

    points = message.polygon.points
    if len(points) < 3:
        return f'insufficient_points:{len(points)}'

    unique_points = set()
    for index, point in enumerate(points):
        values = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(value) for value in values):
            return f'non_finite_point:{index}'
        unique_points.add(values)
    if len(unique_points) < 3:
        return f'insufficient_unique_points:{len(unique_points)}'
    return None


def transform_point(point: Point32, transform: TransformStamped) -> Point32:
    """Apply the complete 3-D rigid transform to one Point32."""
    rotation = transform.transform.rotation
    translation = transform.transform.translation
    qx = float(rotation.x)
    qy = float(rotation.y)
    qz = float(rotation.z)
    qw = float(rotation.w)
    quaternion_values = (qx, qy, qz, qw)
    translation_values = (
        float(translation.x),
        float(translation.y),
        float(translation.z),
    )
    if not all(math.isfinite(value) for value in quaternion_values):
        raise ValueError('transform quaternion contains NaN or Inf')
    if not all(math.isfinite(value) for value in translation_values):
        raise ValueError('transform translation contains NaN or Inf')

    norm_squared = qx * qx + qy * qy + qz * qz + qw * qw
    if norm_squared <= 1e-18:
        raise ValueError('transform quaternion has zero norm')

    # Quaternion-to-matrix form scaled by the measured norm. This handles a
    # small non-unit quaternion error without reducing the transform to 2-D.
    scale = 2.0 / norm_squared
    xx = scale * qx * qx
    yy = scale * qy * qy
    zz = scale * qz * qz
    xy = scale * qx * qy
    xz = scale * qx * qz
    yz = scale * qy * qz
    wx = scale * qw * qx
    wy = scale * qw * qy
    wz = scale * qw * qz

    px = float(point.x)
    py = float(point.y)
    pz = float(point.z)
    output = Point32()
    output.x = float(
        (1.0 - yy - zz) * px + (xy - wz) * py + (xz + wy) * pz
        + translation_values[0]
    )
    output.y = float(
        (xy + wz) * px + (1.0 - xx - zz) * py + (yz - wx) * pz
        + translation_values[1]
    )
    output.z = float(
        (xz - wy) * px + (yz + wx) * py + (1.0 - xx - yy) * pz
        + translation_values[2]
    )
    return output


def transform_points(
    points: Iterable[Point32],
    transform: TransformStamped,
    *,
    project_to_ground: bool = False,
    ground_z: float = 0.0,
) -> list[Point32]:
    """Transform points in input order and optionally set target-frame z."""
    if project_to_ground and not math.isfinite(ground_z):
        raise ValueError('ground_z must be finite')
    output = []
    for point in points:
        transformed = transform_point(point, transform)
        if project_to_ground:
            transformed.z = float(ground_z)
        output.append(transformed)
    return output


def signed_area_xy(points: Iterable[Point32]) -> float:
    """Return signed XY area without changing or closing the point sequence."""
    values = list(points)
    if len(values) < 3:
        return 0.0
    twice_area = 0.0
    for index, current in enumerate(values):
        following = values[(index + 1) % len(values)]
        twice_area += float(current.x) * float(following.y)
        twice_area -= float(following.x) * float(current.y)
    return 0.5 * twice_area
