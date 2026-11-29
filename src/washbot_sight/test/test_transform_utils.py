import math

import pytest
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped

from washbot_sight.perception.transform_utils import (
    signed_area_xy,
    transform_point,
    transform_points,
    validate_polygon,
)


def polygon(points=None, frame='camera', stamp_sec=10):
    message = PolygonStamped()
    message.header.frame_id = frame
    message.header.stamp.sec = stamp_sec
    values = points if points is not None else [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
    ]
    message.polygon.points = [
        Point32(x=float(x), y=float(y), z=float(z)) for x, y, z in values
    ]
    return message


def transform(translation=(0.0, 0.0, 0.0), quaternion=(0.0, 0.0, 0.0, 1.0)):
    value = TransformStamped()
    value.transform.translation.x = translation[0]
    value.transform.translation.y = translation[1]
    value.transform.translation.z = translation[2]
    value.transform.rotation.x = quaternion[0]
    value.transform.rotation.y = quaternion[1]
    value.transform.rotation.z = quaternion[2]
    value.transform.rotation.w = quaternion[3]
    return value


@pytest.mark.parametrize(
    'message,reason',
    [
        (polygon(frame=''), 'empty_frame_id'),
        (polygon(frame='/camera'), 'frame_id_must_not_start_with_slash'),
        (polygon(stamp_sec=0), 'zero_or_negative_timestamp'),
        (polygon([]), 'insufficient_points:0'),
        (polygon([(0, 0, 0), (1, 0, 0)]), 'insufficient_points:2'),
        (polygon([(0, 0, 0), (1, 0, 0), (math.nan, 1, 0)]),
         'non_finite_point:2'),
        (polygon([(0, 0, 0), (1, 0, 0), (math.inf, 1, 0)]),
         'non_finite_point:2'),
        (polygon([(0, 0, 0), (0, 0, 0), (1, 0, 0)]),
         'insufficient_unique_points:2'),
    ],
)
def test_invalid_polygon_reasons(message, reason):
    assert validate_polygon(message) == reason


def test_valid_metric_polygon():
    assert validate_polygon(polygon()) is None


def test_translation_uses_xyz():
    result = transform_point(
        Point32(x=1.0, y=2.0, z=3.0),
        transform((4.0, -2.0, 0.5)),
    )
    assert (result.x, result.y, result.z) == pytest.approx((5.0, 0.0, 3.5))


def test_yaw_90_degrees():
    angle = math.pi / 2.0
    result = transform_point(
        Point32(x=1.0, y=0.0, z=0.0),
        transform(quaternion=(0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))),
    )
    assert (result.x, result.y, result.z) == pytest.approx((0.0, 1.0, 0.0))


def test_roll_and_pitch_are_not_discarded():
    pitch = math.pi / 2.0
    result = transform_point(
        Point32(x=1.0, y=0.0, z=0.0),
        transform(quaternion=(0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))),
    )
    assert (result.x, result.y, result.z) == pytest.approx((0.0, 0.0, -1.0))


def test_zero_norm_quaternion_is_rejected():
    with pytest.raises(ValueError, match='zero norm'):
        transform_point(Point32(), transform(quaternion=(0.0, 0.0, 0.0, 0.0)))


def test_ground_projection_is_explicit_and_target_frame_local():
    result = transform_points(
        [Point32(x=1.0, y=2.0, z=3.0)],
        transform((0.0, 0.0, 2.0)),
        project_to_ground=True,
        ground_z=0.25,
    )
    assert result[0].z == pytest.approx(0.25)


def test_rigid_yaw_preserves_polygon_order_orientation():
    ccw = polygon().polygon.points
    angle = math.pi / 3.0
    rotated = transform_points(
        ccw,
        transform(quaternion=(0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))),
    )
    assert signed_area_xy(ccw) > 0.0
    assert signed_area_xy(rotated) > 0.0
    clockwise = list(reversed(ccw))
    clockwise_rotated = transform_points(
        clockwise,
        transform(quaternion=(0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))),
    )
    assert signed_area_xy(clockwise) < 0.0
    assert signed_area_xy(clockwise_rotated) < 0.0
