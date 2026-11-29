"""Create a deterministic PolygonStamped + dynamic TF rosbag fixture."""

from __future__ import annotations

import argparse
from pathlib import Path

import rosbag2_py
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from rclpy.serialization import serialize_message
from tf2_msgs.msg import TFMessage


def make_time(nanoseconds: int):
    from builtin_interfaces.msg import Time

    value = Time()
    value.sec = nanoseconds // 1_000_000_000
    value.nanosec = nanoseconds % 1_000_000_000
    return value


def make_transform(nanoseconds: int, x: float) -> TFMessage:
    transform = TransformStamped()
    transform.header.stamp = make_time(nanoseconds)
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'test_camera_bag'
    transform.transform.translation.x = x
    transform.transform.translation.y = 1.0
    transform.transform.translation.z = 0.25
    transform.transform.rotation.w = 1.0
    return TFMessage(transforms=[transform])


def make_polygon() -> PolygonStamped:
    polygon = PolygonStamped()
    # Header stamp intentionally differs from bag receive time. TF samples
    # bracketing 9.9 s arrive first, proving replay uses message time.
    polygon.header.stamp = make_time(9_900_000_000)
    polygon.header.frame_id = 'test_camera_bag'
    polygon.polygon.points = [
        Point32(x=0.0, y=0.0, z=0.0),
        Point32(x=1.0, y=0.0, z=0.0),
        Point32(x=1.0, y=1.0, z=0.0),
        Point32(x=0.0, y=1.0, z=0.0),
    ]
    return polygon


def create_bag(output: Path) -> None:
    if output.exists():
        raise FileExistsError(f'refusing to overwrite existing bag: {output}')
    if output.parent != Path('/tmp') and not str(output).startswith(
            '/tmp/washbot_perception_'):
        raise ValueError('synthetic bag output must be under /tmp')

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(output), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', ''),
    )
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/tf',
        type='tf2_msgs/msg/TFMessage',
        serialization_format='cdr',
    ))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/washbot/perception/test/vehicle_polygon_camera',
        type='geometry_msgs/msg/PolygonStamped',
        serialization_format='cdr',
    ))
    writer.write(
        '/tf', serialize_message(make_transform(9_800_000_000, 1.0)),
        9_800_000_000)
    writer.write(
        '/tf', serialize_message(make_transform(10_000_000_000, 3.0)),
        10_000_000_000)
    writer.write(
        '/washbot/perception/test/vehicle_polygon_camera',
        serialize_message(make_polygon()),
        10_100_000_000,
    )
    print(f'PASS_STATIC created synthetic rosbag: {output}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    create_bag(arguments.output.resolve())


if __name__ == '__main__':
    main()
