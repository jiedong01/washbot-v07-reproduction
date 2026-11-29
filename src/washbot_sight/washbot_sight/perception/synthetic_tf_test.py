"""Live synthetic TF acceptance tests with no hardware or motion nodes."""

from __future__ import annotations

import math
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .polygon_tf_node import PolygonTfNode
from .transform_utils import signed_area_xy


INPUT_TOPIC = '/washbot/perception/test/vehicle_polygon_camera'
OUTPUT_TOPIC = '/washbot/perception/test/vehicle_polygon_transformed'
STATUS_TOPIC = '/washbot/perception/test/polygon_tf_status'


def quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    """Return quaternion x/y/z/w for test fixture transforms."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def make_transform(
    stamp,
    parent: str,
    child: str,
    translation=(0.0, 0.0, 0.0),
    rpy=(0.0, 0.0, 0.0),
) -> TransformStamped:
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = float(translation[0])
    transform.transform.translation.y = float(translation[1])
    transform.transform.translation.z = float(translation[2])
    quaternion = quaternion_from_rpy(*rpy)
    transform.transform.rotation.x = quaternion[0]
    transform.transform.rotation.y = quaternion[1]
    transform.transform.rotation.z = quaternion[2]
    transform.transform.rotation.w = quaternion[3]
    return transform


def make_polygon(stamp, frame: str, points=None) -> PolygonStamped:
    message = PolygonStamped()
    message.header.stamp.sec = int(stamp.sec)
    message.header.stamp.nanosec = int(stamp.nanosec)
    message.header.frame_id = frame
    values = points if points is not None else [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (0.0, 1.0, 0.0),
    ]
    message.polygon.points = [
        Point32(x=float(x), y=float(y), z=float(z)) for x, y, z in values
    ]
    return message


class SyntheticHarness(Node):
    def __init__(self):
        super().__init__('synthetic_polygon_tf_harness')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(PolygonStamped, INPUT_TOPIC, qos)
        self.outputs = []
        self.statuses = []
        self.create_subscription(
            PolygonStamped, OUTPUT_TOPIC, self.outputs.append, qos)
        self.create_subscription(
            DiagnosticArray, STATUS_TOPIC, self.statuses.append, 10)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.dynamic_broadcaster = TransformBroadcaster(self)


class LiveAcceptance:
    def __init__(self):
        if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
            raise RuntimeError('synthetic test refuses ROS_DOMAIN_ID=0')
        if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('synthetic test requires ROS_LOCALHOST_ONLY=1')
        self.transform_node = PolygonTfNode(parameter_overrides=[
            Parameter('input_topic', value=INPUT_TOPIC),
            Parameter('output_topic', value=OUTPUT_TOPIC),
            Parameter('status_topic', value=STATUS_TOPIC),
            Parameter('target_frame', value='odom'),
            Parameter('tf_timeout_sec', value=0.1),
            Parameter('allow_latest_tf_fallback', value=False),
        ])
        self.harness = SyntheticHarness()
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.transform_node)
        self.executor.add_node(self.harness)
        self.spin_for(0.8)

    def close(self):
        self.executor.remove_node(self.transform_node)
        self.executor.remove_node(self.harness)
        self.transform_node.destroy_node()
        self.harness.destroy_node()
        self.executor.shutdown()

    def spin_for(self, seconds: float):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.03)

    def publish_until_output(self, message, previous_count, timeout=2.0):
        self.harness.publisher.publish(message)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            if len(self.harness.outputs) > previous_count:
                return self.harness.outputs[-1]
        raise AssertionError('timed out waiting for transformed polygon')

    @staticmethod
    def assert_points(message, expected, tolerance=1e-4):
        actual = message.polygon.points
        assert len(actual) == len(expected)
        for index, (point, wanted) in enumerate(zip(actual, expected)):
            values = (point.x, point.y, point.z)
            for axis, (value, target) in enumerate(zip(values, wanted)):
                assert abs(value - target) <= tolerance, (
                    f'point {index} axis {axis}: {value} != {target}')

    def run_static(self):
        stamp = self.harness.get_clock().now().to_msg()
        translation_tf = make_transform(
            stamp, 'odom', 'test_camera_translation', (2.0, -1.0, 0.5))
        yaw_tf = make_transform(
            stamp, 'odom', 'test_camera_yaw', rpy=(0.0, 0.0, math.pi / 2.0))
        pitch_tf = make_transform(
            stamp, 'odom', 'test_camera_pitch', rpy=(0.0, math.pi / 2.0, 0.0))
        self.harness.static_broadcaster.sendTransform(
            [translation_tf, yaw_tf, pitch_tf])
        self.spin_for(0.6)

        count = len(self.harness.outputs)
        source = make_polygon(
            self.harness.get_clock().now().to_msg(), 'test_camera_translation')
        output = self.publish_until_output(source, count)
        self.assert_points(output, [
            (2.0, -1.0, 0.5),
            (3.0, -1.0, 0.5),
            (3.0, 0.0, 0.5),
            (2.0, 0.0, 0.5),
        ])
        assert output.header.stamp == source.header.stamp
        assert output.header.frame_id == 'odom'

        count = len(self.harness.outputs)
        ccw = make_polygon(
            self.harness.get_clock().now().to_msg(), 'test_camera_yaw')
        rotated = self.publish_until_output(ccw, count)
        self.assert_points(rotated, [
            (0.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (-1.0, 1.0, 0.0),
            (-1.0, 0.0, 0.0),
        ])
        assert signed_area_xy(ccw.polygon.points) > 0.0
        assert signed_area_xy(rotated.polygon.points) > 0.0

        count = len(self.harness.outputs)
        clockwise = make_polygon(
            self.harness.get_clock().now().to_msg(),
            'test_camera_yaw',
            [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)],
        )
        clockwise_output = self.publish_until_output(clockwise, count)
        assert signed_area_xy(clockwise.polygon.points) < 0.0
        assert signed_area_xy(clockwise_output.polygon.points) < 0.0

        count = len(self.harness.outputs)
        pitched = make_polygon(
            self.harness.get_clock().now().to_msg(),
            'test_camera_pitch',
            [(1, 0, 0), (1, 1, 0), (2, 1, 0), (2, 0, 0)],
        )
        pitched_output = self.publish_until_output(pitched, count)
        self.assert_points(pitched_output, [
            (0.0, 0.0, -1.0),
            (0.0, 1.0, -1.0),
            (0.0, 1.0, -2.0),
            (0.0, 0.0, -2.0),
        ])
        print('PASS_OFFLINE static translation/yaw/pitch/order tests')

    def run_dynamic(self):
        now = self.harness.get_clock().now()
        time_one = now - Duration(seconds=0.5)
        time_two = now - Duration(seconds=0.1)
        transform_one = make_transform(
            time_one.to_msg(), 'odom', 'test_camera_dynamic', (1.0, 0.0, 0.0))
        transform_two = make_transform(
            time_two.to_msg(), 'odom', 'test_camera_dynamic', (4.0, 0.0, 0.0))
        for _ in range(4):
            self.harness.dynamic_broadcaster.sendTransform(
                [transform_one, transform_two])
            self.spin_for(0.1)

        count = len(self.harness.outputs)
        delayed_message = make_polygon(time_one.to_msg(), 'test_camera_dynamic')
        output = self.publish_until_output(delayed_message, count)
        self.assert_points(output, [
            (1.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (2.0, 1.0, 0.0),
            (1.0, 1.0, 0.0),
        ])
        assert abs(output.polygon.points[0].x - 4.0) > 1.0

        future = self.harness.get_clock().now() + Duration(seconds=5.0)
        future_message = make_polygon(future.to_msg(), 'test_camera_dynamic')
        count = len(self.harness.outputs)
        drops_before = self.transform_node.drop_count
        self.harness.publisher.publish(future_message)
        self.spin_for(0.5)
        assert len(self.harness.outputs) == count
        assert self.transform_node.drop_count > drops_before
        assert self.transform_node.tf_failure_count > 0
        assert self.transform_node.fallback_count == 0
        print('PASS_OFFLINE dynamic message-stamp and TF-delay DROP tests')

    def run_invalid(self):
        stamp = self.harness.get_clock().now().to_msg()
        transform = make_transform(
            stamp, 'odom', 'test_camera_valid', (0.0, 0.0, 0.0))
        self.harness.static_broadcaster.sendTransform(transform)
        self.spin_for(0.4)

        messages = [
            make_polygon(stamp, 'test_camera_valid', []),
            make_polygon(stamp, 'test_camera_valid', [(0, 0, 0), (1, 0, 0)]),
            make_polygon(
                stamp, 'test_camera_valid',
                [(0, 0, 0), (1, 0, 0), (math.nan, 1, 0)]),
            make_polygon(
                stamp, 'test_camera_valid',
                [(0, 0, 0), (1, 0, 0), (math.inf, 1, 0)]),
        ]
        zero_stamp = make_polygon(stamp, 'test_camera_valid')
        zero_stamp.header.stamp.sec = 0
        zero_stamp.header.stamp.nanosec = 0
        messages.append(zero_stamp)

        output_count = len(self.harness.outputs)
        invalid_before = self.transform_node.invalid_input_count
        for message in messages:
            self.harness.publisher.publish(message)
            self.spin_for(0.2)
        assert len(self.harness.outputs) == output_count
        assert self.transform_node.invalid_input_count >= invalid_before + len(messages)

        missing = make_polygon(
            self.harness.get_clock().now().to_msg(), 'camera_wrong_frame')
        failures_before = self.transform_node.tf_failure_count
        self.harness.publisher.publish(missing)
        self.spin_for(0.5)
        assert len(self.harness.outputs) == output_count
        assert self.transform_node.tf_failure_count > failures_before
        print('PASS_OFFLINE invalid polygon and missing-frame DROP tests')


def main(args=None):
    rclpy.init(args=args)
    acceptance = LiveAcceptance()
    try:
        scenario = 'all'
        for argument in os.sys.argv[1:]:
            if argument.startswith('--scenario='):
                scenario = argument.split('=', 1)[1]
        if scenario in ('all', 'static'):
            acceptance.run_static()
        if scenario in ('all', 'dynamic'):
            acceptance.run_dynamic()
        if scenario in ('all', 'invalid'):
            acceptance.run_invalid()
        if scenario not in ('all', 'static', 'dynamic', 'invalid'):
            raise ValueError(f'unknown scenario: {scenario}')
    finally:
        acceptance.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
