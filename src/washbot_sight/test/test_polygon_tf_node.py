from dataclasses import dataclass

import pytest
import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from rclpy.parameter import Parameter
from tf2_ros import ExtrapolationException, LookupException

from washbot_sight.perception.polygon_tf_node import PolygonTfNode


class CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@dataclass
class FakeBuffer:
    transform: TransformStamped
    exact_exception: Exception | None = None
    latest_exception: Exception | None = None

    def __post_init__(self):
        self.calls = []

    def lookup_transform(self, target, source, stamp, timeout):
        self.calls.append((target, source, stamp.nanoseconds, timeout.nanoseconds))
        if stamp.nanoseconds == 0 and self.latest_exception is not None:
            raise self.latest_exception
        if stamp.nanoseconds != 0 and self.exact_exception is not None:
            raise self.exact_exception
        return self.transform


def make_transform():
    value = TransformStamped()
    value.header.stamp.sec = 12
    value.header.frame_id = 'odom'
    value.child_frame_id = 'camera'
    value.transform.translation.x = 2.0
    value.transform.rotation.w = 1.0
    return value


def make_polygon(frame='camera', stamp_sec=12):
    message = PolygonStamped()
    message.header.frame_id = frame
    message.header.stamp.sec = stamp_sec
    message.polygon.points = [
        Point32(x=0.0, y=0.0, z=0.0),
        Point32(x=1.0, y=0.0, z=0.0),
        Point32(x=1.0, y=1.0, z=0.0),
    ]
    return message


@pytest.fixture
def node_factory():
    if not rclpy.ok():
        rclpy.init()
    nodes = []

    def create(*, fallback=False):
        node = PolygonTfNode(parameter_overrides=[
            Parameter('input_topic', value='/test/input'),
            Parameter('output_topic', value='/test/output'),
            Parameter('status_topic', value='/test/status'),
            Parameter('marker_topic', value='/test/markers'),
            Parameter('target_frame', value='odom'),
            Parameter('allow_latest_tf_fallback', value=fallback),
            Parameter('tf_timeout_sec', value=0.2),
        ])
        node.output_publisher = CapturePublisher()
        node.status_publisher = CapturePublisher()
        node.marker_publisher = CapturePublisher()
        nodes.append(node)
        return node

    yield create
    for node in nodes:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def test_lookup_uses_message_stamp_and_preserves_header(node_factory):
    node = node_factory()
    fake_buffer = FakeBuffer(make_transform())
    node.tf_buffer = fake_buffer
    message = make_polygon()
    node._on_polygon(message)
    assert fake_buffer.calls[0][0:3] == ('odom', 'camera', 12_000_000_000)
    output = node.output_publisher.messages[-1]
    assert output.header.frame_id == 'odom'
    assert output.header.stamp == message.header.stamp
    assert output.polygon.points[0].x == pytest.approx(2.0)
    assert node.success_count == 1
    assert node.fallback_count == 0


def test_exact_tf_failure_drops_without_latest_fallback(node_factory):
    node = node_factory(fallback=False)
    node.tf_buffer = FakeBuffer(
        make_transform(), exact_exception=ExtrapolationException('future data'))
    node._on_polygon(make_polygon())
    assert node.output_publisher.messages == []
    assert node.drop_count == 1
    assert node.tf_failure_count == 1
    assert node.fallback_count == 0
    assert 'ExtrapolationException' in node.status_publisher.messages[-1].status[0].message


def test_explicit_latest_fallback_warns_and_counts(node_factory):
    node = node_factory(fallback=True)
    node.tf_buffer = FakeBuffer(
        make_transform(), exact_exception=ExtrapolationException('future data'))
    node._on_polygon(make_polygon())
    assert len(node.output_publisher.messages) == 1
    assert [call[2] for call in node.tf_buffer.calls] == [12_000_000_000, 0]
    assert node.tf_failure_count == 1
    assert node.fallback_count == 1
    assert node.status_publisher.messages[-1].status[0].message == 'OK_LATEST_FALLBACK'


def test_latest_fallback_failure_drops(node_factory):
    node = node_factory(fallback=True)
    node.tf_buffer = FakeBuffer(
        make_transform(),
        exact_exception=ExtrapolationException('future data'),
        latest_exception=LookupException('missing frame'),
    )
    node._on_polygon(make_polygon())
    assert node.output_publisher.messages == []
    assert node.drop_count == 1
    assert node.fallback_count == 0


def test_invalid_input_never_queries_tf(node_factory):
    node = node_factory()
    fake_buffer = FakeBuffer(make_transform())
    node.tf_buffer = fake_buffer
    invalid = make_polygon(stamp_sec=0)
    node._on_polygon(invalid)
    assert fake_buffer.calls == []
    assert node.output_publisher.messages == []
    assert node.invalid_input_count == 1
    assert node.drop_count == 1


def test_marker_array_contains_source_and_target_namespaces(node_factory):
    node = node_factory()
    node.tf_buffer = FakeBuffer(make_transform())
    node._on_polygon(make_polygon())
    markers = node.marker_publisher.messages[-1].markers
    assert [marker.ns for marker in markers] == [
        'source_polygon', 'source_vertices',
        'transformed_polygon', 'transformed_vertices',
    ]
    assert markers[0].header.frame_id == 'camera'
    assert markers[2].header.frame_id == 'odom'
