"""Unit tests for Protocol 5 camera servo client helpers."""

from __future__ import annotations

from washbot_msgs.msg import SystemState

from washbot_decision.camera_servo_client import (
    CameraServoClient,
    WaitResult,
    is_camera_at_target,
)


def test_is_camera_at_target_ready_level():
    assert is_camera_at_target(
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_STATE_READY,
    )


def test_is_camera_at_target_rejects_mismatch_and_moving():
    assert not is_camera_at_target(
        SystemState.CAMERA_TARGET_DOWN,
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_STATE_READY,
    )
    assert not is_camera_at_target(
        SystemState.CAMERA_TARGET_DOWN,
        SystemState.CAMERA_TARGET_DOWN,
        SystemState.CAMERA_STATE_MOVING,
    )


def test_is_camera_at_target_unverified_gate():
    assert not is_camera_at_target(
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_STATE_ACCEPTED_UNVERIFIED,
        accept_unverified=False,
    )
    assert is_camera_at_target(
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_STATE_ACCEPTED_UNVERIFIED,
        accept_unverified=True,
    )


class _FakeNode:
    def __init__(self) -> None:
        self.published = []
        self._sub_cb = None

    def create_publisher(self, msg_type, topic, qos):
        del msg_type, topic, qos
        parent = self

        class _Pub:
            def publish(self, message):
                parent.published.append(int(message.data))

        return _Pub()

    def create_subscription(self, msg_type, topic, callback, qos):
        del msg_type, topic, qos
        self._sub_cb = callback
        return object()


def test_set_target_publishes_level_and_down():
    node = _FakeNode()
    client = CameraServoClient(node)  # type: ignore[arg-type]
    client.set_target(SystemState.CAMERA_TARGET_LEVEL)
    client.set_target(SystemState.CAMERA_TARGET_DOWN)
    assert node.published == [
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_TARGET_DOWN,
    ]


def test_wait_until_success_via_injected_echo():
    node = _FakeNode()
    client = CameraServoClient(node)  # type: ignore[arg-type]
    spins = {'n': 0}

    def spin_once():
        spins['n'] += 1
        if spins['n'] == 2:
            msg = SystemState()
            msg.camera_target = SystemState.CAMERA_TARGET_DOWN
            msg.camera_state = SystemState.CAMERA_STATE_READY
            node._sub_cb(msg)

    result = client.wait_until(
        SystemState.CAMERA_TARGET_DOWN,
        timeout_s=1.0,
        spin_once=spin_once,
        sleep_s=0.0,
    )
    assert result == WaitResult(
        True, 'ok',
        SystemState.CAMERA_TARGET_DOWN,
        SystemState.CAMERA_STATE_READY,
    )


def test_wait_until_timeout_target_mismatch():
    node = _FakeNode()
    client = CameraServoClient(node)  # type: ignore[arg-type]

    def spin_once():
        msg = SystemState()
        msg.camera_target = SystemState.CAMERA_TARGET_LEVEL
        msg.camera_state = SystemState.CAMERA_STATE_READY
        node._sub_cb(msg)

    result = client.wait_until(
        SystemState.CAMERA_TARGET_DOWN,
        timeout_s=0.15,
        spin_once=spin_once,
        sleep_s=0.0,
    )
    assert result.ok is False
    assert result.reason == 'camera_target_not_confirmed'


def test_goto_publishes_then_waits():
    node = _FakeNode()
    client = CameraServoClient(node)  # type: ignore[arg-type]

    def spin_once():
        msg = SystemState()
        msg.camera_target = SystemState.CAMERA_TARGET_LEVEL
        msg.camera_state = SystemState.CAMERA_STATE_READY
        node._sub_cb(msg)

    result = client.goto_level(
        timeout_s=1.0, spin_once=spin_once)
    assert node.published == [SystemState.CAMERA_TARGET_LEVEL]
    assert result.ok
