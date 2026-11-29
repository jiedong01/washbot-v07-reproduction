from types import SimpleNamespace as NS
import pytest
from builtin_interfaces.msg import Time

from washbot_debug_control.manual_ros_bridge import ManualRosBridge
from test_manual_ros_telemetry import base, header, imu, link, system

GID = bytes(range(24))


class FakeTime:
    def __init__(self): self.now = 10.
    def __call__(self): return self.now
    def advance(self, value): self.now += value
    @property
    def ros_ns(self): return 100_000_000_000 + round((self.now - 10.) * 1_000_000_000)
    def to_msg(self): return Time(sec=self.ros_ns // 1_000_000_000, nanosec=self.ros_ns % 1_000_000_000)


class Publisher:
    def __init__(self): self.messages = []
    def publish(self, message): self.messages.append(message)
    def get_subscription_count(self): return 1


class Node:
    def __init__(self, clock):
        self.clock = clock
        self.publishers = {}
        self.callbacks = {}
        self.conflict = False
    def get_clock(self): return NS(now=lambda: NS(nanoseconds=self.clock.ros_ns, to_msg=self.clock.to_msg))
    def get_name(self): return 'manual_test'
    def get_namespace(self): return '/'
    def create_publisher(self, typ, topic, qos):
        p = Publisher(); self.publishers[topic] = p; return p
    def create_subscription(self, typ, topic, callback, qos):
        self.callbacks[topic] = callback; return callback
    def get_publishers_info_by_topic(self, topic):
        own = NS(node_name=self.get_name(), node_namespace='/', endpoint_gid=GID)
        return [own, NS(node_name='other', node_namespace='/', endpoint_gid=bytes(reversed(GID)))] if self.conflict else [own]


def make_bridge():
    clock = FakeTime()
    node = Node(clock)
    values = dict(state_timeout_ms=200, system_state_timeout_ms=300,
                  imu_stale_threshold_ms=200, cmd_timeout_ms=250, valid_ms=100,
                  stopped_confirm_frames=2, stopped_linear_threshold=.02,
                  stopped_angular_threshold=.03)
    return ManualRosBridge(node, values, stop_timeout_s=2., clock=clock), node, clock


def feed(bridge, clock, frame, *, allowed):
    h = header(clock.ros_ns)
    bridge.on_link(link(header=h, motion_allowed=allowed, upper_layer_inhibit=not allowed,
                        fresh_twist_required=not allowed, motion_inhibit_reasons=0))
    bridge.on_system(system(frame_seq=frame))
    bridge.on_base(base(header=h, frame_seq=frame, cmd_seq_echo=100 + frame))
    bridge.on_imu(imu(header=h))


def diagnostics(stamp_ns=100_030_000_000):
    def row(name, pairs):
        return NS(name=name, values=[NS(key=k, value=v) for k, v in pairs.items()])
    return NS(header=header(stamp_ns), status=[row('washbot_base_driver/protocol5/communication', {
        'boot_id':'7', 'session_id':'42', 'protocol5_command_generation':'9',
        'motion_allowed':'true', 'fresh_twist_required':'false',
        'communication_rearm_required':'false'}),
        row('washbot_base_driver/protocol5/mode_camera_echo', {
        'mode_has_request':'true', 'mode_requested':'1', 'mode_actual':'1', 'mode_echo_matches':'true',
        'mode_acknowledged':'true', 'mode_command_session':'42',
        'mode_causally_confirmed':'true'})])


def test_initialization_needs_mode_stop_receipt_and_fresh_stopped_feedback():
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    assert not bridge.initialize_step()
    assert node.publishers['/base/mode_command'].messages[-1].data == 1
    clock.advance(.01); feed(bridge, clock, 2, allowed=False)
    assert not bridge.initialize_step()
    command = node.publishers['/base/heading_command'].messages[-1]
    assert command.mode == command.MODE_STOP and command.boot_id == 7
    bridge.on_receipt(NS(boot_id=7, session_id=42, command_generation=9,
                         command_sequence=command.sequence, wire_sequence=103,
                         publisher_gid=GID))
    clock.advance(.01); feed(bridge, clock, 3, allowed=True)
    assert not bridge.initialize_step()  # only one fresh stopped observation
    bridge.on_diagnostics(diagnostics())
    clock.advance(.01); feed(bridge, clock, 4, allowed=True)
    assert bridge.initialize_step()
    assert bridge.feedback().stopped_epoch == 0


def test_competing_heading_publisher_is_rejected():
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    node.conflict = True
    with pytest.raises(RuntimeError, match='ownership'):
        bridge.initialize_step()


def test_diagnostics_from_before_mode_request_do_not_confirm_readiness():
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    assert not bridge.initialize_step()
    clock.advance(.01); feed(bridge, clock, 2, allowed=True)
    bridge.on_diagnostics(diagnostics(99_990_000_000))
    assert bridge.feedback() is None


def test_feedback_inhibit_rejects_heading_but_still_allows_stop():
    from washbot_debug_control.manual_heading_inputs import ManualDecision, HEADING, STOP
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._mode_sent_at = 9.9
    bridge._mode_sent_ros_ns = 99_900_000_000
    bridge.on_diagnostics(diagnostics(100_000_000_000))
    bridge._new_relay(GID)
    bridge._initialized = True
    clock.advance(.01)
    feed(bridge, clock, 2, allowed=False)
    with pytest.raises(RuntimeError, match='feedback'):
        bridge.send_decision(ManualDecision(HEADING, .05, .5, 'active', 0))
    bridge.send_decision(ManualDecision(STOP, 0., None, 'stopping', 1))
    assert node.publishers['/base/heading_command'].messages[-1].mode == 0


def test_ros_topics_can_be_namespaced_for_isolated_integration():
    clock = FakeTime()
    node = Node(clock)
    values = dict(state_timeout_ms=200, system_state_timeout_ms=300,
                  imu_stale_threshold_ms=200, cmd_timeout_ms=250, valid_ms=100,
                  stopped_confirm_frames=2, stopped_linear_threshold=.02,
                  stopped_angular_threshold=.03)
    bridge = ManualRosBridge(node, values, stop_timeout_s=2., clock=clock,
                             topics={'command': '/test/command', 'link': '/test/link'})
    assert '/test/command' in node.publishers
    assert '/test/link' in node.callbacks
    assert bridge._publisher_gid() == GID


def test_mode_echo_without_ack_does_not_authorize_feedback():
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    assert not bridge.initialize_step()
    clock.advance(.01); feed(bridge, clock, 2, allowed=True)
    diag = diagnostics(100_010_000_000)
    for entry in diag.status[1].values:
        if entry.key == 'mode_acknowledged': entry.value = 'false'
    bridge.on_diagnostics(diag)
    assert bridge.feedback() is None


def test_competing_publisher_blocks_motion_but_preserves_own_stop_attempt():
    from washbot_debug_control.manual_heading_inputs import ManualDecision, HEADING, STOP
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._mode_sent_at = 9.9
    bridge._mode_sent_ros_ns = 99_900_000_000
    bridge.on_diagnostics(diagnostics(100_000_000_000))
    bridge._new_relay(GID)
    bridge._initialized = True
    node.conflict = True
    with pytest.raises(RuntimeError, match='ownership'):
        bridge.send_decision(ManualDecision(HEADING, .05, .5, 'active', 0))
    bridge.send_decision(ManualDecision(STOP, 0., None, 'stopping', 1))
    assert node.publishers['/base/heading_command'].messages[-1].mode == 0


def test_stop_and_confirm_requires_new_stop_epoch_and_fresh_feedback(monkeypatch):
    bridge, _, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._new_relay(GID)
    sent = []
    monkeypatch.setattr(bridge, 'send_decision', lambda value: sent.append(value))
    monkeypatch.setattr(bridge, 'feedback', lambda: NS(stopped_epoch=bridge._relay.stopped_epoch))
    class Executor:
        calls = 0
        def spin_once(self, timeout_sec):
            self.calls += 1
            clock.advance(timeout_sec)
            if self.calls == 2:
                bridge._relay.stopped_epoch = 1
    assert bridge.stop_and_confirm(Executor(), 2.)
    assert sent and all(item.mode == 'stop' and item.stop_epoch == 1 for item in sent)


def test_stop_and_confirm_relay_error_attempts_emergency_without_claiming_stop(monkeypatch):
    bridge, _, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._new_relay(GID)
    attempted = []
    def broken(_): raise RuntimeError('disconnected')
    monkeypatch.setattr(bridge, 'send_decision', broken)
    monkeypatch.setattr(bridge, 'attempt_emergency_stop', lambda: attempted.append(True))
    assert not bridge.stop_and_confirm(NS(), 2.)
    assert attempted and bridge.failure.startswith('stop_send_failed:')


def test_new_owner_can_only_attempt_stop_while_previous_heading_is_latched():
    from washbot_msgs.msg import BaseLinkState
    bridge, node, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    assert not bridge.initialize_step()  # request MANUAL mode
    clock.advance(.01); feed(bridge, clock, 2, allowed=False)
    clock.advance(.001)
    bridge.on_link(link(header=header(clock.ros_ns), motion_allowed=False,
                        motion_inhibited=True, upper_layer_inhibit=True,
                        motion_inhibit_reasons=BaseLinkState.MOTION_INHIBIT_LEGACY,
                        reason='heading_input_latched_stop'))
    assert not bridge.initialize_step()
    sent = node.publishers['/base/heading_command'].messages
    assert sent and sent[-1].mode == sent[-1].MODE_STOP
    assert bridge.feedback() is None


def test_mode_echo_without_post_ack_causal_proof_cannot_authorize_feedback():
    bridge, _, clock = make_bridge()
    feed(bridge, clock, 1, allowed=False)
    assert not bridge.initialize_step()
    clock.advance(.01); feed(bridge, clock, 2, allowed=True)
    diag = diagnostics(100_010_000_000)
    diag.status[1].values = [row for row in diag.status[1].values
                             if row.key != 'mode_causally_confirmed']
    bridge.on_diagnostics(diag)
    assert bridge.feedback() is None


def test_active_heading_latch_exposes_specific_failure():
    from washbot_msgs.msg import BaseLinkState
    bridge, _, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._initialized = True
    clock.advance(.01)
    bridge.on_link(link(header=header(clock.ros_ns), motion_allowed=False,
                        motion_inhibited=True, upper_layer_inhibit=True,
                        motion_inhibit_reasons=BaseLinkState.MOTION_INHIBIT_LEGACY,
                        reason='heading_input_latched_stop'))
    assert bridge.failure == 'heading_input_latched_stop'


def test_command_publication_and_feedback_update_are_serialized(monkeypatch):
    import threading
    from washbot_debug_control.manual_heading_inputs import ManualDecision, STOP
    bridge, _, clock = make_bridge()
    feed(bridge, clock, 1, allowed=True)
    bridge._new_relay(GID)
    entered, release, callback_done = threading.Event(), threading.Event(), threading.Event()
    def blocked_sink(_):
        entered.set()
        assert release.wait(1.)
    monkeypatch.setattr(bridge, '_send', blocked_sink)
    publisher = threading.Thread(target=lambda: bridge.send_decision(
        ManualDecision(STOP, 0., None, 'stopping', 1)))
    clock.advance(.01)
    publisher.start()
    assert entered.wait(1.)
    new_link = link(header=header(clock.ros_ns), motion_inhibit_reasons=0)
    callback = threading.Thread(target=lambda: (bridge.on_link(new_link), callback_done.set()))
    callback.start()
    try:
        assert not callback_done.wait(.05), 'feedback raced an in-flight publication'
    finally:
        release.set(); publisher.join(1.); callback.join(1.)
    assert callback_done.is_set()
