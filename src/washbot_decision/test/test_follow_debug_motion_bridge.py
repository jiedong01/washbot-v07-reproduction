"""No DDS/hardware: verify confirmed rearm, loss recovery and fail-closed allow."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from washbot_msgs.msg import BaseLinkState
from washbot_decision.follow_debug_motion_bridge import FollowDebugMotionBridge


class RearmTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.time_patch = patch('washbot_decision.follow_debug_motion_bridge.time.monotonic',
                                side_effect=lambda: self.now)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)
        n = self.node = FollowDebugMotionBridge.__new__(FollowDebugMotionBridge)
        n._link = None
        n._link_received = -math.inf
        n._last_link_stamp = 0
        n._rearm_generation = None
        n._rearm_state = 'REARM_PENDING'
        n._pending_since = None
        n._last_rearm_sent_generation = None
        n._last_rearm_sent_time = -math.inf
        n._rearm_attempts = 0
        n._last_retry_log = -math.inf
        n._last_allow = False
        n._last_log_key = None
        n._mode = 1
        n._rearm_retry_period = .2
        n._rearm_timeout_s = 3.
        self.log = Mock()
        n.get_logger = lambda: self.log
        n.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.now*1e9)))
        for name in ['allow_pub', 'rearm_pub', 'mode_pub']:
            setattr(n, name, Mock())
        self.sent = []
        n.rearm_pub.publish.side_effect = lambda msg: self.sent.append((self.now, msg.data))

    def link(self, required=True, generation=3, **overrides):
        msg = BaseLinkState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(self.now*1e9), 10**9)
        for k in ['communication_ready', 'transport_connected', 'base_state_fresh', 'ultrasonic_state_fresh']:
            setattr(msg, k, True)
        for k in ['odom_availability', 'imu_availability', 'ultrasonic_availability']:
            setattr(msg, k, 1)
        msg.communication_rearm_required = required
        msg.motion_inhibited = required
        msg.motion_inhibit_reasons = 2 if required else 0
        msg.motion_allowed = not required
        msg.command_generation = generation
        for k, v in overrides.items(): setattr(msg, k, v)
        self.node._on_link(msg)
        self.node._tick()
        return msg

    def assert_disallowed(self):
        self.assertFalse(self.node._motion_allowed())
        self.assertFalse(self.node.allow_pub.publish.call_args.args[0].data)

    def test_first_ack_confirmed_only_by_link(self):
        self.link()
        self.assertEqual(self.sent, [(10., 3)])
        self.assertEqual(self.node._rearm_state, 'REARM_PENDING')
        self.assert_disallowed()
        self.now += .1
        self.link(required=False)
        self.assertEqual(self.node._rearm_state, 'REARM_CONFIRMED')
        self.assertTrue(self.node._motion_allowed())
        self.assertTrue(self.node.allow_pub.publish.call_args.args[0].data)
        self.now += .21
        self.link(required=False)
        self.assertEqual(len(self.sent), 1)

    def test_first_lost_ack_retried_then_confirmed(self):
        self.link()
        self.now += .199
        self.link()
        self.assertEqual(len(self.sent), 1)
        self.assert_disallowed()
        self.now = 10.201
        self.link()
        self.assertEqual(self.sent, [(10., 3), (10.201, 3)])
        self.assert_disallowed()
        self.now += .01
        self.link(required=False)
        self.assertTrue(self.node._motion_allowed())
        self.assertEqual(len(self.sent), 2)

    def test_same_generation_retries_never_faster_than_period(self):
        for i in range(250):
            self.now = 10. + i*.01
            self.link()
            self.assert_disallowed()
        self.assertGreater(len(self.sent), 5)
        self.assertLessEqual(len(self.sent), 13)
        self.assertTrue(all(b[0]-a[0] >= .2 for a, b in zip(self.sent, self.sent[1:])))
        retries = [c for c in self.log.info.call_args_list if 'rearm retry' in c.args[0]]
        self.assertLessEqual(len(retries), 3)

    def test_generation_change_and_repeat_request_restart_handshake(self):
        self.link()
        self.now += .01
        self.link(required=False)
        self.now += .01
        self.link(generation=4)
        self.assertEqual([x[1] for x in self.sent], [3, 4])
        self.assert_disallowed()
        self.now += .01
        self.link(required=False, generation=4)
        self.now += .01
        self.link(generation=4)
        self.assertEqual([x[1] for x in self.sent], [3, 4, 4])
        self.assert_disallowed()

    def test_timeout_latches_disallowed_and_new_generation_can_retry(self):
        for i in range(321):
            self.now = 10. + i*.01
            self.link()
        self.assertEqual(self.node._rearm_state, 'REARM_TIMEOUT')
        count = len(self.sent)
        self.assertGreater(count, 1)
        self.assert_disallowed()
        self.log.error.assert_called_once()
        self.assertIn('rearm_ack_timeout', self.log.error.call_args.args[0])
        self.now += .01
        self.link(required=False)  # A late reply cannot release a timed-out attempt.
        self.assert_disallowed()
        self.assertEqual(len(self.sent), count)
        self.now += .01
        self.link(generation=4)
        self.assertEqual(self.node._rearm_state, 'REARM_PENDING')
        self.assertEqual(self.sent[-1][1], 4)

    def test_not_ready_neither_sends_nor_confirms(self):
        self.link(communication_ready=False)
        self.assertFalse(self.sent)
        self.assert_disallowed()
        self.now += .1
        self.link(required=False, communication_ready=False)
        self.assertNotEqual(self.node._rearm_state, 'REARM_CONFIRMED')
        self.assert_disallowed()
        self.now += .1
        self.link()
        self.assertEqual(len(self.sent), 1)

    def test_no_link_and_stale_confirmation_revoke_allow(self):
        self.node._tick()
        self.assert_disallowed()
        msg = self.link(required=False)
        self.assertTrue(self.node._motion_allowed())
        self.now += .31
        self.node._on_link(msg)  # Duplicate header must not renew lease.
        self.node._tick()
        self.assert_disallowed()
        self.assertFalse(self.sent)

    def test_stale_header_cannot_confirm_even_on_new_arrival(self):
        msg = self.link()
        self.now += 1.
        msg.header.stamp.nanosec = 1
        msg.communication_rearm_required = False
        self.node._on_link(msg)
        self.node._tick()
        self.assert_disallowed()
        self.assertNotEqual(self.node._rearm_state, 'REARM_CONFIRMED')

    def test_pending_link_loss_still_times_out_without_sending_stale_ack(self):
        self.link()
        self.now = 13.01
        self.node._tick()
        self.assertEqual(self.node._rearm_state, 'REARM_TIMEOUT')
        self.assertEqual(len(self.sent), 1)
        self.assert_disallowed()

    def test_confirmed_still_requires_other_safety_gates(self):
        self.link(required=False)
        for key, value in [('motion_inhibited', True), ('motion_inhibit_reasons', 8),
                           ('transport_connected', False), ('base_state_fresh', False),
                           ('ultrasonic_state_fresh', False), ('motion_allowed', False),
                           ('fresh_twist_required', True), ('safety_state', 1),
                           ('odom_availability', 2), ('imu_availability', 3),
                           ('ultrasonic_availability', 4)]:
            with self.subTest(key=key):
                self.now += .01
                self.link(required=False, **{key: value})
                self.assert_disallowed()


if __name__ == '__main__':
    unittest.main()
