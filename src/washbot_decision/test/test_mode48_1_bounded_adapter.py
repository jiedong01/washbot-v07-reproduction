"""48.1 startup timeout regressions; all ROS I/O mocked, never rclpy.init()."""
import unittest
from unittest.mock import patch
from std_msgs.msg import String
import test_vehicle_geometry_adapter as fixtures
from washbot_decision.vehicle_geometry_follow_node import ScanOdomSyncGate


class StartupBoundsTests(unittest.TestCase):
    start=fixtures.AdapterTests.start
    tick=fixtures.AdapterTests.tick
    refresh=fixtures.AdapterTests.refresh
    assert_zero=fixtures.AdapterTests.assert_zero

    def node(self):
        n=fixtures.adapter();n.cfg.development_mode=True;n.controller.current_tag_id='bay_start'
        return n

    def rearm_node(self):
        n=self.node();n.allowed=False;n.controller.motion_allowed=False
        l=n._base_link;l.state=3;l.communication_rearm_required=True;l.motion_inhibited=True
        l.motion_inhibit_reasons=2;l.reason='communication_ready_rearm_required'
        self.assertTrue(self.start(n).success)
        return n

    def test_rearm_short_wait_then_terminal_timeout(self):
        n=self.rearm_node()
        for t in (10.1,11.,13.,15.):
            self.refresh(n,t);self.tick(n,t);self.assertTrue(n._armed())
        self.refresh(n,15.2);self.tick(n,15.2)
        self.assertEqual(n.geometry.state,'ABORTED');self.assertEqual(n.geometry.reason,'rearm_failed_timeout')
        self.assert_zero(n)

    def test_rearm_recovery_breaks_consecutive_timer(self):
        n=self.rearm_node();self.tick(n,10.1)
        self.refresh(n,14.);n._base_link.communication_rearm_required=False
        n._base_link.motion_inhibited=False;n._base_link.motion_inhibit_reasons=0
        n.allowed=True
        self.tick(n,14.);self.assertIsNone(n._startup_rearm_since)
        self.assertTrue(n._armed());self.assert_zero(n)

    def test_late_base_ack_does_not_hide_bridge_timeout(self):
        n=self.rearm_node();self.tick(n,10.1)
        n._base_link.communication_rearm_required=False;n._base_link.motion_inhibit_reasons=0
        n._base_link.motion_inhibited=False
        self.refresh(n,15.2);self.tick(n,15.2)
        self.assertEqual(n.geometry.reason,'rearm_failed_timeout');self.assert_zero(n)

    def failed_scan(self,n,t):
        self.refresh(n,t);n.sync_gate.reset();n.input_faults['scan_sync']='scan_odom_unsynchronized'
        self.tick(n,t)

    def test_startup_sync_continuous_failure_timeout(self):
        n=self.node();self.start(n)
        for t in (10.1,13.,19.9):self.failed_scan(n,t);self.assertTrue(n._armed())
        self.failed_scan(n,20.2)
        self.assertEqual(n.geometry.state,'WAIT_RECOVERY');self.assertEqual(n.recovery.reason,'scan_odom_unsynchronized');self.assert_zero(n)

    def test_one_real_match_resets_timer_before_five_scan_ready(self):
        n=self.node();self.start(n)
        self.failed_scan(n,10.1);self.failed_scan(n,19.)
        # Real adapter scan path (not just changing the timeout bookkeeping).
        n.pose_history.clear();n.pose_history.append((10_100_000_000,n.pose))
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=19.01):
            n._on_scan(fixtures.AdapterTests().scan(10_100_000_000))
        self.assertIsNone(n._startup_sync_failed_since)
        self.assertEqual(n.sync_gate.consecutive,1);self.assertFalse(n.sync_gate.ready)
        self.failed_scan(n,19.1);self.failed_scan(n,28.9)
        self.assertTrue(n._armed());self.assert_zero(n)

    def test_nfc_transition_does_not_restart_failure_window(self):
        n=self.node();n.controller.current_tag_id='';self.start(n)
        self.failed_scan(n,10.1);self.failed_scan(n,18.)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=18.):
            n._on_nfc(String(data='bay_start'))
        self.assertTrue(n._armed())
        self.failed_scan(n,20.2);self.assertEqual(n.geometry.state,'WAIT_RECOVERY');self.assertEqual(n.recovery.reason,'scan_odom_unsynchronized')


if __name__=='__main__':unittest.main()
