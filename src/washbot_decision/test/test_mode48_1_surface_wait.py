"""No DDS or hardware: mock all I/O, advance monotonic time deterministically."""
import json
import unittest
from unittest.mock import Mock
import test_vehicle_geometry_adapter as fixtures
from washbot_decision.vehicle_geometry_follow import Observation
from washbot_decision.mode48_1_monitor import render_status


class SurfaceWaitTests(unittest.TestCase):
    start = fixtures.AdapterTests.start
    tick = fixtures.AdapterTests.tick
    refresh = fixtures.AdapterTests.refresh
    assert_zero = fixtures.AdapterTests.assert_zero

    def node(self):
        n = fixtures.adapter()
        n.cfg.development_mode = True
        n.controller.current_tag_id = 'bay_start'
        n.test_logger = Mock()
        n.get_logger = lambda: n.test_logger
        self.assertTrue(self.start(n).success)
        return n

    def observe(self, n, now, lateral=None):
        self.refresh(n, now)
        n.geometry.update_scan(Observation(int(now*1e9), now, n.pose, None, False, True, lateral))
        self.tick(n, now)

    def test_no_surface_indefinite_zero_warning_throttled(self):
        n = self.node()
        for i in range(601):
            self.observe(n, 10.1+i*.02)
            self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
            self.assertEqual(n._waiting_reasons, ['vehicle_surface'])
        self.assert_zero(n)
        self.assertEqual(n.test_logger.warning.call_count, 2)
        self.assertIn('waiting_for_vehicle_surface', n.test_logger.warning.call_args.args[0])
        data = json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(data['waiting_reason'], ['vehicle_surface'])
        self.assertIn('等待：车辆表面(vehicle_surface)', render_status(data))
        self.assertEqual(n.geometry.reason, '')

    def test_surface_at_ten_seconds_without_heading_promotes_once(self):
        n = self.node()
        for i in range(501):
            self.observe(n, 10.1+i*.02)
        self.observe(n, 20.12, .200)
        self.assertEqual(n.geometry.state, 'INITIAL_FIT')
        self.observe(n, 20.14, .200)
        self.observe(n, 20.46, .200)
        self.assertEqual(n.geometry.state, 'FOLLOW')
        self.assert_zero(n)  # First FOLLOW transition still zero, no real publisher exists.
        self.assertFalse(n.geometry.observation)  # Must use a fresh post-transition scan.
        self.observe(n, 20.48, .200)
        command = n.cmd_pub.publish.call_args.args[0]
        self.assertGreater(command.linear.x, 0.)
        self.assertEqual(command.angular.z, 0.)
        line = render_status(dict(state='FOLLOW', lateral_valid=True, lateral_m=.200,
                                  heading_valid=False, warning='heading_invalid'))
        self.assertIn('heading pending', line)
        self.assertNotIn('WARN', line)

    def test_waiting_stream_or_authorization_loss_aborts(self):
        for name in ('scan', 'odom', 'allow', 'link'):
            with self.subTest(name=name):
                n = self.node()
                self.refresh(n, 11.)
                n.freshness.received[name] = 10.
                self.tick(n, 11.)
                self.assertEqual(n.geometry.state, 'ABORTED' if name == 'link' else 'WAIT_RECOVERY')
                if name == 'link': self.assertEqual(n.geometry.reason, name+'_stale')
                self.assert_zero(n)

    def test_surface_disappears_during_stopped_startup_returns_to_wait(self):
        n = self.node()
        self.observe(n, 10.2, .200)
        self.assertEqual(n.geometry.state, 'INITIAL_FIT')
        self.observe(n, 10.22)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.observe(n, 16.)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.assert_zero(n)
        self.observe(n, 16.1, .200)
        self.assertEqual(n.geometry.state, 'INITIAL_FIT')

    def test_initial_fit_sync_failure_cannot_be_hidden_by_surface_loss(self):
        n = self.node()
        self.observe(n, 10.2, .200)
        n.input_faults['scan_sync'] = 'scan_odom_unsynchronized'
        self.observe(n, 10.22)
        self.assertEqual(n.geometry.state, 'WAIT_RECOVERY')
        self.assertEqual(n.recovery.reason, 'scan_odom_unsynchronized')
        self.assert_zero(n)

    def test_waiting_reason_separates_vehicle_authorization_base_and_nfc(self):
        n = self.node()
        n.allowed = False
        self.assertIn('motion_authorization', n._geometry_wait_reasons(10.1))
        n.allowed = True
        n._base_link.communication_rearm_required = True
        self.assertIn('protocol5_rearm', n._geometry_wait_reasons(10.1))
        self.assertIn('base_ready', n._geometry_wait_reasons(10.1))
        n = fixtures.adapter()
        n.cfg.development_mode = True
        self.assertTrue(self.start(n).success)
        self.observe(n, 10.2, .200)
        data = json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(data['state'], 'WAIT_NFC')
        self.assertEqual(data['waiting_reason'], ['nfc'])

    def test_waiting_invalid_sensor_is_hard_but_sync_warmup_can_wait(self):
        for fault in ('scan_header_age', 'odom_header_age', 'scan_invalid', 'scan_processing_overrun', 'lidar_collision'):
            with self.subTest(fault=fault):
                n = self.node()
                n.input_faults['scan'] = fault
                self.refresh(n, 10.2)
                self.tick(n, 10.2)
                self.assertEqual(n.geometry.state, 'ABORTED' if fault == 'scan_invalid' else 'WAIT_RECOVERY')
                self.assert_zero(n)
        n = self.node()
        n.sync_gate.reset()
        n.input_faults['scan_sync'] = 'scan_odom_unsynchronized'
        self.observe(n, 10.2)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.assertIn('scan_sync', n._waiting_reasons)
        self.assert_zero(n)


if __name__ == '__main__':
    unittest.main()
