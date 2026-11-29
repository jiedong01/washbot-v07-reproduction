"""Adapter tests without rclpy.init, Node construction, DDS, or real publishers."""
from collections import deque
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from washbot_msgs.msg import BaseLinkState

from washbot_decision.vehicle_geometry_follow import (
    Freshness, GeometryConfig, GeometryController, LocalScanGeometry, Pose, Observation,
)
from washbot_decision.vehicle_geometry_follow_node import VehicleGeometryFollowNode, ScanOdomSyncGate, pose_at
from washbot_decision.vehicle_lidar_follow import FollowController, FollowState


def adapter():
    # __init__ is deliberately NEVER invoked: all I/O is replaced before calls.
    node = VehicleGeometryFollowNode.__new__(VehicleGeometryFollowNode)
    node.cfg = GeometryConfig()
    node.geometry = GeometryController(node.cfg)
    node.local_geometry = LocalScanGeometry(node.cfg)
    node.geometry.perception = node.local_geometry
    node.controller = FollowController()
    node.freshness = Freshness()
    node.input_faults = {}
    node.sync_gate = ScanOdomSyncGate()
    for stamp in range(1, 6):
        node.sync_gate.record(stamp, True, 10.)
    node.geometry_process_every_n_scans = 2
    node.armed_geometry_timeout_s = 5.0
    node._armed_since = None
    node._waiting_elapsed_s = 0.0
    node._waiting_reasons = []
    node._geometry_scan_index = 0
    node._sync_started = 10.
    node._sync_ready_elapsed = None
    node._last_sync_warning = -math.inf
    node._sync_diagnostic = {}
    node.pose = Pose(0, 0, 0)
    node.pose_history = deque([(10_000_000_000, node.pose)], maxlen=200)
    node.allowed = True
    node.controller.motion_allowed = True
    node.get_publishers_info_by_topic = lambda topic: [SimpleNamespace(node_namespace='/', node_name='base_driver_node', endpoint_gid=b'writer1')]
    node._base_link = BaseLinkState()
    for name in ('communication_ready', 'transport_connected', 'base_state_fresh', 'ultrasonic_state_fresh'):
        setattr(node._base_link, name, True)
    for name in ('odom_availability', 'imu_availability', 'ultrasonic_availability'):
        setattr(node._base_link, name, 1)
    for name in ('scan', 'odom', 'link', 'allow'):
        node.freshness.touch(name, 10.)
    node.geometry.update_scan(Observation(10_000_000_000, 10., node.pose, None, False, True))
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_100_000_000))
    node.get_logger = lambda: Mock()
    for name in ('cmd_pub', 'state_pub', 'progress_pub', 'diagnostics_pub', 'lateral_measure_pub', 'bearing_measure_pub', 'heading_error_pub'):
        setattr(node, name, Mock())
    node._last_diag = 10.
    node._sample_path = Mock()
    node._publish_vehicle_envelope_once = Mock()
    return node


class AdapterTests(unittest.TestCase):
    def test_development_mode_preserves_adapter_hard_safety(self):
        original = adapter
        def development_adapter():
            n = original()
            n.cfg.development_mode = True
            return n
        with patch(__name__ + '.adapter', side_effect=development_adapter):
            for name in ('test_wrong_fov_frame_and_nonfinite_odom_latch',
                         'test_odom_jump_never_updates_lap'):
                with self.subTest(safety=name):
                    getattr(self, name)()

    def test_wait_nfc_diagnostic_matches_external_state(self):
        n = adapter()
        self.assertTrue(self.start(n).success)
        self.make_fit(n, 10.2)
        self.refresh(n, 10.2)
        self.tick(n, 10.2)
        import json
        data = json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(data['state'], 'WAIT_NFC')
        self.assertEqual(data['geometry_state'], 'IDLE')
        self.assertEqual(data['waiting_reason'], ['waiting_for_nfc_tag'])

    def test_lap_path_is_reset_only_on_first_actual_follow(self):
        n=adapter();n.controller.state=FollowState.FOLLOWING
        n._path_samples=[(9.,9.)];n.controller.arc_length_m=4.
        m=Odometry();m.header.frame_id='odom';m.child_frame_id='base_footprint'
        m.header.stamp.sec=10;m.header.stamp.nanosec=10000000;m.pose.pose.orientation.w=1.
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=10.01):n._on_odom(m)
        n._sample_path.assert_not_called();self.assertEqual(n._path_samples,[(9.,9.)])
        self.make_fit(n,10.02);n.geometry._enter_follow(n.geometry.observation.fit,Pose(1.,2.,.1),10.02)
        n._sync_lap_accounting()
        self.assertEqual(n._path_samples,[]);self.assertEqual(n.controller.arc_length_m,0.)
        self.assertEqual(n.controller.start_xy,(1.,2.));n._sample_path.assert_called_once_with(1.,2.)
        n.controller.arc_length_m=1.;n._sync_lap_accounting();self.assertEqual(n.controller.arc_length_m,1.)

    def test_independent_topic_validity_and_heading_age(self):
        n=adapter();n.geometry.update_scan(Observation(10_100_000_000,10.1,n.pose,None,False,True,.200))
        validity=n._geometry_validity(10.15)
        self.assertTrue(validity['lateral_valid']);self.assertFalse(validity['heading_valid']);self.assertFalse(validity['edge_valid'])
        self.assertAlmostEqual(n._geometry_measurements(10.15)[0],.200)
        self.assertTrue(math.isnan(n._geometry_measurements(10.15)[1]))
        self.make_fit(n,10.2);n.geometry.observation.fit.heading_age=3.99
        self.assertFalse(n._geometry_validity(10.25)['heading_valid'])
        n.geometry.observation.fit.heading_frozen=True
        self.assertTrue(n._geometry_validity(10.25)['heading_valid'])

    def test_legacy_abs_yaw_nfc_cannot_finish_mode481(self):
        n=adapter();n.controller.state=FollowState.FOLLOWING
        n.controller.start_xy=(0.,0.);n.controller.last_xy=(0.,0.)
        n.controller.last_yaw=0.;n.controller.yaw_traveled_rad=100.
        n.controller.current_tag_id='bay_start'
        m=Odometry();m.header.stamp.sec=10;m.header.stamp.nanosec=10000000
        m.header.frame_id='odom';m.child_frame_id='base_footprint'
        m.pose.pose.orientation.w=1.
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=10.01):
            n._on_odom(m)
        self.assertEqual(n.controller.state,FollowState.FOLLOWING)
        self.assertEqual(n.geometry.confirmed_corner_count,0)
        n._publish_vehicle_envelope_once.assert_not_called()

    def test_completed_geometry_keeps_envelope_downstream(self):
        n=adapter();n.controller.state=FollowState.FOLLOWING
        n.geometry.state='FOLLOW';self.make_fit(n,10.)
        def complete(*args, **kwargs):
            n.geometry.state='COMPLETED';n.geometry.reason='four_corners_closed_loop'
            return 0.,0.
        n.geometry.step=complete
        self.tick(n,10.01)
        self.assertEqual(n.controller.state,FollowState.COMPLETED)
        n._publish_vehicle_envelope_once.assert_called_once()
        self.assert_zero(n)
        self.tick(n,10.02)
        n._publish_vehicle_envelope_once.assert_called_once()

    def test_measurement_topics_use_current_relative_geometry_and_expire(self):
        n=adapter();self.make_fit(n,10.01)
        n.geometry.observation.fit.tangent=.1
        n.pose=Pose(0,0,.03)
        lateral,bearing=n._geometry_measurements(10.1)
        self.assertAlmostEqual(lateral,.200)
        self.assertAlmostEqual(bearing,math.degrees(.07))
        n.geometry.state='CORNER_ARC'
        self.assertTrue(math.isnan(n._geometry_measurements(10.1)[1]))
        self.assertTrue(all(math.isnan(v) for v in n._geometry_measurements(10.5)))

    def scan(self, ns):
        msg = LaserScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)
        msg.header.frame_id = 'rplidar_link'
        msg.angle_min, msg.angle_max = -math.pi/2, math.pi/2
        msg.angle_increment = math.pi/180
        msg.range_min, msg.range_max = .01, 10.
        msg.ranges = [.3]*181
        return msg

    def feed(self, node, ns):
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            node._on_scan(self.scan(ns))

    def warming(self):
        n = adapter()
        n.sync_gate = ScanOdomSyncGate()
        return n

    def tick(self, n, now):
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=now):
            n._control_tick()

    def start(self, n, now=10.1):
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=now):
            return n._on_start(Trigger.Request(), Trigger.Response())

    def assert_zero(self, n):
        self.assertTrue(n.cmd_pub.publish.called)
        for call in n.cmd_pub.publish.call_args_list:
            m = call.args[0]
            self.assertEqual((m.linear.x, m.linear.y, m.linear.z,
                              m.angular.x, m.angular.y, m.angular.z), (0.,)*6)

    def make_fit(self, n, now):
        # Deterministic valid local wall; geometry core tests cover fit algorithms.
        from washbot_decision.vehicle_geometry_follow import Fit
        import numpy as np
        fit = Fit(.200, 0., np.array([0., 1.]), np.array([[0., .200], [.3, .200]]),
                  .001, 1., .3)
        n.geometry.update_scan(Observation(int(now*1e9), now, n.pose, fit, False, True))

    def refresh(self, n, now):
        for key in ('scan', 'odom', 'allow', 'link'):
            n.freshness.received[key] = now
        n.sync_gate.last_ok = now

    def test_armed_automatically_enters_initial_fit_then_follow(self):
        n = self.warming()
        n.controller.current_tag_id = 'bay_start'
        self.assertTrue(self.start(n).success)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.tick(n, 10.1)
        self.assert_zero(n)
        for i in range(5):
            self.feed(n, 10_000_000_001+i*1_000_000)
        self.assertTrue(n.sync_gate.ready)
        self.make_fit(n, 10.1)
        self.tick(n, 10.1)
        self.assertEqual(n.geometry.state, 'INITIAL_FIT')
        self.assertEqual(n.controller.state, FollowState.FOLLOWING)
        self.assertFalse(n._armed())
        self.assert_zero(n)  # Transition tick itself is also zero.
        self.tick(n, 10.11)  # Establish original stopped-dwell timer.
        self.refresh(n, 10.5)
        self.make_fit(n, 10.5)
        self.tick(n, 10.5)
        self.assertEqual(n.geometry.state, 'FOLLOW')

    def test_armed_timeout_zero_and_diagnostic_reasons(self):
        import json
        n = self.warming()
        n.geometry.observation = None
        self.assertTrue(self.start(n).success)
        for now in (10.2, 11., 12., 14.9, 15.1):
            n.freshness.received['link'] = now
            n.freshness.received['allow'] = now
            self.tick(n, now)
        self.assertEqual(n.geometry.state, 'ABORTED')
        self.assertEqual(n.geometry.reason, 'geometry_not_ready_timeout')
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        self.assert_zero(n)
        diag = json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertFalse(diag['armed'])
        self.assertIn('scan_odom_not_ready', diag['waiting_reason'])
        self.assertIn('fit_invalid', diag['waiting_reason'])
        self.assertIn('scan_not_fresh', diag['waiting_reason'])
        self.assertGreaterEqual(diag['waiting_elapsed_s'], 5.)
        self.refresh(n, 15.2)
        for i in range(5):
            n.sync_gate.record(20_000_000_000+i, True, 15.2)
        self.make_fit(n, 15.2)
        self.tick(n, 15.2)
        self.assertEqual(n.geometry.state, 'ABORTED')
        self.assert_zero(n)

    def test_start_rejects_hard_faults_even_without_sync(self):
        for fault in ('motion_not_allowed', 'link_stale', 'communication', 'inhibit',
                      'rearm', 'ultrasonic', 'metadata', 'collision'):
            with self.subTest(fault=fault):
                n = self.warming()
                if fault == 'motion_not_allowed': n.allowed = False
                elif fault == 'link_stale': n.freshness.received['link'] = 9.
                elif fault == 'communication': n._base_link.communication_ready = False
                elif fault == 'inhibit': n._base_link.motion_inhibited = True
                elif fault == 'rearm': n._base_link.communication_rearm_required = True
                elif fault == 'ultrasonic': n._base_link.ultrasonic_availability = 2
                elif fault == 'metadata': n.input_faults['scan'] = 'scan_metadata_or_frame'
                elif fault == 'collision': n.input_faults['scan'] = 'lidar_collision'
                self.assertFalse(self.start(n).success)
                self.assertFalse(n._armed())
                self.assert_zero(n)

    def test_armed_transient_failure_waits_but_hard_fault_aborts(self):
        for hard in ('motion', 'collision', 'link'):
            n = self.warming()
            self.assertTrue(self.start(n).success)
            n._invalid('scan_sync', 'scan_odom_unsynchronized')
            self.tick(n, 10.1)
            self.assertTrue(n._armed())
            if hard == 'motion': n._on_motion_allow(Bool(data=False))
            elif hard == 'collision': n._invalid('scan', 'lidar_collision')
            else:
                n._base_link.motion_inhibited = True
                self.tick(n, 10.1)
            self.assertEqual(n.geometry.state, 'ABORTED')
            self.assert_zero(n)

    def test_armed_duplicate_start_does_not_extend_deadline_and_abort_cancels(self):
        n = self.warming()
        self.assertTrue(self.start(n).success)
        self.assertFalse(self.start(n, 10.15).success)
        self.assertEqual(n._armed_since, 10.1)
        n._on_abort(Trigger.Request(), Trigger.Response())
        self.assertFalse(n._armed())
        self.make_fit(n, 10.1)
        self.tick(n, 10.1)
        self.assertEqual(n.geometry.state, 'ABORTED')
        self.assert_zero(n)

    def test_stale_fit_or_missing_allow_never_promotes(self):
        n = adapter()
        n.controller.current_tag_id = 'bay_start'
        self.make_fit(n, 10.05)  # Prior to this START, must not be reused.
        n.freshness.received.pop('allow')
        n.allowed = False
        self.assertTrue(self.start(n).success)
        self.tick(n, 10.1)
        self.assertTrue(n._armed())
        self.assertIn('fit_invalid', n._waiting_reasons)
        self.assertIn('motion_not_allowed', n._waiting_reasons)
        self.assert_zero(n)

    def test_no_heavy_fit_before_five_real_scans_and_alternate_after(self):
        n = self.warming()
        with patch.object(n.local_geometry, 'observe') as heavy:
            heavy.return_value = n.geometry.observation
            for i in range(4):
                self.feed(n, 10_000_000_000+i*1_000_000)
            heavy.assert_not_called()
            for i in range(4, 10):
                self.feed(n, 10_000_000_000+i*1_000_000)
                self.feed(n, 10_000_000_000+i*1_000_000)
                with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
                    n._control_tick()
            self.assertEqual(heavy.call_count, 3)
            self.assertEqual([c.args[0].stamp for c in heavy.call_args_list],
                             [10_004_000_000, 10_006_000_000, 10_008_000_000])

    def test_skipped_geometry_frame_still_stops_for_collision(self):
        n = adapter()
        n._geometry_scan_index = 1
        n.controller.state = FollowState.FOLLOWING
        msg = self.scan(10_010_000_000)
        msg.ranges = [.02]*181
        with patch.object(n.local_geometry, 'observe') as heavy:
            with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
                n._on_scan(msg)
            heavy.assert_not_called()
        self.assertEqual(n.geometry.reason, 'lidar_collision')
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        self.assertFalse(n.sync_gate.ready)

    def test_skipped_geometry_preserves_observation_and_checks_sync(self):
        n = adapter()
        n._geometry_scan_index = 1
        old = n.geometry.observation
        self.feed(n, 10_010_000_000)
        self.assertIs(n.geometry.observation, old)
        self.assertEqual(n.freshness.stamps['scan'], 10_010_000_000)
        n._geometry_scan_index = 1
        n.controller.state = FollowState.FOLLOWING
        n.pose_history.clear()
        self.feed(n, 10_020_000_000)
        self.assertEqual(n.geometry.reason, 'scan_odom_unsynchronized')
        self.assertEqual(n.controller.state, FollowState.ABORTED)

    def test_sync_history_shortage_and_early_start_not_aborted(self):
        n = self.warming()
        n.pose_history.clear()
        self.feed(n, 10_000_000_000)
        self.assertFalse(n.sync_gate.ready)
        self.assertEqual(n._sync_diagnostic['history_size'], 0)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            r = n._on_start(Trigger.Request(), Trigger.Response())
        self.assertTrue(r.success)
        self.assertEqual(r.message, 'armed_waiting_for_geometry')
        self.assertEqual(n.controller.state, FollowState.IDLE)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.assert_zero(n)

    def test_sync_five_distinct_scans_ready_and_start(self):
        n = self.warming()
        n.input_faults['scan_sync'] = 'scan_odom_unsynchronized'
        for i in range(5):
            self.feed(n, 10_000_000_000+i*10_000_000)
            self.assertEqual(n.sync_gate.ready, i == 4)
        self.assertNotIn('scan_sync', n.input_faults)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            r = n._on_start(Trigger.Request(), Trigger.Response())
        self.assertTrue(r.success)

    def test_sync_failure_resets_consecutive_count(self):
        n = self.warming()
        for i in range(3):
            self.feed(n, 10_000_000_000+i*10_000_000)
        self.assertEqual(n.sync_gate.consecutive, 3)
        n.pose_history.clear()
        self.feed(n, 10_030_000_000)
        self.assertEqual(n.sync_gate.consecutive, 0)
        n.pose_history.append((10_000_000_000, n.pose))
        for i in range(4, 9):
            self.feed(n, 10_000_000_000+i*10_000_000)
        self.assertTrue(n.sync_gate.ready)

    def test_duplicate_scans_and_timer_do_not_count(self):
        n = self.warming()
        self.feed(n, 10_000_000_000)
        for _ in range(8):
            self.feed(n, 10_000_000_000)
            with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
                n._control_tick()
        self.assertEqual(n.sync_gate.consecutive, 1)
        self.assertFalse(n.sync_gate.ready)

    def test_running_sync_failure_still_stops_and_latches(self):
        n = adapter()
        n.controller.state = FollowState.FOLLOWING
        n.geometry.start(n.pose, 10.)
        n.pose_history.clear()
        self.feed(n, 10_000_000_000)
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        self.assertEqual(n.geometry.reason, 'scan_odom_unsynchronized')
        self.assertEqual(n._sync_diagnostic['phase'], 'RUNNING')
        n.pose_history.append((10_000_000_000, n.pose))
        for i in range(1, 6):
            self.feed(n, 10_000_000_000+i*10_000_000)
        self.assertTrue(n.sync_gate.ready)
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        for call in n.cmd_pub.publish.call_args_list:
            self.assertEqual((call.args[0].linear.x, call.args[0].angular.z), (0., 0.))

    def test_sync_ready_does_not_clear_other_faults(self):
        n = self.warming()
        n.input_faults['link'] = 'link_header_age'
        n.input_faults['scan_sync'] = 'scan_odom_unsynchronized'
        for i in range(5):
            self.feed(n, 10_000_000_000+i*10_000_000)
        self.assertEqual(n.input_faults, {'link': 'link_header_age'})
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            r = n._on_start(Trigger.Request(), Trigger.Response())
        self.assertFalse(r.success)
        self.assertEqual(r.message, 'link_header_age')

    def test_sync_stale_ready_expires_and_parameters_validate(self):
        n = adapter()
        n._expire_sync(11.)
        self.assertFalse(n.sync_gate.ready)
        for invalid in (0, -1, 1.5, True):
            with self.assertRaises(ValueError):
                ScanOdomSyncGate(invalid)
        gate = ScanOdomSyncGate(2)
        gate.record(1, True, 0.)
        gate.record(1, True, 0.)
        self.assertFalse(gate.ready)
        gate.record(2, True, .1)
        self.assertTrue(gate.ready)

    def test_ready_idle_failure_revokes_gate_without_abort(self):
        n = adapter()
        n.pose_history.clear()
        self.feed(n, 10_000_000_000)
        self.assertFalse(n.sync_gate.ready)
        self.assertEqual(n.controller.state, FollowState.IDLE)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            r = n._on_start(Trigger.Request(), Trigger.Response())
        self.assertTrue(r.success)
        self.assertEqual(r.message, 'armed_waiting_for_geometry')

    def test_sync_failure_diagnostics_are_throttled(self):
        n = self.warming()
        logger = Mock()
        n.get_logger = lambda: logger
        n.pose_history = deque([(10_200_000_000, n.pose)])
        self.feed(n, 10_000_000_000)
        self.feed(n, 10_010_000_000)
        self.assertEqual(logger.warning.call_count, 1)
        self.assertAlmostEqual(n._sync_diagnostic['delta_ms'], 190.)
        self.assertEqual(n._sync_diagnostic['odom_history_oldest_stamp'], 10_200_000_000)
        self.assertEqual(n._sync_diagnostic['latest_odom_stamp'], 10_200_000_000)
        self.assertEqual(n._sync_diagnostic['consecutive_sync_ok'], 0)

    def test_startup_sync_fault_only_clears_at_required_count(self):
        n = self.warming()
        n.pose_history.clear()
        self.feed(n, 10_000_000_000)
        n.pose_history.append((10_000_000_000, n.pose))
        for i in range(1, 5):
            self.feed(n, 10_000_000_000+i*10_000_000)
            self.assertIn('scan_sync', n.input_faults)
        self.feed(n, 10_050_000_000)
        self.assertNotIn('scan_sync', n.input_faults)

    def test_mode481_configured_match_tolerance_and_boundary(self):
        from pathlib import Path
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] /
                                'config/vehicle_geometry_follow.yaml').read_text())
        tolerance = config['vehicle_lidar_follow_node']['ros__parameters']['geometry.pose_sync_tolerance']
        self.assertEqual(tolerance, .30)
        history = [(1789642653713639079, Pose(0, 0, 0))]
        self.assertIsNone(pose_at(history, 1789642653880568551, .08))
        self.assertIsNotNone(pose_at(history, 1789642653880568551, tolerance))
        for sign in (-1, 1):
            self.assertIsNotNone(pose_at(history, history[0][0]+sign*299_999_999, tolerance))
            self.assertIsNone(pose_at(history, history[0][0]+sign*300_000_001, tolerance))

    def test_mode481_over_300ms_revokes_ready_and_stops(self):
        for active in (False, True):
            n = adapter()
            n.cfg.pose_sync_tolerance = .30
            if active:
                n.controller.state = FollowState.FOLLOWING
                n.geometry.start(n.pose, 10.)
            n.pose_history = deque([(9_699_999_999, n.pose)])
            self.feed(n, 10_000_000_000)
            self.assertFalse(n.sync_gate.ready)
            self.assertEqual(n.sync_gate.consecutive, 0)
            self.assertEqual(n.input_faults['scan_sync'], 'scan_odom_unsynchronized')
            self.assertEqual(n.controller.state, FollowState.ABORTED if active else FollowState.IDLE)
            if active:
                self.assertEqual(n.geometry.reason, 'scan_odom_unsynchronized')
                n.cmd_pub.publish.assert_called()
            for call in n.cmd_pub.publish.call_args_list:
                msg = call.args[0]
                self.assertEqual((msg.linear.x, msg.linear.y, msg.linear.z,
                                  msg.angular.x, msg.angular.y, msg.angular.z), (0.,)*6)

    def test_pose_interpolation_yaw_wrap_and_sync(self):
        poses = [(1000000000, Pose(0, 0, math.radians(179))),
                 (1100000000, Pose(.1, 0, math.radians(-179)))]
        p = pose_at(poses, 1050000000, .08)
        self.assertAlmostEqual(p.x, .05)
        self.assertAlmostEqual(abs(p.yaw), math.pi)
        self.assertIsNone(pose_at(poses, 1400000000, .08))

    def test_stale_odom_stops_and_does_not_auto_resume(self):
        n = adapter()
        n.controller.state = FollowState.FOLLOWING
        n.geometry.start(n.pose, 10.)
        n.freshness.received['odom'] = 9.
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            n._control_tick()
            self.assertEqual(n.geometry.reason, 'odom_stale')
            self.assertEqual(n.controller.state, FollowState.ABORTED)
            n.freshness.touch('odom', 10.1)
            n._control_tick()
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        for call in n.cmd_pub.publish.call_args_list:
            msg = call.args[0]
            self.assertEqual((msg.linear.x, msg.angular.z), (0., 0.))

    def test_base_ultrasound_inhibit_and_allow_revocation(self):
        for field, value in [('motion_inhibited', True), ('communication_rearm_required', True),
                             ('ultrasonic_availability', 2), ('imu_availability', 3),
                             ('base_state_fresh', False), ('motion_inhibit_reasons', 8)]:
            n = adapter()
            setattr(n._base_link, field, value)
            self.assertFalse(n._base_accepts_motion(), field)
        n = adapter()
        n.controller.state = FollowState.FOLLOWING
        n._on_motion_allow(Bool(data=False))
        self.assertEqual(n.geometry.reason, 'motion_allow_revoked')
        self.assertEqual(n.controller.state, FollowState.ABORTED)

    def test_duplicate_header_does_not_renew(self):
        n = adapter()
        msg = Odometry()
        msg.header.stamp.sec = 10
        self.assertTrue(n._accept_header('odom', msg, 10., .2))
        self.assertFalse(n._accept_header('odom', msg, 10.1, .2))
        self.assertEqual(n.freshness.received['odom'], 10.)

    def test_wrong_fov_frame_and_nonfinite_odom_latch(self):
        for kind in ('scan', 'odom'):
            n = adapter()
            n.controller.state = FollowState.FOLLOWING
            if kind == 'scan':
                msg = LaserScan()
                msg.header.stamp.sec = 10
                msg.header.frame_id = 'wrong_frame'
                n._on_scan(msg)
            else:
                msg = Odometry()
                msg.header.stamp.sec = 10
                msg.pose.pose.position.x = float('nan')
                n._on_odom(msg)
            self.assertEqual(n.controller.state, FollowState.ABORTED)
            self.assertIn(kind, n.input_faults)

    def test_odom_jump_never_updates_lap(self):
        n = adapter()
        n.controller.state = FollowState.FOLLOWING
        msg = Odometry()
        msg.header.stamp.sec = 10
        msg.header.stamp.nanosec = 100000000
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.orientation.w = 1.
        msg.pose.pose.position.x = 2.
        n._on_odom(msg)
        self.assertEqual(n.geometry.reason, 'odom_jump_or_reset')
        self.assertEqual(n.controller.state, FollowState.ABORTED)
        n._sample_path.assert_not_called()

    def test_restart_clears_session_not_odometry(self):
        n = adapter()
        n.controller.state = FollowState.ABORTED
        n.controller.current_tag_id = 'bay_start'
        n.controller.start_xy = (123., 456.)
        n.controller.yaw_traveled_rad = 10.
        history = list(n.pose_history)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            response = n._on_start(Trigger.Request(), Trigger.Response())
        self.assertTrue(response.success)
        self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
        self.assertIsNone(n.controller.start_xy)
        self.assertEqual(n.controller.yaw_traveled_rad, 0.)
        self.assertEqual(list(n.pose_history), history)

    def test_wait_nfc_starts_geometry_only_after_tag(self):
        n = adapter()
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic', return_value=10.1):
            response = n._on_start(Trigger.Request(), Trigger.Response())
            self.assertTrue(response.success)
            self.assertEqual(n.geometry.state, 'ARMED_WAIT_GEOMETRY')
            self.make_fit(n, 10.1)
            n._control_tick()
            self.assertEqual(n.controller.state, FollowState.WAIT_NFC)
            self.assertEqual(n.geometry.state, 'IDLE')
            n._on_nfc(String(data='bay_start'))
            self.assertEqual(n.geometry.state, 'INITIAL_FIT')


if __name__ == '__main__':
    unittest.main()
