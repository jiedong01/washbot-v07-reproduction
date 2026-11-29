"""Synthetic scans and odom only. No ROS initialization or hardware commands."""
import math
import unittest
from unittest.mock import patch

import numpy as np

try:
    from washbot_decision.vehicle_geometry_follow import (
        GeometryConfig, GeometryController, Freshness, Pose, Scan, Fit,
        Observation, LocalScanGeometry, fit_local, observe, wrap,
    )
except ModuleNotFoundError:  # local authoring directory, no ROS installation
    from vehicle_geometry_follow import (
        GeometryConfig, GeometryController, Freshness, Pose, Scan, Fit,
        Observation, LocalScanGeometry, fit_local, observe, wrap,
    )


def synthetic_scan(d=.200, theta=0., endpoint=None, gap=None, stamp=1,
                   missing_after=False, noise=0., outliers=False):
    angles = np.linspace(-math.pi/2, math.pi/2, 721)
    rays = np.column_stack((-np.sin(angles), np.cos(angles)))
    normal = np.array([-math.sin(theta), math.cos(theta)])
    tangent = np.array([math.cos(theta), math.sin(theta)])
    denominator = rays@normal
    distances = np.divide(d, denominator, out=np.full(721, 20.), where=denominator > .001)
    points = rays*distances[:, None]
    u = points@tangent
    body = (distances > 0) & (distances < 10.)
    if endpoint is not None:
        body &= u <= endpoint
    if gap is not None:
        body &= (u < gap[0]) | (u > gap[1])
    ranges = np.where(body, distances, np.inf if missing_after else 4.)
    if noise:
        ranges[body] += np.random.default_rng(7).normal(0, noise, body.sum())
    if outliers:
        ranges[np.arange(100, 620, 29)] += .035
    return Scan(stamp, angles[0], angles[1]-angles[0], ranges, .02, 12.)


def simple_fit(d=.200, theta=0., endpoint=None):
    return Fit(d, theta, np.array([-math.sin(theta), math.cos(theta)]),
               np.array([[-.2, d], [0, d], [.2, d]]), .002, .95, .4,
               None if endpoint is None else np.array(endpoint, dtype=float))


class Harness:
    def __init__(self, cfg=None):
        self.c = GeometryController(cfg)
        self.time = 0.
        self.stamp = 0
        self.pose = Pose(0, 0, 0)

    def scan(self, fit=None, valid=True, collision=False, pose=None):
        self.stamp += 1
        self.c.update_scan(Observation(self.stamp, self.time, pose or self.pose,
                                      fit or simple_fit(), collision, valid))

    def tick(self, dt=.02, fit=None, new_scan=True, safety=''):
        self.time += dt
        if new_scan:
            self.scan(fit)
        v, w = self.c.step(self.pose, self.time, safety)
        self.pose = Pose(self.pose.x+v*math.cos(self.pose.yaw)*dt,
                         self.pose.y+v*math.sin(self.pose.yaw)*dt,
                         wrap(self.pose.yaw+w*dt), v, w)
        return v, w

    def following(self):
        self.scan()
        self.c.start(self.pose, self.time)
        for _ in range(30):
            self.tick()
        assert self.c.state == 'FOLLOW', self.c.state


class GeometryTests(unittest.TestCase):
    def test_direction_distance_tangent_and_outliers(self):
        for theta in (-.15, 0., .12):
            f = fit_local(synthetic_scan(theta=theta, noise=.001, outliers=True), GeometryConfig())
            self.assertIsNotNone(f)
            self.assertAlmostEqual(f.distance, .200, delta=.003)
            self.assertAlmostEqual(f.tangent, theta, delta=.015)
            self.assertGreater(f.ratio, .8)

    def test_terminal_ahead_and_missing_is_unknown(self):
        cfg = GeometryConfig()
        f = fit_local(synthetic_scan(endpoint=.25), cfg)
        self.assertIsNotNone(f.endpoint)
        self.assertAlmostEqual(f.endpoint[0], .25, delta=.01)
        self.assertIsNone(fit_local(synthetic_scan(endpoint=.25, missing_after=True), cfg).endpoint)

    def test_wheel_arch_and_continuing_wall_are_not_edges(self):
        cfg = GeometryConfig()
        self.assertIsNone(fit_local(synthetic_scan(), cfg).endpoint)
        self.assertIsNone(fit_local(synthetic_scan(gap=(.20, .34)), cfg).endpoint)

    def test_backward_endpoint_cannot_confirm(self):
        h = Harness()
        h.following()
        for _ in range(20):
            h.tick(fit=simple_fit(endpoint=[-.03, .200]))
        self.assertEqual(h.c.state, 'FOLLOW')

    def test_endpoint_observable_to_alignment(self):
        estimator = LocalScanGeometry(GeometryConfig())
        estimator.observe(synthetic_scan(endpoint=.25), Pose(0, 0, 0), 0., 'FOLLOW')
        estimator.observe(synthetic_scan(endpoint=.25, stamp=2), Pose(0, 0, 0), .1, 'EDGE_CANDIDATE')
        o = estimator.observe(synthetic_scan(endpoint=.012, stamp=3), Pose(.238, 0, 0), 1., 'EDGE_STOP')
        self.assertIsNotNone(o.fit.endpoint)
        self.assertAlmostEqual(o.fit.endpoint[0], .012, delta=.003)

    def test_empty_and_invalid_scan(self):
        s = synthetic_scan()
        s.ranges[:] = np.nan
        o = observe(s, Pose(0, 0, 0), 0., GeometryConfig())
        self.assertFalse(o.valid)
        self.assertIsNone(o.fit)

    def test_no_distance_correction_inside_band(self):
        for d in (.15, .16, .20, .23, .25):
            h = Harness()
            h.following()
            v, w = h.tick(fit=simple_fit(d))
            self.assertEqual(v, h.c.cfg.follow_speed)
            self.assertEqual(w, 0.)

    def test_follow_heading_cap(self):
        h = Harness()
        h.following()
        _, w = h.tick(fit=simple_fit(theta=.3))
        self.assertLessEqual(abs(w), math.radians(5)+1e-8)

    def test_initial_fit_requires_stop_and_new_scan(self):
        h = Harness()
        h.scan()
        h.c.start(h.pose, 0.)
        h.c.cfg.scan_timeout = 2.
        for _ in range(30):
            h.tick(new_scan=False)
        self.assertEqual(h.c.state, 'INITIAL_FIT')
        h.tick()
        self.assertEqual(h.c.state, 'FOLLOW')

    def test_first_follow_heading_is_also_limited(self):
        h = Harness()
        h.scan(simple_fit(theta=.3))
        h.c.start(h.pose, h.time)
        for _ in range(17):
            h.tick(fit=simple_fit(theta=.3))
        self.assertEqual(h.c.state, 'FOLLOW')
        _, w = h.tick(fit=simple_fit(theta=.3))
        self.assertLessEqual(abs(w), math.radians(5)+1e-8)
        self.assertEqual(h.c.reference, 0.)

    def test_adjust_formula_world_tangent_both_signs(self):
        for d in (.12, .30):
            h = Harness()
            h.pose = Pose(0, 0, .2)
            h.c._plan_adjust(simple_fit(d, .1), h.pose, h.pose, 0.)
            self.assertAlmostEqual(h.c.move_heading, .3+math.atan2(d-.200, .20))
            self.assertAlmostEqual(h.c.move_distance, math.hypot(.20, d-.200))
            self.assertAlmostEqual(h.c.face_heading, .3)

    def test_adjust_complete_simulation_frozen_plan(self):
        for initial in (.12, .30):
            h = Harness()
            h.following()
            h.tick(fit=simple_fit(initial))
            h.tick(fit=simple_fit(initial))  # two distinct scans, never two timer ticks
            self.assertEqual(h.c.state, 'ADJUST_STOP')
            visited = set()
            for _ in range(2500):
                visited.add(h.c.state)
                verifying = h.c.state in ('ADJUST_STOP_AFTER', 'FIT_VERIFY')
                h.tick(fit=simple_fit(.200 if verifying else initial,
                                     theta=.4 if h.c.state in ('TURN', 'MOVE', 'TURN_BACK') else 0))
                if h.c.state == 'FOLLOW':
                    break
            self.assertEqual(h.c.state, 'FOLLOW', h.c.reason)
            self.assertTrue({'FIT_BEFORE', 'TURN', 'MOVE', 'TURN_BACK', 'FIT_VERIFY'} <= visited)
            self.assertAlmostEqual(h.pose.y, initial-.200, delta=.01)
            self.assertAlmostEqual(h.pose.yaw, 0., delta=.02)

    def test_retry_limit_latches(self):
        h = Harness()
        h.c.attempts = 2
        h.c._fit_result(simple_fit(.3), h.pose, 0.)
        self.assertEqual(h.c.state, 'ABORTED')

    def test_duplicate_frame_never_confirms(self):
        h = Harness()
        h.following()
        h.tick(fit=simple_fit(endpoint=[.25, .200]))
        for _ in range(10):
            h.tick(new_scan=False)
        self.assertEqual(h.c.candidate_count, 1)
        self.assertEqual(h.c.state, 'EDGE_CANDIDATE')

    def test_world_edge_confirmation_then_alignment(self):
        h = Harness()
        h.following()
        world_x = h.pose.x+.08
        for _ in range(500):
            h.tick(fit=simple_fit(endpoint=[world_x-h.pose.x, .200]))
            if h.c.state == 'EDGE_STOP':
                break
        self.assertEqual(h.c.state, 'EDGE_STOP', h.c.reason)
        self.assertLessEqual(abs(world_x-h.pose.x), h.c.cfg.edge_alignment_tolerance)
        self.assertAlmostEqual(h.c.endpoint[0], world_x)

    def test_reappearance_cancels_candidate(self):
        h = Harness()
        h.following()
        h.tick(fit=simple_fit(endpoint=[.25, .200]))
        h.tick(fit=simple_fit())
        self.assertEqual(h.c.state, 'FOLLOW')
        self.assertEqual(h.c.candidate_count, 0)

    def test_unstable_world_endpoint_never_confirms(self):
        h = Harness()
        h.following()
        for i in range(50):
            h.tick(fit=simple_fit(endpoint=[.2 if i % 2 else .4, .200]))
        self.assertEqual(h.c.state, 'EDGE_CANDIDATE')
        self.assertEqual(h.c.candidate_count, 1)

    def test_dynamic_radius_from_endpoint_side_distance(self):
        for distance, radius in [(.15, .3015), (.20, .3515), (.25, .4015)]:
            h = Harness()
            h.c.endpoint = np.array([0., distance+h.c.cfg.lidar_y])
            self.assertEqual(h.c._arc_entry(h.pose, 0.), (0., 0.))
            self.assertEqual(h.c.state, 'CORNER_ARC')
            self.assertAlmostEqual(h.c.arc_radius, radius)
            self.assertAlmostEqual(h.c.arc_d_edge, distance)

    def test_all_dynamic_radii_curvature_and_yaw_wrap(self):
        for d in (.15, .20, .25):
            h = Harness()
            start = Pose(.4, -.2, 2.9)
            radius = d+h.c.cfg.lidar_y
            h.c.endpoint = start.world([0., radius])
            h.c._arc_entry(start, 0.)
            for angle in np.linspace(0., math.pi/2, 80):
                xy = start.world([radius*math.sin(angle), radius*(1-math.cos(angle))])
                h.pose = Pose(*xy, wrap(start.yaw+angle))
                h.time += .1
                h.scan(simple_fit(.9))
                v, w = h.c.step(h.pose, h.time)
                if v:
                    self.assertAlmostEqual(w, v/radius)
                if h.c.state == 'CORNER_ARC':
                    self.assertAlmostEqual(h.c.arc_radius, radius)
                else:
                    self.assertIsNone(h.c.arc_radius)
            self.assertEqual(h.c.state, 'NEW_FACE_FIT')
            self.assertEqual((v, w), (0., 0.))

    def test_arc_uses_fresh_stopped_endpoint_distance(self):
        h = Harness()
        h.c.endpoint = np.array([0., .3515])
        h.c.transition('EDGE_STOP', 0.)
        h.c.stop_since = 0.
        h.time = h.c.cfg.stop_dwell+.1
        h.scan(simple_fit(.185, endpoint=[0., .185]))
        self.assertEqual(h.c.step(h.pose, h.time), (0., 0.))
        self.assertEqual(h.c.state, 'CORNER_ARC')
        self.assertAlmostEqual(h.c.arc_radius, .3365)

    def test_elapsed_arc_time_cannot_complete_without_yaw(self):
        h = Harness()
        h.c.endpoint = np.array([0., .3515])
        h.c._arc_entry(h.pose, 0.)
        h.time = 30.
        h.scan()
        v, w = h.c.step(h.pose, h.time)
        self.assertEqual(h.c.state, 'CORNER_ARC')
        self.assertGreater(v, 0.)
        self.assertGreater(w, 0.)

    def test_aligned_edge_outside_band_stops_without_forward_adjust(self):
        for d in (.14, .26):
            h = Harness()
            h.c.endpoint = np.array([0., d+h.c.cfg.lidar_y])
            self.assertEqual(h.c._arc_entry(h.pose, 0.), (0., 0.))
            self.assertEqual(h.c.state, 'ABORTED')
            self.assertEqual(h.c.reason, 'edge_aligned_distance_out_of_band')

    def test_invalid_or_misaligned_endpoint_blocks_arc(self):
        for endpoint in (None, np.array([float('nan'), .3515]), np.array([.02, .3515])):
            h = Harness()
            h.c.endpoint = endpoint
            self.assertEqual(h.c._arc_entry(h.pose, 0.), (0., 0.))
            self.assertEqual(h.c.state, 'ABORTED')

    def test_arc_center_curvature_signed_completion(self):
        h = Harness()
        radius = .3515
        h.c.endpoint = np.array([0., radius])
        h.c._arc_entry(h.pose, 0.)
        for yaw in np.linspace(0., math.pi/2, 100):
            h.time += .1
            h.pose = Pose(radius*math.sin(yaw), radius*(1-math.cos(yaw)), yaw)
            h.scan(simple_fit(.7))  # fit changes cannot replan the arc
            v, w = h.c.step(h.pose, h.time)
            if v:
                self.assertAlmostEqual(w, v/radius)
        self.assertEqual(h.c.state, 'NEW_FACE_FIT')
        self.assertEqual((v, w), (0., 0.))
        for _ in range(25):
            h.tick()
        self.assertEqual(h.c.state, 'FOLLOW')

    def test_wrong_way_arc_and_timeout_are_faults(self):
        for yaw, elapsed, reason in [(-.05, .1, 'wrong_direction'), (0., 46., 'timeout')]:
            h = Harness()
            h.c.endpoint = np.array([0., .3515])
            h.c._arc_entry(h.pose, 0.)
            h.pose = Pose(0, 0, yaw)
            h.time = elapsed
            h.scan()
            self.assertEqual(h.c.step(h.pose, h.time), (0., 0.))
            self.assertEqual(h.c.state, 'ABORTED')
            self.assertIn(reason, h.c.reason)

    def test_safety_during_every_motion_and_stop_state(self):
        states = ['FOLLOW', 'EDGE_CANDIDATE', 'APPROACH_EDGE', 'CORNER_ARC',
                  'TURN', 'MOVE', 'TURN_BACK', *GeometryController.STOP_STATES]
        for state in states:
            for reason in ('odom_stale', 'link_stale', 'ultrasonic_fault', 'motion_not_allowed'):
                h = Harness()
                h.scan()
                h.c.state = state
                self.assertEqual(h.c.step(h.pose, .01, reason), (0., 0.))
                self.assertEqual(h.c.state, 'ABORTED')
                self.assertEqual(h.c.step(h.pose, .02), (0., 0.))

    def test_collision_and_stale_scan_during_adjust(self):
        for fault in ('collision', 'stale', 'invalid'):
            h = Harness()
            h.c.state = 'TURN'
            h.scan(collision=fault == 'collision', valid=fault != 'invalid')
            self.assertEqual(h.c.step(h.pose, 1. if fault == 'stale' else .01), (0., 0.))
            self.assertEqual(h.c.state, 'ABORTED')

    def test_freshness_duplicate_and_each_missing_channel(self):
        cfg = GeometryConfig()
        for missing in ('scan', 'odom', 'allow', 'link'):
            f = Freshness()
            for channel in ('scan', 'odom', 'allow', 'link'):
                if channel != missing:
                    f.touch(channel, 1., 100)
            self.assertEqual(f.stale(1.01, cfg), missing+'_stale')
        f = Freshness()
        self.assertTrue(f.touch('scan', 1., 100))
        self.assertFalse(f.touch('scan', 1.2, 100))
        self.assertFalse(f.touch('scan', 1.2, 99))
        self.assertEqual(f.received['scan'], 1.)

    def test_invalid_config_rejected(self):
        for values in ({'heading_limit': .2}, {'arc_speed': .2}, {'edge_frames': 1},
                       {'adjust_forward': 0}, {'base_radius': .15}, {'scan_timeout': float('nan')}):
            with self.assertRaises(ValueError):
                GeometryConfig(**values).validate()

    def test_heading_deadband_and_small_signed_steps(self):
        for degrees in (0, 3, -3, 5, -5, 7, -7, 15, -15):
            h = Harness()
            h.following()
            fit = simple_fit(theta=math.radians(degrees))
            v, w = h.tick(fit=fit)
            self.assertEqual(v, h.c.cfg.follow_speed)
            if abs(degrees) <= 5:
                self.assertEqual(w, 0.)
            else:
                self.assertGreater(w*degrees, 0.)
                self.assertLessEqual(abs(w), math.radians(2)+1e-8)

    def test_heading_target_does_not_ratchet_between_observations(self):
        h = Harness()
        h.following()
        fit = simple_fit(theta=math.radians(15))
        fit.heading_stamp = 1234
        h.tick(fit=fit)
        target = h.c.follow_target
        for _ in range(40):
            h.tick(fit=fit)
            self.assertEqual(h.c.follow_target, target)
        self.assertLessEqual(abs(h.c.follow_target-h.c.reference), math.radians(5))

    def test_two_windows_ordered_geometry_and_no_svd(self):
        with patch.object(np.linalg, 'svd', side_effect=AssertionError('SVD forbidden')):
            for degrees in (0, 3, 7, -7):
                fit = fit_local(synthetic_scan(theta=math.radians(degrees)), GeometryConfig())
                self.assertIsNotNone(fit)
                self.assertAlmostEqual(math.degrees(fit.tangent), degrees, delta=.2)

    def test_missing_window_disables_correction_then_expires(self):
        cfg = GeometryConfig()
        g = LocalScanGeometry(cfg)
        g.observe(synthetic_scan(stamp=1), Pose(0, 0, 0), 0., 'FOLLOW')
        o = g.observe(synthetic_scan(endpoint=.01, stamp=2), Pose(0, 0, 0), 2.01, 'FOLLOW')
        self.assertIsNotNone(o.fit)
        self.assertFalse(o.fit.heading_valid)
        h = Harness()
        h.following()
        _, w = h.tick(fit=o.fit)
        self.assertEqual(w, 0.)
        o = g.observe(synthetic_scan(endpoint=.01, stamp=3), Pose(0, 0, 0), 4.02, 'FOLLOW')
        self.assertIsNone(o.fit)
        self.assertIsNone(fit_local(synthetic_scan(endpoint=.01), cfg))

    def test_heading_period_is_two_seconds_and_duplicate_stamps_do_not_count(self):
        g = LocalScanGeometry(GeometryConfig())
        for i in range(60):
            scan = synthetic_scan(stamp=i+1)
            g.observe(scan, Pose(0, 0, 0), i*.1, 'FOLLOW')
            g.observe(scan, Pose(0, 0, 0), i*.1+.001, 'FOLLOW')
        self.assertEqual(g.heading_calculation_count, 3)

    def test_arc_suspends_heading_but_keeps_collision_and_fresh_new_face(self):
        g = LocalScanGeometry(GeometryConfig())
        g.observe(synthetic_scan(stamp=1), Pose(0, 0, 0), 0., 'FOLLOW')
        for i in range(1, 50):
            s = synthetic_scan(stamp=i+1)
            if i == 49:
                s.ranges[360] = .05
            o = g.observe(s, Pose(0, 0, i*.01), i*.1, 'CORNER_ARC')
            self.assertIsNone(o.fit)
        self.assertEqual(g.heading_calculation_count, 1)
        self.assertTrue(o.collision)
        o = g.observe(synthetic_scan(theta=.1, stamp=100), Pose(0, 0, math.pi/2), 5., 'NEW_FACE_FIT')
        self.assertTrue(o.fit.heading_valid)
        self.assertAlmostEqual(o.fit.tangent, .1, delta=.003)
        self.assertEqual(g.heading_calculation_count, 2)

    def test_cached_heading_is_compensated_by_odom_yaw(self):
        g = LocalScanGeometry(GeometryConfig())
        g.observe(synthetic_scan(theta=.1, stamp=1), Pose(0, 0, 0), 0., 'FOLLOW')
        o = g.observe(synthetic_scan(theta=.08, stamp=2), Pose(0, 0, .02), .5, 'FOLLOW')
        self.assertAlmostEqual(o.fit.tangent, .08, delta=.003)
        self.assertEqual(g.heading_calculation_count, 1)


if __name__ == '__main__':
    unittest.main()
