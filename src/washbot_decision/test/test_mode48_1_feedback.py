"""Pure Mode48.1 regression tests: no DDS, hardware, or motion output."""
import math
import unittest
from unittest.mock import patch
import numpy as np
try:
    from washbot_decision.vehicle_geometry_follow import GeometryConfig, LocalScanGeometry, Pose, wrap, fit_local, scan_points, _continuous_groups
    from washbot_decision.mode48_1_monitor import render_status
except ModuleNotFoundError:
    from vehicle_geometry_follow import GeometryConfig, LocalScanGeometry, Pose, wrap, fit_local, scan_points, _continuous_groups
    from mode48_1_monitor import render_status
from test_vehicle_geometry_follow import Harness, simple_fit, synthetic_scan


class FeedbackTests(unittest.TestCase):
    def test_relative_corrections_can_follow_curvature_past_entry_five_degrees(self):
        h = Harness();h.following()
        for k in range(1, 8):
            h.time += .1
            f = simple_fit(theta=math.radians(12));f.heading_stamp = k
            h.scan(f, pose=h.pose)
            v,w = h.c.step(h.pose,h.time)
            self.assertGreater(w,0)
            self.assertAlmostEqual(wrap(h.c.follow_target-h.pose.yaw),math.radians(2))
            h.pose = Pose(h.pose.x,h.pose.y,h.c.follow_target)
        self.assertGreater(h.pose.yaw,math.radians(10))

    def test_distance_updates_every_scan_while_heading_is_cached(self):
        g = LocalScanGeometry(GeometryConfig());observed=[]
        for k,d in enumerate(np.linspace(.16,.19,20)):
            o=g.observe(synthetic_scan(d=d,stamp=k+1),Pose(0,0,0),k*.1,'FOLLOW')
            observed.append(o.distance)
            self.assertAlmostEqual(o.distance,d,delta=.002)
        self.assertEqual(g.heading_calculation_count,1)
        self.assertGreater(len(set(observed)),15)

    def test_invalid_heading_does_not_stop_lightweight_distance_measurement(self):
        g=LocalScanGeometry(GeometryConfig())
        s=synthetic_scan(endpoint=-.04,stamp=1)
        o=g.observe(s,Pose(0,0,0),0.,'FOLLOW')
        self.assertIsNone(o.fit)
        self.assertAlmostEqual(o.distance,.200,delta=.002)

    def test_margin_two_distinct_scans_and_reset(self):
        h=Harness();h.following()
        for d in [.249,.251,.249,.254,.256,.249,.256]:
            h.tick(fit=simple_fit(d));self.assertEqual(h.c.state,'FOLLOW')
        for _ in range(4):
            h.tick(new_scan=False);self.assertEqual(h.c.state,'FOLLOW')
        h.tick(fit=simple_fit(.256));self.assertEqual(h.c.state,'ADJUST_STOP')

    def test_both_sides_need_two_outliers(self):
        for d in (.144,.256):
            h=Harness();h.following();h.tick(fit=simple_fit(d))
            self.assertEqual(h.c.state,'FOLLOW')
            h.tick(fit=simple_fit(d));self.assertEqual(h.c.state,'ADJUST_STOP')

    def test_edge_adjusts_before_alignment_and_clears_confirmation(self):
        h=Harness();h.c.state='EDGE_CONFIRMED';h.c.edge_heading=0.
        h.c.endpoint=np.array([.35,.3515]);h.c.candidate=h.c.endpoint.copy()
        h.scan(simple_fit(.26));h.c.step(h.pose,h.time)
        self.assertEqual(h.c.state,'ADJUST_STOP');self.assertIsNone(h.c.endpoint)
        self.assertIsNotNone(h.c.adjust_edge_endpoint)

    def test_edge_insufficient_forward_room_stops(self):
        for state,x in [('EDGE_CONFIRMED',.1),('APPROACH_EDGE',.1)]:
            h=Harness();h.c.state=state;h.c.edge_heading=0.;h.c.endpoint=np.array([x,.3515])
            h.c.since=0.;h.scan(simple_fit(.26,endpoint=[x,.200]));h.c.step(h.pose,h.time)
            self.assertEqual(h.c.state,'ABORTED');self.assertEqual(h.c.reason,'edge_adjust_insufficient_clearance')

    def test_fit_before_cannot_plan_forward_past_known_edge(self):
        h=Harness();h.c.adjust_edge_endpoint=np.array([.1,.3515])
        h.c._plan_adjust(simple_fit(.26),h.pose,h.pose,0.)
        self.assertEqual(h.c.reason,'edge_adjust_insufficient_clearance')

    def test_edge_freezes_heading_arc_skips_and_new_face_rebuilds(self):
        g=LocalScanGeometry(GeometryConfig());p=Pose(0,0,0)
        g.observe(synthetic_scan(stamp=1),p,0.,'FOLLOW')
        for k,state in enumerate(('EDGE_CANDIDATE','EDGE_CONFIRMED','APPROACH_EDGE','EDGE_STOP'),2):
            o=g.observe(synthetic_scan(theta=.02,stamp=k),p,k*2.,state)
            self.assertEqual(g.heading_calculation_count,1)
            self.assertAlmostEqual(o.fit.tangent,0.,delta=.003)
        g.observe(synthetic_scan(theta=.2,stamp=6),p,12.,'CORNER_ARC')
        self.assertEqual(g.heading_calculation_count,1)
        o=g.observe(synthetic_scan(theta=.12,stamp=7),p,13.,'NEW_FACE_FIT')
        self.assertEqual(g.heading_calculation_count,2)
        self.assertAlmostEqual(o.fit.tangent,.12,delta=.005)

    def test_edge_cancel_restarts_two_second_period(self):
        g=LocalScanGeometry(GeometryConfig());p=Pose(0,0,0)
        g.observe(synthetic_scan(stamp=1),p,0.,'FOLLOW')
        g.observe(synthetic_scan(stamp=2),p,.1,'EDGE_CANDIDATE')
        g.observe(synthetic_scan(theta=.1,stamp=3),p,.2,'FOLLOW')
        self.assertEqual(g.heading_calculation_count,1)
        g.observe(synthetic_scan(theta=.1,stamp=4),p,2.21,'FOLLOW')
        self.assertEqual(g.heading_calculation_count,2)

    def test_same_frame_edge_beats_due_heading_and_freezes_previous_good_value(self):
        g=LocalScanGeometry(GeometryConfig());h=Harness();h.following();p=h.pose
        g.observe(synthetic_scan(stamp=100),p,0.,'FOLLOW',controller=h.c)
        original_heading=g.heading_world
        # Heading would be due on precisely this frame. Detect EDGE before calling it.
        module=LocalScanGeometry.__module__
        with patch(module+'.estimate_heading',side_effect=AssertionError('EDGE must win')):
            o=g.observe(synthetic_scan(endpoint=.25,stamp=101),p,2.,'FOLLOW',controller=h.c)
            self.assertEqual(h.c.state,'EDGE_CANDIDATE')
            self.assertTrue(o.fit.heading_frozen)
            for k in range(102,108):
                g.observe(synthetic_scan(endpoint=.25,stamp=k),p,2.+(k-101)*.1,h.c.state,controller=h.c)
        self.assertEqual(g.heading_calculation_count,1)
        self.assertEqual(g.heading_world,original_heading)
        count=h.c.candidate_count
        g.observe(synthetic_scan(endpoint=.25,stamp=107),p,2.8,h.c.state,controller=h.c)
        self.assertEqual(h.c.candidate_count,count)
        g.observe(synthetic_scan(stamp=108),p,3.,h.c.state,controller=h.c)
        self.assertEqual(h.c.state,'FOLLOW');self.assertEqual(g.heading_calculation_count,1)
        g.observe(synthetic_scan(theta=.1,stamp=109),p,4.9,h.c.state,controller=h.c)
        self.assertEqual(g.heading_calculation_count,1)
        g.observe(synthetic_scan(theta=.1,stamp=110),p,5.01,h.c.state,controller=h.c)
        self.assertEqual(g.heading_calculation_count,2)

    def test_edge_does_not_use_heading_fit_endpoint(self):
        module=LocalScanGeometry.__module__;g=LocalScanGeometry(GeometryConfig());p=Pose(0,0,0)
        g.observe(synthetic_scan(stamp=1),p,0.,'FOLLOW')
        fake=simple_fit(endpoint=[.2,.200])
        with patch(module+'.fit_local',return_value=fake):
            o=g.observe(synthetic_scan(stamp=2),p,.1,'FOLLOW')
        self.assertIsNone(o.fit.endpoint)  # raw continuing wall defeats heading-array fake edge

    def test_continuous_tilted_surface_does_not_become_false_edge_before_heading_refresh(self):
        g=LocalScanGeometry(GeometryConfig());h=Harness();h.following();p=h.pose
        g.observe(synthetic_scan(stamp=100),p,0.,'FOLLOW',controller=h.c)
        g.observe(synthetic_scan(theta=.1,stamp=101),p,2.,'FOLLOW',controller=h.c)
        self.assertEqual(h.c.state,'FOLLOW');self.assertEqual(g.heading_calculation_count,2)

    def test_windows_at_360_ray_resolution_in_working_band(self):
        for d in (.15,.20,.25):
            for theta in (0.,math.radians(7),math.radians(-7)):
                s=synthetic_scan(d=d,theta=theta);s.ranges=s.ranges[::2];s.increment*=2
                g=LocalScanGeometry(GeometryConfig());o=g.observe(s,Pose(0,0,0),0.,'INITIAL_FIT')
                self.assertGreaterEqual(g.back_count,3);self.assertGreaterEqual(g.front_count,3)
                self.assertIsNotNone(o.fit)

    def test_four_real_arcs_signed_yaw_and_return_complete(self):
        h=Harness();h.following()
        for corner in range(4):
            start=h.pose;r=.3515
            h.c.endpoint=start.world([0.,r]);h.c._arc_entry(start,h.time)
            for a in np.linspace(0,math.pi/2,60):
                xy=start.world([r*math.sin(a),r*(1-math.cos(a))])
                h.pose=Pose(*xy,wrap(start.yaw+a));h.time+=.1;h.scan()
                h.c.step(h.pose,h.time)
            self.assertEqual(h.c.confirmed_corner_count,corner)
            self.assertEqual(h.c.state,'NEW_FACE_FIT')
            for _ in range(20):h.tick()
            self.assertEqual(h.c.confirmed_corner_count,corner+1)
        h.time+=.01;h.scan();h.c.step(h.pose,h.time)
        self.assertEqual(h.c.state,'COMPLETED')
        self.assertAlmostEqual(h.c.signed_corner_yaw,2*math.pi)

    def test_completion_requires_all_three_conditions(self):
        h=Harness();h.c.start_xy=np.array([0.,0.])
        for count,yaw,x in [(3,2*math.pi,0),(4,math.pi,0),(4,2*math.pi,1),(4,-2*math.pi,0)]:
            h.c.confirmed_corner_count=count;h.c.signed_corner_yaw=yaw
            self.assertFalse(h.c._lap_complete(Pose(x,0,0)))

    def test_noncorner_turns_never_count(self):
        h=Harness();h.c.start(h.pose,0.)
        for state in ('TURN','TURN_BACK'):
            from washbot_decision.vehicle_geometry_follow import AdjustPlan
            h.c.state=state;h.c.move_heading=h.c.face_heading=1.
            h.c.adjust_plan_generation += 1
            h.c.adjust_plan=AdjustPlan(h.c.adjust_plan_generation,1.,1.,.2,1,h.pose,0.,0.,'SURFACE')
            for yaw in np.linspace(-3,3,60):
                h.pose=Pose(0,0,float(yaw));h.time+=.01;h.scan();h.c.step(h.pose,h.time)
        self.assertEqual(h.c.confirmed_corner_count,0)
        self.assertEqual(h.c.signed_corner_yaw,0.)

    def test_beam_indices_split_missing_returns(self):
        points=np.column_stack((np.arange(10)*.001,np.full(10,.200)))
        indices=np.r_[np.arange(5),np.arange(10,15)]
        groups=_continuous_groups(points,indices,.06)
        self.assertEqual([len(x) for x in groups],[5,5])
        indices=np.r_[np.arange(5),np.arange(6,11)]
        self.assertEqual([len(x) for x in _continuous_groups(points,indices,.06)],[5,5])

    def test_missing_ray_in_true_clearance_cannot_confirm_endpoint(self):
        cfg=GeometryConfig();s=synthetic_scan(endpoint=.25)
        f=fit_local(s,cfg);self.assertIsNotNone(f.endpoint)
        target=np.array([.30,.200]);angle=math.atan2(target[1],target[0])-cfg.lidar_yaw
        i=int(round((angle-s.angle_min)/s.increment));s.ranges[i]=math.inf
        f=fit_local(s,cfg);self.assertIsNotNone(f);self.assertIsNone(f.endpoint)

    def test_monitor_fields_invalid_frozen_arc_adjust_and_stale(self):
        d=dict(state='FOLLOW',lateral_m=.176,heading_error_deg=2.3,corner_count=1,lateral_valid=True,heading_valid=True,edge_valid=True)
        line=render_status(d);self.assertIn('0.176m',line);self.assertIn('+2.3°',line);self.assertIn('1/4',line)
        self.assertIn('朝向：--',render_status({**d,'heading_valid':False}))
        self.assertIn('冻结',render_status({**d,'state':'EDGE_CANDIDATE','heading_frozen':True}))
        self.assertIn('43.0/90°',render_status({**d,'state':'CORNER_ARC','arc_yaw_deg':43}))
        self.assertIn('DISTANCE_ADJUST/TURN',render_status({**d,'state':'TURN'}))
        self.assertIn('侧距：--',render_status(d,False))


if __name__=='__main__':unittest.main()
