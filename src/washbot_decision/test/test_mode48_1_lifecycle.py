"""Lifecycle, priority and failed-completion regressions. No hardware access."""
import math
import unittest
import numpy as np
try:
    from washbot_decision.vehicle_geometry_follow import line_heading, estimate_heading, GeometryConfig, LocalScanGeometry, Pose, Observation
    from washbot_decision.mode48_1_monitor import AbortConfirmation, render_status
except ModuleNotFoundError:
    from vehicle_geometry_follow import line_heading, estimate_heading, GeometryConfig, LocalScanGeometry, Pose, Observation
    from mode48_1_monitor import AbortConfirmation, render_status
from test_vehicle_geometry_follow import Harness, simple_fit, synthetic_scan


class LifecycleTests(unittest.TestCase):
    def test_heading_half_turn_ambiguity_and_deadband(self):
        for degrees,expected in [(2,2),(-178,2),(178,-2),(187,7),(-187,-7)]:
            self.assertAlmostEqual(math.degrees(line_heading(math.radians(degrees))),expected)
            h=Harness();h.following();h.scan(simple_fit(theta=math.radians(degrees)))
            v,w=h.c.step(h.pose,h.time)
            if abs(expected)<=5:self.assertEqual(w,0.)
            else:self.assertEqual(math.copysign(1,w),math.copysign(1,expected))

    def test_independent_validity_with_missing_front_window(self):
        g=LocalScanGeometry(GeometryConfig())
        o=g.observe(synthetic_scan(endpoint=-.04),Pose(0,0,0),0.,'INITIAL_FIT')
        self.assertTrue(o.lateral_valid);self.assertFalse(o.heading_valid);self.assertFalse(o.edge_valid)
        self.assertAlmostEqual(o.distance,.200,delta=.002)

    def test_debounce_resets_at_all_state_boundaries(self):
        h=Harness();h.following()
        for state in ('ARMED_WAIT_GEOMETRY','EDGE_CANDIDATE','FOLLOW','ADJUST_STOP','FIT_VERIFY','NEW_FACE_FIT','ABORTED','COMPLETED'):
            h.c.distance_outside_count=1;h.c.distance_last_stamp=1
            h.c.transition(state,h.time)
            self.assertEqual(h.c.distance_outside_count,0)
            self.assertEqual(h.c.distance_last_stamp,h.c.last_scan)
        h.c.distance_outside_count=1;h.c.start(h.pose,h.time)
        self.assertEqual(h.c.distance_outside_count,0)

    def test_transition_does_not_recount_old_scan(self):
        h=Harness();h.following();h.scan(simple_fit(.26));h.c._distance_outside(h.c.observation)
        self.assertEqual(h.c.distance_outside_count,1)
        h.c.transition('EDGE_CANDIDATE',h.time)
        self.assertFalse(h.c._distance_outside(h.c.observation))
        self.assertEqual(h.c.distance_outside_count,0)
        h.scan(simple_fit(.26));self.assertFalse(h.c._distance_outside(h.c.observation))
        h.scan(simple_fit(.26));self.assertTrue(h.c._distance_outside(h.c.observation))

    def test_distance_safety_suppresses_only_worsening_heading(self):
        for d,error,suppressed in [(.151,10,True),(.249,-10,True),(.151,-10,False),(.249,10,False),(.200,10,False)]:
            h=Harness();h.following();h.scan(simple_fit(d,math.radians(error)))
            v,w=h.c.step(h.pose,h.time)
            self.assertGreater(v,0.)
            self.assertEqual(w==0.,suppressed)

    def test_dedicated_frozen_cache_survives_ordinary_heading_expiry(self):
        g=LocalScanGeometry(GeometryConfig());h=Harness();h.following();p=h.pose
        g.observe(synthetic_scan(stamp=100),p,0.,'FOLLOW',controller=h.c)
        g.observe(synthetic_scan(endpoint=.25,stamp=101),p,2.,'FOLLOW',controller=h.c)
        frozen=g.frozen_edge_heading;self.assertIsNotNone(frozen)
        g.clear_heading()
        o=g.observe(synthetic_scan(endpoint=.25,stamp=102),p,8.,h.c.state,controller=h.c)
        self.assertTrue(o.heading_valid);self.assertTrue(o.fit.heading_frozen)
        self.assertEqual(g.frozen_edge_heading,frozen);self.assertEqual(g.heading_calculation_count,1)
        g.observe(synthetic_scan(stamp=103),p,8.1,h.c.state,controller=h.c)
        self.assertIsNone(g.frozen_edge_heading);self.assertIsNone(g.heading_world)
        self.assertEqual(h.c.state,'FOLLOW')
        o=g.observe(synthetic_scan(stamp=104),p,9.,h.c.state,controller=h.c)
        self.assertTrue(o.reacquire_pending);self.assertFalse(o.heading_valid);self.assertTrue(o.lateral_valid)
        g.observe(synthetic_scan(stamp=105),p,10.2,h.c.state,controller=h.c)
        self.assertEqual(g.heading_calculation_count,2)

    def test_edge_freezes_last_good_heading_after_one_invalid_attempt(self):
        g=LocalScanGeometry(GeometryConfig());h=Harness();h.following()
        g.observe(synthetic_scan(stamp=100),h.pose,0.,'FOLLOW',controller=h.c)
        g.last_heading_valid=False;g.last_attempt=2.  # a failed attempt must not replace the last good direction
        o=g.observe(synthetic_scan(endpoint=.25,stamp=101),h.pose,2.1,'FOLLOW',controller=h.c)
        self.assertEqual(h.c.state,'EDGE_CANDIDATE');self.assertTrue(o.heading_valid)
        self.assertEqual(g.frozen_edge_stamp,100);self.assertEqual(g.heading_calculation_count,1)

    def test_adjust_destroys_old_edge_world_context(self):
        h=Harness();h.following();g=LocalScanGeometry(h.c.cfg);h.c.perception=g
        h.c.endpoint=np.array([.4,.3515]);h.c.candidate=h.c.endpoint.copy();h.c.edge_heading=0.
        g.frozen_edge_heading=.2;h.c._adjust_before_edge(h.pose,h.time)
        self.assertEqual(h.c.state,'ADJUST_STOP');self.assertIsNone(h.c.endpoint);self.assertIsNone(h.c.candidate)
        self.assertFalse(hasattr(h.c,'edge_heading'));self.assertIsNone(g.frozen_edge_heading)
        self.assertIsNotNone(h.c.adjust_edge_endpoint)  # clearance guard only, never an arc center
        h.c._enter_follow(simple_fit(),h.pose,h.time)
        self.assertIsNone(h.c.adjust_edge_endpoint)

    def complete_arc(self,h,stop_ros=None):
        start=h.pose;r=.3515;h.c.endpoint=start.world([0.,r]);h.c._arc_entry(start,h.time)
        for a in np.linspace(0,math.pi/2,40):
            xy=start.world([r*math.sin(a),r*(1-math.cos(a))]);h.pose=Pose(*xy,start.yaw+a)
            h.time+=.1;h.scan();h.c.step(h.pose,h.time,ros_stamp_ns=stop_ros)

    def test_new_face_clears_cache_and_rejects_acquired_before_stop(self):
        h=Harness();h.following();g=LocalScanGeometry(h.c.cfg);h.c.perception=g
        g.heading_world=.3;g.heading_stamp=20;g.heading_time=0.;g.frozen_edge_heading=.3
        self.complete_arc(h,stop_ros=10_000)
        self.assertTrue(h.c.pending_corner);self.assertEqual(h.c.confirmed_corner_count,0)
        self.assertIsNone(h.c.observation);self.assertIsNone(h.c.endpoint)
        self.assertIsNone(g.heading_world);self.assertIsNone(g.frozen_edge_heading);self.assertEqual(g.heading_stamp,0)
        for stamp in (9999,10000):
            o=g.observe(synthetic_scan(stamp=stamp),h.pose,h.time+.1,'NEW_FACE_FIT',controller=h.c)
            self.assertFalse(o.lateral_valid);self.assertFalse(o.heading_valid);self.assertFalse(h.c.update_scan(o))
        self.assertEqual(g.heading_calculation_count,0)
        o=g.observe(synthetic_scan(stamp=10001),h.pose,h.time+.2,'NEW_FACE_FIT',controller=h.c)
        self.assertTrue(o.heading_valid);self.assertTrue(h.c.update_scan(o))

    def test_corner_not_committed_until_new_face_success(self):
        h=Harness();h.following();self.complete_arc(h)
        self.assertEqual(h.c.confirmed_corner_count,0);self.assertEqual(h.c.lap_corner_yaw_total,0.)
        self.assertAlmostEqual(h.c.arc_yaw_this_corner,math.pi/2)
        for _ in range(20):h.tick()
        self.assertEqual(h.c.confirmed_corner_count,1);self.assertAlmostEqual(h.c.lap_corner_yaw_total,math.pi/2)
        self.assertEqual(h.c.arc_yaw_this_corner,0.)
        for _ in range(20):h.tick()
        self.assertEqual(h.c.confirmed_corner_count,1)

    def test_failed_partial_arc_or_failed_new_face_discards_pending_yaw(self):
        for failure in ('arc','new_face'):
            h=Harness();h.following()
            if failure=='new_face':self.complete_arc(h)
            else:
                h.c.endpoint=np.array([0.,.3515]);h.c._arc_entry(h.pose,h.time)
                h.c.arc_yaw_this_corner=math.radians(40);h.c.arc_progress=math.radians(40)
            h.c.abort('test_failure')
            self.assertEqual(h.c.confirmed_corner_count,0);self.assertEqual(h.c.lap_corner_yaw_total,0.)
            self.assertEqual(h.c.arc_yaw_this_corner,0.);self.assertFalse(h.c.pending_corner)

    def test_abort_cache_cannot_reappear_on_later_scans(self):
        h=Harness();h.following();g=LocalScanGeometry(h.c.cfg)
        g.observe(synthetic_scan(stamp=100),h.pose,0.,'FOLLOW',controller=h.c)
        h.c.abort('operator_abort');count=g.heading_calculation_count
        o=g.observe(synthetic_scan(stamp=101),h.pose,1.,'ABORTED',controller=h.c)
        self.assertIsNone(g.heading_world);self.assertIsNone(g.frozen_edge_heading)
        self.assertFalse(o.heading_valid);self.assertTrue(o.lateral_valid)
        self.assertEqual(g.heading_calculation_count,count)

    def test_new_face_timeout_never_commits_finished_arc(self):
        h=Harness();h.following();self.complete_arc(h)
        h.c.step(h.pose,h.time+h.c.cfg.fit_timeout+.1)
        self.assertEqual(h.c.state,'ABORTED');self.assertEqual(h.c.reason,'new_face_scan_timeout')
        self.assertEqual(h.c.confirmed_corner_count,0);self.assertEqual(h.c.lap_corner_yaw_total,0.)
        self.assertEqual(h.c.arc_yaw_this_corner,0.)

    def test_lap_start_is_first_follow_not_start(self):
        h=Harness();h.c.start(Pose(9,9,0),0.)
        self.assertIsNone(h.c.lap_start_pose);self.assertIsNone(h.c.start_xy)
        h.c._enter_follow(simple_fit(),Pose(1,2,.1),1.)
        np.testing.assert_allclose(h.c.start_xy,[1,2]);self.assertEqual(h.c.lap_generation,1)
        h.c._enter_follow(simple_fit(),Pose(3,4,.2),2.)
        np.testing.assert_allclose(h.c.start_xy,[1,2]);self.assertEqual(h.c.lap_generation,1)

    def test_accepted_start_clears_old_task_without_recording_new_start_pose(self):
        h=Harness();h.following();g=LocalScanGeometry(h.c.cfg);h.c.perception=g
        g.heading_world=g.frozen_edge_heading=.2
        h.c.confirmed_corner_count=3;h.c.signed_corner_yaw=4.;h.c.pending_corner=True
        h.c.transition('ARMED_WAIT_GEOMETRY',h.time)
        self.assertIsNone(h.c.start_xy);self.assertIsNone(h.c.lap_start_pose)
        self.assertEqual(h.c.confirmed_corner_count,0);self.assertEqual(h.c.signed_corner_yaw,0.)
        self.assertIsNone(g.heading_world);self.assertIsNone(g.frozen_edge_heading)
        self.assertIsNone(h.c.observation);self.assertFalse(h.c.pending_corner)
        h.c._enter_follow(simple_fit(),Pose(3,4,.2),2.)
        np.testing.assert_allclose(h.c.start_xy,[3,4]);self.assertEqual(h.c.lap_generation,2)

    def test_radius_uses_fresh_confirmed_endpoint_not_lateral_cache(self):
        h=Harness();h.c.endpoint=np.array([0.,.3515]);h.c.transition('EDGE_STOP',0.);h.c.stop_since=0.
        h.time=h.c.cfg.stop_dwell+.1;h.scan(simple_fit(.200,endpoint=[0.,.185]))
        h.c.observation.distance=.249
        h.c.step(h.pose,h.time)
        self.assertEqual(h.c.state,'CORNER_ARC');self.assertAlmostEqual(h.c.arc_radius,.3365)

    def test_center_noise_worst_case_without_changing_baseline(self):
        cfg=GeometryConfig()
        for noise in (.002,.005,.010):
            angles=[]
            for back in (-noise,0.,noise):
                for front in (-noise,0.,noise):
                    q=np.array([[-.051,.200+back],[-.05,.200+back],[-.049,.200+back],
                                [.049,.200+front],[.05,.200+front],[.051,.200+front]])
                    angles.append(abs(estimate_heading(q,cfg)))
            self.assertAlmostEqual(max(angles),math.atan2(2*noise,.1))
        self.assertEqual(cfg.heading_window_center,.05)

    def test_display_respects_validity_even_with_cached_numeric_value(self):
        d=dict(state='FOLLOW',lateral_m=.200,heading_error_deg=2.,lateral_valid=False,heading_valid=False)
        line=render_status(d);self.assertIn('侧距：--',line);self.assertIn('朝向：--',line)
        d['lateral_valid']=True;self.assertIn('.200m',render_status(d));self.assertIn('朝向：--',render_status(d))

    def test_abort_requires_success_new_state_and_subsequent_zero_commands(self):
        t=AbortConfirmation(100)
        t.status(dict(profile='mode48_1_geometry',state='ABORTED',status_stamp_ns=99),0.)
        for i in range(4):t.command((0.,)*6,.01*i)
        t.service_success=True;self.assertFalse(t.confirmed(.1))
        t.status(dict(profile='mode48_1_geometry',state='ABORTED',status_stamp_ns=101),.2)
        t.command((1.,0,0,0,0,0),.21);self.assertFalse(t.confirmed(.22))
        for i in range(3):t.command((0.,)*6,.23+i*.02)
        self.assertTrue(t.confirmed(.28));self.assertFalse(t.confirmed(2.))
        t.service_success=False;self.assertFalse(t.confirmed(.28))


if __name__=='__main__':unittest.main()
