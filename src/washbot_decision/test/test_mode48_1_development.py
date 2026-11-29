"""Development geometry regression; pure controllers, no ROS publishers."""
import math
import unittest
import numpy as np
try:
    from washbot_decision.vehicle_geometry_follow import GeometryConfig, GeometryController, LocalScanGeometry, Pose, Observation
    from washbot_decision.mode48_1_monitor import render_status
except ModuleNotFoundError:
    from vehicle_geometry_follow import GeometryConfig, GeometryController, LocalScanGeometry, Pose, Observation
    from mode48_1_monitor import render_status
from test_vehicle_geometry_follow import Harness, simple_fit, synthetic_scan

class DevelopmentTests(unittest.TestCase):
    def harness(self):
        h=Harness(GeometryConfig(development_mode=True));h.following();return h

    def test_heading_missing_or_expired_keeps_straight_follow(self):
        for kind in ('missing','invalid','expired'):
            h=self.harness();h.time+=.1;h.stamp+=1
            f=None if kind=='missing' else simple_fit(theta=.15)
            if f:
                f.heading_valid=kind!='invalid';f.heading_age=5. if kind=='expired' else 0.
            h.c.update_scan(Observation(h.stamp,h.time,h.pose,f,False,True,.200))
            self.assertEqual(h.c.step(h.pose,h.time),(.025,0.))
            self.assertEqual(h.c.warning,'heading_invalid')

    def test_new_face_lateral_only_commits_once_and_follows(self):
        h=self.harness();h.c.pending_corner=True;h.c.arc_yaw_this_corner=math.pi/2
        h.pose=Pose(h.pose.x,h.pose.y,h.pose.yaw)
        h.c.corner_stop_scan_stamp=h.stamp;h.c.corner_stop_time=h.time
        h.c.transition('NEW_FACE_FIT',h.time)
        for _ in range(8):
            h.time+=.1;h.stamp+=1
            h.c.update_scan(Observation(h.stamp,h.time,h.pose,None,False,True,.200,segment_span=.10))
            h.c.step(h.pose,h.time)
        self.assertEqual(h.c.state,'FOLLOW');self.assertEqual(h.c.confirmed_corner_count,1)
        self.assertAlmostEqual(h.c.signed_corner_yaw,math.pi/2)

    def edge_stop(self, drift):
        h=self.harness();h.pose=Pose(0,0,0)
        h.c.endpoint=np.array([0.,.3515]);h.c.edge_heading=0.
        h.c.transition('EDGE_STOP',h.time);h.c.stop_since=h.time
        h.time+=.4;h.scan(simple_fit(endpoint=[drift,.200]))
        return h

    def test_small_endpoint_drift_enters_arc(self):
        for drift in (.018,.025,.040):
            h=self.edge_stop(drift);h.c.step(h.pose,h.time)
            self.assertEqual(h.c.state,'CORNER_ARC',drift)
            self.assertAlmostEqual(h.c.arc_radius,.3515)
            self.assertIn('edge_revalidated_with_drift',h.c.warning)

    def test_large_endpoint_drift_cancels_and_invalidates(self):
        h=self.edge_stop(.051);h.c.step(h.pose,h.time)
        self.assertEqual(h.c.state,'FOLLOW');self.assertIsNone(h.c.endpoint)
        self.assertIsNone(h.c.observation);self.assertEqual(h.c.step(h.pose,h.time+.02),(0.,0.))

    def test_entry_alignment_30_and_50mm(self):
        for error in (.03,.05,-.03,-.05):
            h=self.harness();h.pose=Pose(0,0,0);h.c.endpoint=np.array([error,.3515]);h.c.edge_heading=0.
            h.c._arc_entry(h.pose,h.time);self.assertEqual(h.c.state,'CORNER_ARC')
            self.assertAlmostEqual(h.c.arc_radius,.3515)

    def test_large_forward_entry_error_returns_to_approach(self):
        h=self.harness();h.pose=Pose(0,0,0);h.c.endpoint=np.array([.06,.3515]);h.c.edge_heading=0.
        self.assertEqual(h.c._arc_entry(h.pose,h.time),(0.,0.));self.assertEqual(h.c.state,'APPROACH_EDGE')

    def test_approach_accepts_30_and_50mm_without_millimetre_gate(self):
        for error in (.03,.05):
            h=self.harness();h.pose=Pose(0,0,0);h.c.state='APPROACH_EDGE';h.c.endpoint=np.array([error,.3515]);h.c.edge_heading=0.
            h.scan(simple_fit(endpoint=[error,.200]));self.assertEqual(h.c.step(h.pose,h.time),(0.,0.))
            self.assertEqual(h.c.state,'EDGE_STOP')

    def test_scan_cancel_restores_pre_edge_and_waits_one_new_scan(self):
        h=self.harness();g=LocalScanGeometry(h.c.cfg);h.c.perception=g;p=h.pose
        o=g.observe(synthetic_scan(theta=.02,stamp=100),p,h.time,'FOLLOW',h.c);h.c.update_scan(o)
        saved=g.heading_world;h.time+=.1
        o=g.observe(synthetic_scan(theta=.02,endpoint=.25,stamp=101),p,h.time,h.c.state,h.c);h.c.update_scan(o)
        self.assertEqual(h.c.state,'EDGE_CANDIDATE');h.time+=.1
        o=g.observe(synthetic_scan(theta=.02,stamp=102),p,h.time,h.c.state,h.c)
        self.assertFalse(h.c.update_scan(o));self.assertIsNone(h.c.observation)
        self.assertAlmostEqual(g.heading_world,saved)
        self.assertEqual(h.c.step(p,h.time+.02),(0.,0.))
        h.time+=.1;o=g.observe(synthetic_scan(theta=.02,stamp=103),p,h.time,h.c.state,h.c);h.c.update_scan(o)
        self.assertEqual(h.c.step(p,h.time),(.025,0.))
        self.assertEqual(g.heading_calculation_count,1)

    def test_control_cancel_old_observation_never_drives(self):
        for state in ('APPROACH_EDGE','EDGE_STOP'):
            h=self.harness();g=LocalScanGeometry(h.c.cfg);h.c.perception=g
            h.pose=Pose(h.pose.x,h.pose.y,h.pose.yaw)
            g.heading_world=g.frozen_edge_heading=0.;g.pre_edge_heading=(0.,h.time,10,True,h.time)
            g.last_state=state;h.c.state=state;h.c.endpoint=h.pose.world([.10 if state=='APPROACH_EDGE' else 0.,.3515]);h.c.edge_heading=0.
            h.c.stop_since=h.time;h.time+=.4;h.scan(simple_fit(endpoint=[.35,.200]));old=h.c.observation
            h.c.step(h.pose,h.time);self.assertEqual(h.c.state,'FOLLOW');self.assertIsNone(h.c.observation)
            for dt in (.02,.04,.06):self.assertEqual(h.c.step(h.pose,h.time+dt),(0.,0.))
            self.assertFalse(h.c.update_scan(old))

    def test_generation_rejects_delayed_old_observation(self):
        h=self.harness();h.scan();old=h.c.observation
        h.c.invalidate_observation(h.time)
        old.stamp+=100
        self.assertFalse(h.c.update_scan(old))

    def test_cancel_frame_cannot_overwrite_restored_heading_when_timer_due(self):
        h=self.harness();g=LocalScanGeometry(h.c.cfg);h.c.perception=g;p=h.pose
        o=g.observe(synthetic_scan(theta=.02,stamp=100),p,0.,'FOLLOW',h.c);h.c.update_scan(o)
        saved=g.heading_world
        o=g.observe(synthetic_scan(theta=.02,endpoint=.25,stamp=101),p,.1,'FOLLOW',h.c);h.c.update_scan(o)
        before=g.heading_calculation_count
        o=g.observe(synthetic_scan(theta=.04,stamp=102),p,2.1,h.c.state,h.c)
        self.assertEqual(h.c.state,'FOLLOW');self.assertFalse(h.c.update_scan(o))
        self.assertAlmostEqual(g.heading_world,saved);self.assertEqual(g.heading_calculation_count,before)
        o=g.observe(synthetic_scan(theta=.04,stamp=103),p,2.2,'FOLLOW',h.c);h.c.update_scan(o)
        self.assertEqual(g.heading_calculation_count,before+1)

    def test_lost_heading_in_confirmed_edge_reconfirms_instead_of_aborting(self):
        h=self.harness();h.c.state='EDGE_CONFIRMED';h.time+=.1;h.stamp+=1
        h.c.update_scan(Observation(h.stamp,h.time,h.pose,None,False,True,.200))
        self.assertEqual(h.c.step(h.pose,h.time),(0.,0.));self.assertEqual(h.c.state,'FOLLOW')

    def test_four_corners_completion_beats_raw_edge(self):
        h=self.harness();h.c.confirmed_corner_count=4;h.c.completion_armed=True;h.c.signed_corner_yaw=2*math.pi
        h.c.start_xy=np.array([h.pose.x,h.pose.y]);g=LocalScanGeometry(h.c.cfg);h.c.perception=g
        o=g.observe(synthetic_scan(stamp=100),h.pose,h.time,'FOLLOW',h.c);h.c.update_scan(o)
        h.time+=.1;o=g.observe(synthetic_scan(endpoint=.25,stamp=101),h.pose,h.time,'FOLLOW',h.c);h.c.update_scan(o)
        self.assertEqual(h.c.state,'FOLLOW');self.assertEqual(h.c.step(h.pose,h.time),(0.,0.))
        self.assertEqual(h.c.state,'COMPLETED')

    def test_four_corners_far_from_start_ignores_fifth(self):
        h=self.harness();h.c.confirmed_corner_count=4;h.c.completion_armed=True;h.c.signed_corner_yaw=2*math.pi
        h.c.start_xy=np.array([-2.,0.]);h.time+=.1;h.scan(simple_fit(endpoint=[.2,.200]))
        self.assertEqual(h.c.step(h.pose,h.time),(.025,0.));self.assertEqual(h.c.state,'FOLLOW')
        self.assertIsNone(h.c.candidate)

    def test_development_completion_tolerances(self):
        h=self.harness();h.c.confirmed_corner_count=4;h.c.start_xy=np.array([0.,0.])
        for yaw in (330.,360.,390.):
            h.c.signed_corner_yaw=math.radians(yaw);self.assertTrue(h.c._lap_complete(Pose(.5,0,0)))
        h.c.signed_corner_yaw=math.radians(329.9);self.assertFalse(h.c._lap_complete(Pose(0,0,0)))

    def test_development_never_bypasses_hard_safety(self):
        for reason in ('scan_stale','scan_invalid','odom_stale','odom_jump_or_reset','protocol5_safety_inhibit','motion_allow_revoked','watchdog_fault','emergency_stop'):
            h=self.harness();h.scan();self.assertEqual(h.c.step(h.pose,h.time,reason),(0.,0.));self.assertEqual(h.c.state,'WAIT_RECOVERY' if reason in ('scan_stale','lidar_collision') else 'ABORTED')
        h=self.harness();h.scan(collision=True);h.c.step(h.pose,h.time);self.assertEqual(h.c.reason,'lidar_collision')

    def test_development_action_and_arc_watchdogs_remain_strict(self):
        for state in ('TURN','MOVE','TURN_BACK','CORNER_ARC'):
            h=self.harness();h.c.state=state;h.c.since=0.;h.time=50.;h.scan()
            self.assertEqual(h.c.step(h.pose,h.time),(0.,0.));self.assertEqual(h.c.state,'ABORTED')
            self.assertIn('timeout',h.c.reason)

    def test_corner_distance_small_margin_not_unbounded(self):
        for d in (.145,.148,.200,.202,.205):
            h=self.harness();h.pose=Pose(0,0,0);h.c.endpoint=np.array([0.,d+.1515]);h.c.edge_heading=0.
            h.c._arc_entry(h.pose,h.time);self.assertEqual(h.c.state,'CORNER_ARC');self.assertAlmostEqual(h.c.arc_radius,d+.1515)
        for d in (.139,.251):
            h=self.harness();h.pose=Pose(0,0,0);h.c.endpoint=np.array([0.,d+.1515]);h.c.edge_heading=0.
            h.c._arc_entry(h.pose,h.time);self.assertEqual(h.c.state,'ABORTED')

    def test_ui_warn_and_nfc(self):
        s=render_status(dict(state='WAIT_NFC',development_mode=True,warning='heading_invalid',waiting_reason=['waiting_for_nfc_tag']))
        self.assertIn('WAIT_NFC',s);self.assertIn('WARN: heading_invalid',s);self.assertIn('DEV',s)

    def test_adjust_can_plan_from_fresh_lateral_and_current_odom_without_heading(self):
        h=self.harness();h.pose=Pose(0,0,math.pi/2)
        h.c.transition('FIT_BEFORE',h.time);h.c.stop_since=h.time
        h.time+=.4;h.stamp+=1
        h.c.update_scan(Observation(h.stamp,h.time,h.pose,None,False,True,.138))
        h.c.step(h.pose,h.time);self.assertEqual(h.c.state,'TURN')
        self.assertAlmostEqual(h.c.face_heading,math.pi/2)
        self.assertIn('distance_adjust_using_odom_heading',h.c.warning)

if __name__=='__main__':unittest.main()
