"""Cross-state regressions, pure controllers only; no ROS or real command publisher."""
import math
import unittest
import numpy as np
try:
    from washbot_decision.vehicle_geometry_follow import *
    from washbot_decision.mode48_1_monitor import render_status
except ModuleNotFoundError:
    from vehicle_geometry_follow import *
    from mode48_1_monitor import render_status
from test_vehicle_geometry_follow import simple_fit,synthetic_scan


class BoundedTests(unittest.TestCase):
    def controller(self):
        c=GeometryController(GeometryConfig(development_mode=True));c.state='FOLLOW'
        return c

    def feed(self,c,t,x=0.,d=.200,fit=None,span=0.):
        p=Pose(x,0,0)
        c.update_scan(Observation(int(t*1e9),t,p,fit,False,True,d,segment_span=span))
        return c.step(p,t)

    def test_heading_time_limit_and_recovery(self):
        c=self.controller()
        self.assertEqual(self.feed(c,1.),(.025,0.))
        self.assertEqual(self.feed(c,8.),(.025,0.))
        self.assertEqual(self.feed(c,9.01),(0.,0.));self.assertEqual(c.state,'FOLLOW')
        self.assertEqual(self.feed(c,100.),(0.,0.));self.assertEqual(c.waiting_reason,'heading_pending')
        self.assertEqual(self.feed(c,100.1,fit=simple_fit()),(.025,0.))
        self.assertIsNone(c.heading_pending_since);self.assertTrue(c.effective_edge_enabled(100.1))

    def test_heading_accumulated_distance_not_displacement(self):
        c=self.controller();self.feed(c,1.)
        self.assertEqual(self.feed(c,2.,x=.12),(.025,0.))
        self.assertEqual(self.feed(c,3.,x=.01),(0.,0.))
        self.assertGreater(c.heading_pending_travel,.20)

    def test_edge_candidate_preempts_distance_and_cancel_requires_new_scan(self):
        c=self.controller();p=Pose(0,0,0)
        for i,d in enumerate((.18,.21,.25),1):
            o=Observation(i,i*.1,p,simple_fit(d=d,endpoint=[.25,d]),False,True)
            c._edge_update(o,i*.1);c.processed_scan=i;c.update_scan(o);c.step(p,i*.1)
            self.assertEqual(c.state,'EDGE_CANDIDATE');self.assertEqual(c.distance_outside_count,0)
        cancel=Observation(4,.4,p,simple_fit(d=.26),False,True)
        c._edge_update(cancel,.4)
        self.assertFalse(c.update_scan(cancel));self.assertEqual(c.step(p,.4),(0.,0.))
        self.feed(c,.5,d=.26);self.assertEqual(c.distance_outside_count,1)
        self.feed(c,.6,d=.26);self.assertEqual(c.state,'ADJUST_STOP')

    def raw_endpoint_no_near(self,stamp):
        scan=synthetic_scan(endpoint=.25,stamp=stamp)
        a=scan.angle_min+np.arange(len(scan.ranges))*scan.increment
        x=-np.sin(a)*scan.ranges
        scan.ranges[(x<.12)]=4.  # Valid raw face support .12..25m, no near lateral support.
        return scan

    def test_lateral_invalid_raw_endpoint_and_expired_heading(self):
        c=self.controller();g=LocalScanGeometry(c.cfg);c.perception=g;p=Pose(0,0,0)
        c.update_scan(g.observe(synthetic_scan(stamp=1),p,1.,'FOLLOW',c))
        o=g.observe(self.raw_endpoint_no_near(2),p,1.1,'FOLLOW',c);c.update_scan(o)
        self.assertFalse(o.lateral_valid);self.assertEqual(c.state,'EDGE_CANDIDATE')
        c.step(p,1.1);self.assertNotEqual(c.state,'ABORTED')
        c=self.controller();g=LocalScanGeometry(c.cfg);c.perception=g
        g.observe(synthetic_scan(stamp=1),p,1.,'FOLLOW',c)
        o=g.observe(self.raw_endpoint_no_near(2),p,6.,'FOLLOW',c);c.update_scan(o)
        self.assertEqual(c.state,'FOLLOW');self.assertEqual(c.step(p,6.),(0.,0.))

    def test_lateral_invalid_without_endpoint_stops(self):
        c=self.controller();g=LocalScanGeometry(c.cfg);c.perception=g;p=Pose(0,0,0)
        g.observe(synthetic_scan(stamp=1),p,1.,'FOLLOW',c)
        scan=synthetic_scan(stamp=2);scan.ranges[:]=4.
        c.update_scan(g.observe(scan,p,1.1,'FOLLOW',c))
        self.assertEqual(c.step(p,1.1),(0.,0.));self.assertEqual(c.waiting_reason,'lateral')

    def closing(self):
        c=self.controller();c.confirmed_corner_count=4;c.signed_corner_yaw=2*math.pi
        c.completion_armed=True;c.start_xy=np.array([-2.,0.]);return c

    def test_closing_time_distance_and_no_auto_resume(self):
        c=self.closing();self.feed(c,1.,fit=simple_fit())
        self.assertEqual(self.feed(c,61.01,fit=simple_fit()),(0.,0.))
        self.assertEqual(c.reason,'lap_close_not_reached');self.assertEqual(c.state,'ABORTED')
        self.assertEqual(self.feed(c,62.,fit=simple_fit()),(0.,0.))
        c=self.closing();self.feed(c,1.,fit=simple_fit())
        self.feed(c,2.,x=.9,fit=simple_fit());self.feed(c,3.,x=.1,fit=simple_fit())
        self.assertEqual(c.state,'ABORTED')

    def test_completion_before_limits_and_missing_lateral(self):
        c=self.closing();c.closing_start_time=0.;c.closing_last_xy=np.array([0.,0.]);c.closing_travel=2.
        self.assertEqual(self.feed(c,100.,x=-2.,d=None),(0.,0.));self.assertEqual(c.state,'COMPLETED')

    def new_face(self):
        c=self.controller();c.lap_start_pose=Pose(0,0,0);c.start_xy=np.array([0.,0.])
        c.pending_corner=True;c.arc_yaw_this_corner=math.pi/2;c.corner_stop_time=0.;c.corner_stop_scan_stamp=0
        c.transition('NEW_FACE_FIT',0.);return c

    def test_new_face_min_span_unique_frames_failure_resets(self):
        c=self.new_face()
        for t in (.1,.5,.6):self.feed(c,t,span=.005)
        self.assertEqual(c.confirmed_corner_count,0);self.assertEqual(c.state,'NEW_FACE_FIT')
        self.feed(c,.7,span=.06);self.assertEqual(c.new_face_good_scans,1)
        c.step(Pose(0,0,0),.71);self.assertEqual(c.new_face_good_scans,1)
        self.feed(c,.8,span=.005);self.assertEqual(c.new_face_good_scans,0)
        self.feed(c,.9,span=.06);self.feed(c,1.,span=.06)
        self.assertEqual(c.state,'FOLLOW');self.assertEqual(c.confirmed_corner_count,1)
        self.assertFalse(c.effective_edge_enabled(1.))

    def test_new_face_real_small_support_not_committed(self):
        c=self.new_face();g=LocalScanGeometry(c.cfg);c.perception=g;p=Pose(0,0,0)
        for i in range(1,41):
            s=synthetic_scan(stamp=i);a=s.angle_min+np.arange(len(s.ranges))*s.increment
            s.ranges[:]=4.;s.ranges[356:364]=.200/np.cos(a[356:364])
            c.update_scan(g.observe(s,p,i*.1,c.state,c));c.step(p,i*.1)
        self.assertEqual(c.state,'NEW_FACE_FIT');self.assertEqual(c.confirmed_corner_count,0)

    def test_effective_edge_off_after_four_and_settle_reason(self):
        c=self.closing();self.feed(c,1.,fit=simple_fit())
        self.assertFalse(c.effective_edge_enabled(1.))
        line=render_status(dict(state='FOLLOW',lateral_valid=True,heading_valid=True,edge_enabled=True,
                                effective_edge_enabled=False,closing=True))
        self.assertIn('EDGE：OFF',line);self.assertIn('closing',line)
        c=self.controller();c.transition('FIT_BEFORE',1.)
        p=Pose(0,0,0,.01,0);c.update_scan(Observation(10,10.,p,None,False,True,.200))
        self.assertEqual(c.step(p,10.),(0.,0.));self.assertEqual(c.waiting_reason,'waiting_for_settle')


if __name__=='__main__':unittest.main()
