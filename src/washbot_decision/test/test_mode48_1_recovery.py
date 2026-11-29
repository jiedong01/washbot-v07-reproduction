"""48.1 recovery: real controller logic with mocked ROS publishers, no DDS/motors."""
import json
import math
import unittest
from unittest.mock import Mock, patch
import numpy as np
import test_vehicle_geometry_adapter as fixtures
from std_msgs.msg import String, Bool
from washbot_decision.vehicle_geometry_follow import GeometryConfig, GeometryController, LocalScanGeometry, Observation, Pose
from washbot_decision.vehicle_lidar_follow import FollowState
from washbot_decision.mode48_1_monitor import render_status
from test_vehicle_geometry_follow import Harness, simple_fit, synthetic_scan


class RecoveryTests(unittest.TestCase):
    start = fixtures.AdapterTests.start
    tick = fixtures.AdapterTests.tick
    refresh = fixtures.AdapterTests.refresh
    assert_zero = fixtures.AdapterTests.assert_zero

    def node(self, nfc=False):
        n=fixtures.adapter(); n.cfg.development_mode=True
        n._last_diag=-math.inf
        if nfc: n.controller.current_tag_id='bay_start'
        n.logger=Mock(); n.get_logger=lambda:n.logger
        return n

    def scan(self,n,t,lateral=None,fit=None):
        self.refresh(n,t)
        n.geometry.update_scan(Observation(int(t*1e9),t,n.pose,fit,False,True,lateral))
        self.tick(n,t)

    def test_nfc_first_waits_30_seconds_then_geometry_waits_30_seconds(self):
        n=self.node(); self.assertTrue(self.start(n).success)
        for i in range(301):
            self.scan(n,10.1+i*.1)
            self.assertEqual(n.controller.state,FollowState.WAIT_NFC)
            self.assertEqual(n.geometry.state,'IDLE')
        self.assert_zero(n); self.assertEqual(n.logger.warning.call_count,6)
        data=json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(data['state'],'WAIT_NFC'); self.assertEqual(data['waiting_reason'],['nfc'])
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=40.1):
            n._on_nfc(String(data='wrong')); self.assertTrue(n._waiting_nfc())
            n._on_nfc(String(data='bay_start'))
        self.assertEqual(n.geometry.state,'ARMED_WAIT_GEOMETRY')
        for i in range(301):
            self.scan(n,40.1+i*.1)
            self.assertEqual(n.geometry.state,'ARMED_WAIT_GEOMETRY')
        self.assert_zero(n); self.assertIn(n.logger.warning.call_count,(11,12))  # float boundary may defer by one tick
        self.scan(n,70.2,.200); self.assertEqual(n.geometry.state,'INITIAL_FIT')
        self.scan(n,70.3,.200); self.scan(n,70.7,.200)
        self.assertEqual(n.geometry.state,'FOLLOW')

    def test_nfc_wait_does_not_bypass_hard_faults_or_duplicate_start(self):
        n=self.node(); self.start(n)
        self.assertFalse(self.start(n).success)
        self.refresh(n,11.); n.freshness.received['scan']=10.
        self.tick(n,11.); self.assertEqual(n.geometry.state,'WAIT_RECOVERY'); self.assert_zero(n)
        n=self.node(); self.start(n); n._on_motion_allow(Bool(data=False))
        self.assertEqual(n.geometry.state,'WAIT_RECOVERY')

    def test_pending_rearm_only_waits_before_running_and_hard_lock_aborts(self):
        for state in (5,6,7,8):
            n=self.node(True); n._base_link.state=state
            n._base_link.communication_ready=False
            self.assertFalse(self.start(n).success)
        n=self.node(True); link=n._base_link
        link.state=3;link.communication_rearm_required=True
        link.motion_inhibit_reasons=2;link.motion_inhibited=True
        link.reason='communication_ready_rearm_required'
        self.assertTrue(self.start(n).success)
        self.scan(n,10.2,.200);self.assertTrue(n._armed());self.assert_zero(n)
        self.assertIn('protocol5_rearm',n._waiting_reasons)
        link.communication_rearm_required=False;link.motion_inhibit_reasons=0;link.motion_inhibited=False
        self.scan(n,10.3,.200);self.assertEqual(n.geometry.state,'INITIAL_FIT')
        link.motion_inhibit_reasons=8;self.scan(n,10.4,.200)
        self.assertEqual(n.geometry.state,'WAIT_RECOVERY')

    def test_follow_lateral_loss_zero_and_automatic_recovery(self):
        n=self.node(True); n.controller.state=FollowState.FOLLOWING;n.geometry.state='FOLLOW'
        self.scan(n,10.2,.200);self.assertGreater(n.cmd_pub.publish.call_args.args[0].linear.x,0)
        n.cmd_pub.publish.reset_mock()
        for i in range(40):self.scan(n,10.3+i*.1)
        self.assert_zero(n);self.assertEqual(n.geometry.state,'FOLLOW')
        data=json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(data['waiting_reason'],['lateral']);self.assertFalse(data['edge_enabled'])
        self.scan(n,14.4,.200);self.assertGreater(n.cmd_pub.publish.call_args.args[0].linear.x,0)
        self.assertEqual(n.cmd_pub.publish.call_args.args[0].angular.z,0.)
        self.refresh(n,15.);n.freshness.received['scan']=14.4;self.tick(n,15.)
        self.assertEqual(n.geometry.state,'WAIT_RECOVERY')

    def test_initial_authorization_pending_vs_later_revocation(self):
        n=self.node(True);n.allowed=False;n.controller.motion_allowed=False
        self.assertTrue(self.start(n).success)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=10.2):
            n._on_motion_allow(Bool(data=False))
        self.scan(n,10.2,.200);self.assertTrue(n._armed());self.assert_zero(n)
        self.assertIn('motion_authorization',n._waiting_reasons)
        with patch('washbot_decision.vehicle_geometry_follow_node.time.monotonic',return_value=10.3):
            n._on_motion_allow(Bool(data=True))
            n._on_motion_allow(Bool(data=False))
        self.assertEqual(n.geometry.state,'WAIT_RECOVERY');self.assert_zero(n)

    def test_heading_pending_edge_off_then_first_heading_edge_on(self):
        n=self.node(True);n.controller.state=FollowState.FOLLOWING;n.geometry.state='FOLLOW'
        self.scan(n,10.2,.200)
        d=json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertEqual(d['waiting_reason'],['heading_pending']);self.assertFalse(d['edge_enabled'])
        self.assertEqual(n.cmd_pub.publish.call_args.args[0].angular.z,0.)
        n.local_geometry.heading_world=0.;n.local_geometry.heading_time=10.8
        self.scan(n,10.8,.200,simple_fit())
        d=json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
        self.assertTrue(d['edge_enabled']);self.assertEqual(d['waiting_reason'],[])

    def test_raw_edge_requires_reliable_heading_and_lateral(self):
        cfg=GeometryConfig(development_mode=True);g=LocalScanGeometry(cfg);c=GeometryController(cfg)
        c.state='FOLLOW';c.perception=g
        with patch('washbot_decision.vehicle_geometry_follow.estimate_heading',return_value=None):
            o=g.observe(synthetic_scan(endpoint=.25,stamp=100),Pose(0,0,0),1.,'FOLLOW',c)
        self.assertEqual(c.state,'FOLLOW');self.assertFalse(o.heading_valid)
        o=g.observe(synthetic_scan(stamp=101),Pose(0,0,0),3.1,'FOLLOW',c)
        self.assertTrue(o.heading_valid)
        o=g.observe(synthetic_scan(endpoint=.25,stamp=102),Pose(0,0,0),3.2,'FOLLOW',c)
        self.assertEqual(c.state,'EDGE_CANDIDATE')
        c.state='FOLLOW';f=simple_fit(endpoint=[.25,.200]);f.heading_valid=False
        c._edge_update(Observation(103,3.3,Pose(0,0,0),f,False,True,.200),3.3)
        self.assertEqual(c.state,'FOLLOW')

    def test_corner_tolerance_parameters_and_warning(self):
        for d in (.14,.145,.200,.245,.25,.13,.26):
            c=GeometryController(GeometryConfig(development_mode=True));p=Pose(0,0,0)
            c.endpoint=np.array([0.,d+.1515]);c._arc_entry(p,1.)
            self.assertEqual(c.state=='CORNER_ARC',.14<=d<=.25)
            if .14<=d<=.25:
                self.assertAlmostEqual(c.arc_radius,d+.1515)
                if not .15<=d<=.25:self.assertEqual(c.warning,'lateral_slightly_out_of_band')
        cfg=GeometryConfig(development_mode=True,corner_lateral_min_m=.13,corner_lateral_max_m=.26)
        cfg.validate();self.assertTrue(GeometryController(cfg)._corner_distance_ok(.225))

    def test_corner_approach_uses_development_band_before_arc(self):
        for d in (.145,):
            h=Harness(GeometryConfig(development_mode=True));h.following()
            h.c.state='EDGE_CONFIRMED';h.c.endpoint=np.array([.3,d+.1515]);h.c.edge_heading=0.
            h.scan(simple_fit(d=d,endpoint=[.3,d]));h.c.step(h.pose,h.time)
            self.assertEqual(h.c.state,'APPROACH_EDGE')
            self.assertEqual(h.c.warning,'lateral_slightly_out_of_band')

    def test_monitor_waits_and_edge_state(self):
        for reason,label in [('nfc','NFC'),('vehicle_surface','车辆表面'),('lateral','lateral'),('protocol5_rearm','Protocol5 rearm')]:
            self.assertIn('等待：'+label,render_status(dict(state='WAIT_NFC' if reason=='nfc' else 'ARMED_WAIT_GEOMETRY',waiting_reason=[reason])))
        line=render_status(dict(state='FOLLOW',lateral_valid=True,lateral_m=.178,heading_valid=False,waiting_reason=['heading_pending'],edge_enabled=False))
        self.assertIn('heading pending',line);self.assertIn('EDGE：OFF',line)


if __name__=='__main__':unittest.main()
