import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import time
import unittest
from washbot_decision.mode48_1_timing import TimingRecorder, profiled, diagnostic


def message(stamp):
    return NS(header=NS(stamp=NS(sec=stamp//1000000000,nanosec=stamp%1000000000)),
              pose=NS(pose=NS(position=NS(x=1.,y=2.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))


class TimingTests(unittest.TestCase):
    def test_actual_adapter_latches_and_stops_before_dump(self):
        from test_vehicle_geometry_adapter import adapter
        from washbot_decision.vehicle_lidar_follow import FollowState
        from nav_msgs.msg import Odometry
        for stamp,direction in ((9800000000,'past'),(10130000000,'future')):
            with TemporaryDirectory() as d:
                n=adapter();n._timing=TimingRecorder(directory=d)
                n.controller.state=FollowState.FOLLOWING;n.geometry.state='TURN'
                msg=Odometry();msg.header.stamp.sec=stamp//1000000000;msg.header.stamp.nanosec=stamp%1000000000
                n._on_odom(msg)
                self.assertEqual(n.geometry.state,'ABORTED');self.assertEqual(n.geometry.reason,'odom_header_age')
                command=n.cmd_pub.publish.call_args.args[0]
                self.assertEqual((command.linear.x,command.angular.z),(0.,0.))
                n._timing.worker.join()
                data=json.loads(Path(n._timing.dump_path).read_text())
                self.assertEqual(data['controller_state'],'TURN');self.assertEqual(data['state_after_safety'],'ABORTED')
                self.assertEqual(data['failure_direction'],direction)

    def test_ring_intervals_jump_and_five_seconds(self):
        r=TimingRecorder()
        for i in range(701):r.header('odom',message(i*10000000),i*10000000,.01*i,'TURN',.2)
        self.assertGreaterEqual(r.samples['odom'][0]['steady_time'],2.)
        self.assertLessEqual(len(r.samples['odom']),501)
        r.header('odom',message(6990000000),7010000000,7.01,'TURN',.2)
        self.assertEqual(r.samples['odom'][-1]['header_stamp_delta_ms'],-10.)
        self.assertAlmostEqual(r.samples['odom'][-1]['callback_interval_ms'],10.)

    def test_future_exact_threshold_and_dump_once(self):
        with TemporaryDirectory() as d:
            r=TimingRecorder(directory=d)
            r.header('odom',message(1020000000),1000000000,1.,'TURN',.2)
            self.assertIsNone(r.trigger)
            r.header('odom',message(1020000001),1000000000,1.1,'TURN',.2)
            r.dump('ABORTED');r.worker.join()
            data=json.loads(Path(r.dump_path).read_text())
            self.assertEqual(data['failure_direction'],'future')
            self.assertEqual(data['state_after_safety'],'ABORTED')
            r.dump('ABORTED');self.assertEqual(len(list(Path(d).glob('*.json'))),1)
            r.new_session()
            r.header('odom',message(0),2000000000,2.,'TURN',.2)
            r.dump('ABORTED');r.worker.join()
            self.assertEqual(len(list(Path(d).glob('*.json'))),2)

    def test_past_threshold_exact_and_sync_brackets(self):
        r=TimingRecorder()
        r.header('odom',message(0),200000000,1.,'FOLLOW',.2);self.assertIsNone(r.trigger)
        r.header('odom',message(0),200000001,1.1,'TURN',.2);self.assertIsNotNone(r.trigger)
        r.header('scan',message(100000000),200000001,1.1,'TURN',.3)
        r.sync(100000000,[(90000000,None),(110000000,None)],True,.03)
        self.assertEqual(r.samples['scan'][-1]['bracket_odom_stamps'],[90000000,110000000])
        self.assertTrue(r.samples['scan'][-1]['sync_matched'])

    def test_profile_return_exception_and_dump_after_stop(self):
        with TemporaryDirectory() as d:
            class Node:
                _timing=TimingRecorder(directory=d)
                geometry=NS(state='TURN')
                def get_clock(self):return NS(now=lambda:NS(nanoseconds=1000000000))
                @profiled
                def _on_odom(self):
                    diagnostic(self,'header','odom',message(0),1000000000,time.monotonic(),'TURN',.2)
                    self.geometry.state='ABORTED'
                    self.stopped=True
                    return 7
                @profiled
                def _control_tick(self):raise ValueError('original')
            n=Node();self.assertEqual(n._on_odom(),7);self.assertTrue(n.stopped)
            n._timing.worker.join()
            self.assertEqual(json.loads(Path(n._timing.dump_path).read_text())['state_after_safety'],'ABORTED')
            with self.assertRaisesRegex(ValueError,'original'):n._control_tick()

    def test_instrumentation_exception_does_not_escape(self):
        r=TimingRecorder();n=NS(_timing=r)
        diagnostic(n,'header','odom',None,0,0,'TURN',.2)
        self.assertEqual(r.errors,1)
        diagnostic(NS(),'header',None)

    def test_failed_writer_does_not_interrupt_caller(self):
        r=TimingRecorder(directory='/not/a/real/diagnostic/directory')
        r.header('odom',message(0),1000000000,1.,'TURN',.2)
        r.dump('ABORTED');r.worker.join();self.assertIsNotNone(r.dump_error)

    def test_no_trigger_no_disk_io(self):
        r=TimingRecorder();r.header('odom',message(0),23000000,1.,'FOLLOW',.2)
        r.dump('FOLLOW');self.assertIsNone(r.worker);self.assertIsNone(r.dump_path)
