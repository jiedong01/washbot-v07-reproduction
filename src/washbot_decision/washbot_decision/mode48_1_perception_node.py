"""Lifecycle perception only: no Twist, Action client, or movement state machine."""
from collections import deque
import math
import time
import json
import threading
import queue
from typing import NamedTuple
from rclpy.node import Node
import numpy as np
import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt64, String
from washbot_decision.rectangle_wheel_stops import fit_vehicle_rect_from_path, vehicle_rect_to_envelope_dict
from washbot_mode48_interfaces.msg import VehicleObservation
from washbot_decision.mode48_1_perception_core import (
    GeometryConfig, Pose, Scan, wrap, line_heading, scan_points, local_segment,
    estimate_heading, fit_local, edge_from_raw_scan)


# Transport keeps recent candidates; accepted history remains a separate deque.
ODOM_TRANSPORT_DEPTH = 5  # ~100ms at 50Hz, useful interpolation continuity.
SCAN_TRANSPORT_DEPTH = 1  # Heavy geometry must never replay a scan FIFO.
OBSERVATION_TRANSPORT_DEPTH = 1

def latest_qos(depth):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.BEST_EFFORT)


def pose_at(history, stamp, tolerance):
    """Same bounded wrapped interpolation as the previous geometry adapter."""
    for (ta, a), (tb, b) in zip(history, list(history)[1:]):
        if ta <= stamp <= tb:
            if max(stamp-ta, tb-stamp)*1e-9 > tolerance:
                return None
            u = (stamp-ta)/(tb-ta)
            return Pose(a.x+u*(b.x-a.x), a.y+u*(b.y-a.y),
                        wrap(a.yaw+u*wrap(b.yaw-a.y)), a.v+u*(b.v-a.v), a.w+u*(b.w-a.w))
    if not history:
        return None
    t, pose = min(history, key=lambda item: abs(item[0]-stamp))
    return pose if abs(t-stamp)*1e-9 <= tolerance else None


def stamp_ns(msg):
    return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec


from washbot_decision.mode48_1_robust_heading import heading_segment, robust_heading


# Opt-in diagnostics; no message admission or geometry decisions are changed.
import os as _sync_os
import functools as _sync_functools

def _sync_stamp(msg):
    return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec

class HistoryEntry(NamedTuple):
    stamp: int
    pose: Pose
    receive_monotonic: int
    accepted_monotonic: int


class _SyncTrace:
    @property
    def current(self):
        return getattr(self.local, 'current', None)

    @current.setter
    def current(self, value):
        self.local.current = value

    def __init__(self):
        directory = _sync_os.environ.get('MODE48_SYNC_TRACE_DIR')
        self.file = None
        self.local = threading.local()
        self.current = None
        self.records = queue.SimpleQueue()
        self.last_flush = time.monotonic()
        if directory:
            self.file = open(_sync_os.path.join(directory, 'perception-%s.jsonl' % _sync_os.getpid()), 'a', buffering=262144)
            self.writer = threading.Thread(target=self._write, daemon=True)
            self.writer.start()

    @staticmethod
    def lookup(history, stamp, tolerance):
        h = list(history)
        d = dict(history_size=len(h), oldest=h[0][0] if h else None,
                 newest=h[-1][0] if h else None, tolerance=tolerance,
                 history_stamps=[v[0] for v in h], lookup_attempted=False)
        if not h:
            d.update(lookup_result='NO_HISTORY', predicted_found=False)
            return d
        d.update(coverage_ms=(h[-1][0]-h[0][0])*1e-6,
                 scan_minus_oldest_ms=(stamp-h[0][0])*1e-6,
                 newest_minus_scan_ms=(h[-1][0]-stamp)*1e-6)
        for (ta, a), (tb, b) in zip(h, h[1:]):
            if ta <= stamp <= tb:
                good=max(stamp-ta,tb-stamp)*1e-9 <= tolerance
                d.update(prev_stamp=ta,next_stamp=tb,prev_distance_ms=(stamp-ta)*1e-6,
                         next_distance_ms=(tb-stamp)*1e-6,gap_ms=(tb-ta)*1e-6,
                         ratio=(stamp-ta)/(tb-ta) if tb!=ta else None,
                         predicted_found=good,
                         lookup_result=('FOUND_EXACT' if stamp in (ta,tb) else 'FOUND_INTERPOLATED') if good else 'GAP_TOO_LARGE')
                return d
        nearest=min(h,key=lambda x:abs(x[0]-stamp))[0]
        good=abs(nearest-stamp)*1e-9<=tolerance
        d.update(prev_stamp=nearest if nearest<=stamp else None,
                 next_stamp=nearest if nearest>=stamp else None,
                 nearest_stamp=nearest,nearest_distance_ms=abs(stamp-nearest)*1e-6,
                 predicted_found=good,nearest_fallback=good,
                 lookup_result='FOUND_EXACT' if nearest==stamp else 'BEFORE_HISTORY' if stamp<h[0][0] else 'AFTER_HISTORY')
        return d

    def _write(self):
        while True:
            d = self.records.get()
            if d is None:
                self.file.flush()
                return
            self.file.write(json.dumps(d, separators=(',', ':'))+'\n')
            now = time.monotonic()
            if now-self.last_flush >= 1:
                self.file.flush()
                self.last_flush = now

    def emit(self, d):
        if self.file:
            d['end_mono_ns'] = time.monotonic_ns()
            self.records.put(d)

    def close(self):
        if self.file:
            self.records.put(None)
            self.writer.join()
            self.file.close()
            self.file = None


def _sync_callback(kind):
    def decorate(fn):
        def traced(self,msg,info=None):
            if info is None:info=getattr(self._sync_local,'message_info',None)
            trace=self._sync_trace
            if not trace.file:return fn(self,msg)
            enter=time.monotonic_ns();cpu=time.thread_time_ns()
            wall=self.get_clock().now().nanoseconds
            d=dict(kind=kind,enter_mono_ns=enter,wall_ns=wall,
                   rmw_received_ns=_sync_info_value(info,'received_timestamp'),
                   source_ns=_sync_info_value(info,'source_timestamp'),generation=self.generation,phase=self.phase)
            if kind in ('scan','odom'):
                stamp=_sync_stamp(msg);d.update(stamp=stamp,age_ms=(wall-stamp)*1e-6,frame=msg.header.frame_id)
                previous = self.last_scan if kind == 'scan' else self.last_odom
                limit = 300 if kind == 'scan' else 200
                if stamp <= previous or not -20 <= d['age_ms'] <= limit:
                    # No history copy, range-array conversion or geometry on
                    # stale transport input. Preserve the admission function.
                    d.update(fast_reject=True, accepted=False, published=False,
                        reject_reason='OLD_STAMP' if stamp<=previous else 'FUTURE' if d['age_ms'] < -20 else 'STALE')
                    trace.current=d
                    try:return fn(self,msg)
                    finally:
                        d['cpu_ns']=time.thread_time_ns()-cpu
                        trace.emit(d);trace.current=None

            if kind=='scan':
                d.update(_SyncTrace.lookup(self.history_snapshot(),stamp,self.cfg.pose_sync_tolerance))
                d.update(enabled=self.enabled,previous_scan=self.last_scan,
                         angle_min=msg.angle_min,angle_max=msg.angle_max,angle_increment=msg.angle_increment,
                         range_min=msg.range_min,range_max=msg.range_max,ranges_count=len(msg.ranges))
                ar=np.asarray(msg.ranges)
                d.update(nan_count=int(np.isnan(ar).sum()),inf_count=int(np.isinf(ar).sum()),finite_count=int(np.isfinite(ar).sum()))
                d['basic_valid']=msg.header.frame_id.lstrip('/')=='rplidar_link' and math.isfinite(msg.angle_increment) and msg.angle_increment>0
                d['basic_reason']='PASS' if d['basic_valid'] else 'FRAME' if msg.header.frame_id.lstrip('/')!='rplidar_link' else 'ANGLE_INCREMENT'
            elif kind=='odom':
                d.update(previous_accepted=self.last_odom,history_before=[v[0] for v in self.history_snapshot()],child_frame=msg.child_frame_id)
                p,q,t=msg.pose.pose.position,msg.pose.pose.orientation,msg.twist.twist
                vals=(p.x,p.y,q.x,q.y,q.z,q.w,t.linear.x,t.angular.z)
                d['pose_values']=vals
                age=(wall-stamp)*1e-9
                d['provisional_reason']='DUPLICATE' if stamp==self.last_odom else 'BACKWARDS' if stamp<self.last_odom else 'FUTURE' if age<-.02 else 'STALE' if age>.2 else 'FRAME' if msg.header.frame_id.lstrip('/')!='odom' or msg.child_frame_id.lstrip('/') not in ('base_link','base_footprint') else 'OTHER' if not all(math.isfinite(v) for v in vals) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.02 else 'PASS'
            else:d['history_before']=[v[0] for v in self.history_snapshot()]
            trace.current=d
            try:return fn(self,msg)
            finally:
                if kind=='odom':
                    h=[v[0] for v in self.history_snapshot()];before=d['history_before']
                    if d.get('validation_age_ms',0)>200 and d['provisional_reason']=='PASS':d['provisional_reason']='STALE'
                    accepted=self.last_odom==stamp and stamp!=d['previous_accepted']
                    retained=set(h)
                    d.update(accepted=accepted,history_insert=accepted,history_after=h,
                             reject_reason='ACCEPT' if accepted else 'JUMP_CLEAR' if before and not h else d['provisional_reason'],
                             removed_stamps=[v for v in before if v not in retained],cutoff=h[0] if h else None)
                if kind=='scan' and 'published' not in d:
                    d['published']=False
                    d['drop_reason']='DISABLED' if not d['enabled'] else 'DUPLICATE' if stamp==d['previous_scan'] else 'BACKWARDS' if stamp<d['previous_scan'] else 'FUTURE' if d['age_ms']< -20 else 'STALE' if d['age_ms']>300 else 'OTHER'
                d['cpu_ns']=time.thread_time_ns()-cpu
                trace.emit(d);trace.current=None
        traced.__name__=fn.__name__
        return traced
    return decorate



from rclpy.executors import SingleThreadedExecutor as _SyncBaseExecutor, ExternalShutdownException

class _SyncExecutor(_SyncBaseExecutor):

    # Installed Humble discards take_message()[1]. Preserve only diagnostic
    # metadata; returning the same message leaves executor scheduling unchanged.
    def _take_subscription(self, sub):
        with sub.handle:
            result=sub.handle.take_message(sub.msg_type,sub.raw)
            if result is not None:
                owner=getattr(sub.callback,'__self__',None)
                if owner is not None:
                    owner._sync_local.message_info=result[1]
                    taken=time.monotonic_ns()
                    received=_sync_info_value(result[1], 'received_timestamp')
                    # RMW timestamps use system time; map to monotonic locally.
                    owner._sync_local.receive_monotonic=taken-max(0,time.time_ns()-received) if received else taken
                return result[0]
        return None

def _sync_info_value(info,key):
    return info.get(key,0) if isinstance(info,dict) else getattr(info,key,0)

class Perception(LifecycleNode):
    def __init__(self):
        super().__init__('mode48_1_perception')
        self._sync_trace = _SyncTrace()
        self.cfg = GeometryConfig(development_mode=True, pose_sync_tolerance=.30)
        self.history = deque(maxlen=200)
        self._history_lock = threading.Lock()
        self._sync_local = threading.local()
        self._odom_node = self._odom_executor = self._odom_thread = None
        self._odom_stop = threading.Event()
        self._history_epoch = self._scan_epoch = 0
        self.generation = 0
        self.last_scan = self.last_odom = 0
        self.enabled = False
        self.phase = ''
        self.execution_state = 'RUNNING'
        self.pause_generation = 0
        self._last_pause_probe = 0.
        self.last_valid_heading_stamp = 0
        self.path_samples = []
        self.envelope_sent = False
        self.reset()

    def _run_odom(self):
        try:
            while not self._odom_stop.is_set() and self.context.ok():
                self._odom_executor.spin_once(timeout_sec=.05)
        except ExternalShutdownException:
            pass

    def _stop_odom(self):
        if self._odom_executor is not None:
            self._odom_stop.set()
            self._odom_executor.wake()
            self._odom_thread.join()
            self._odom_executor.shutdown()
            self._odom_node.destroy_node()
            self._odom_node = self._odom_executor = self._odom_thread = None

    def destroy_node(self):
        self._stop_odom()
        self._sync_trace.close()
        return super().destroy_node()

    def reset(self):
        self.heading_world = None
        self.heading_time = self.heading_attempt = -math.inf
        self.heading_valid = False
        self.candidate = self.candidate_start = self.candidate_heading = None
        self.edge_count = 0
        self.scan_after_generation = self.last_scan

    def on_configure(self, _):
        # Separate wait set avoids Humble MultiThreadedExecutor/GIL contention.
        # Local name remap wins over launch's global naming; other ROS arguments
        # and the context remain inherited. This node owns only odom ingestion.
        self._odom_node = Node('mode48_perception_odom', context=self.context,
            cli_args=['--ros-args', '-r', '__node:=mode48_perception_odom'])
        self._odom_executor = _SyncExecutor(context=self.context)
        self._odom_executor.add_node(self._odom_node)
        self.publisher = self.create_lifecycle_publisher(VehicleObservation, '/workbay_mapping/observation', latest_qos(OBSERVATION_TRANSPORT_DEPTH))
        self.heading_diagnostics = self.create_lifecycle_publisher(String, '/workbay_mapping/heading_diagnostics', 10)
        self.envelope_pub = self.create_lifecycle_publisher(String, '/washbot/map/vehicle_envelope',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subscriptions_owned = [
            self.create_subscription(LaserScan, '/scan', self.scan, latest_qos(SCAN_TRANSPORT_DEPTH)),
            self._odom_node.create_subscription(Odometry, '/odom', self.odom, ODOM_TRANSPORT_DEPTH),
            self.create_subscription(UInt64, '/workbay_mapping/observation_generation', self.new_generation,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(String, '/workbay_mapping/state', self.task_state,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(String, '/workbay_mapping/geometry_status', self.execution_status, 1)]
        self._odom_stop.clear()
        self._odom_thread = threading.Thread(target=self._run_odom, name="mode48-odom", daemon=True)
        self._odom_thread.start()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self.reset()
        self.enabled = True
        return super().on_activate(state)

    def on_deactivate(self, state):
        self.enabled = False
        return super().on_deactivate(state)

    def on_cleanup(self, _):
        self._stop_odom()
        for i, sub in enumerate(self.subscriptions_owned):
            if i != 1:
                self.destroy_subscription(sub)
        self.destroy_publisher(self.publisher)
        self.destroy_publisher(self.envelope_pub)
        self.destroy_publisher(self.heading_diagnostics)
        with self._history_lock:
            self.history.clear()
            self._history_epoch += 1
        return TransitionCallbackReturn.SUCCESS

    def execution_status(self, msg):
        try:
            state = json.loads(msg.data)
            generation = int(state.get('pause_generation', 0))
            if generation != self.pause_generation:
                self._last_pause_probe = 0.
            self.pause_generation = generation
            self.execution_state = state.get('execution_state', 'RUNNING')
        except (ValueError, TypeError):
            return

    @_sync_callback('task_state')
    def task_state(self, msg):
        if msg.data == 'WAIT_NFC' and self.phase != 'WAIT_NFC':
            with self._history_lock:
                self.path_samples = []
            self.envelope_sent = False
        with self._history_lock:
            self.phase = msg.data
        if self.phase == 'COMPLETED' and not self.envelope_sent:
            try:
                # Samples are base_link positions, not lidar positions.
                with self._history_lock:
                    path_samples = list(self.path_samples)
                rect = fit_vehicle_rect_from_path(path_samples,
                        shrink_m=self.cfg.target+self.cfg.lidar_y, min_points=8)
                self.envelope_pub.publish(String(data=json.dumps(vehicle_rect_to_envelope_dict(rect))))
                self.envelope_sent = True
            except ValueError as error:
                self.get_logger().error('Completed path cannot produce vehicle envelope: '+str(error))
                self.envelope_sent = True

    @_sync_callback('new_generation')
    def new_generation(self, msg):
        if msg.data != self.generation:
            self.generation = msg.data
            self.reset()

    @_sync_callback('odom')
    def odom(self, msg):
        stamp = stamp_ns(msg)
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if self._sync_trace.current is not None:
            self._sync_trace.current['validation_age_ms']=age*1000
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        values = (p.x, p.y, q.x, q.y, q.z, q.w, t.linear.x, t.angular.z)
        if (stamp <= self.last_odom or not -.02 <= age <= .2 or
                msg.header.frame_id.lstrip('/') != 'odom' or
                msg.child_frame_id.lstrip('/') not in ('base_link', 'base_footprint') or
                not all(math.isfinite(v) for v in values) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .02):
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pose = Pose(p.x, p.y, yaw, t.linear.x, t.angular.z)
        # Only the odom group writes history. Scan/state take short snapshots.
        # No geometry, publication, logging or waits occur under this mutex.
        with self._history_lock:
            if self.history:
                previous_stamp, previous = self.history[-1].stamp, self.history[-1].pose
                dt = (stamp-previous_stamp)*1e-9
                if (math.hypot(pose.x-previous.x, pose.y-previous.y) > .03+.30*dt or
                        abs(wrap(pose.yaw-previous.yaw)) > .05+.8*dt):
                    self.history.clear()
                    self._history_epoch += 1
                    return
            accepted = time.monotonic_ns()
            received = getattr(self._sync_local, 'receive_monotonic', accepted)
            self.history.append(HistoryEntry(stamp, pose, received, accepted))
            # Preserve the existing 200-sample bound; never prune by wall time.
            self.last_odom = stamp
            if self.phase in ('FOLLOW', 'ADJUST', 'CORNER', 'CLOSING'):
                if not self.path_samples or math.hypot(pose.x-self.path_samples[-1][0], pose.y-self.path_samples[-1][1]) >= .15:
                    self.path_samples.append((pose.x, pose.y))

    def history_snapshot(self):
        with self._history_lock:
            return [(entry.stamp, entry.pose) for entry in self.history]

    @_sync_callback('scan')
    def scan(self, msg):
        if not self.enabled:
            return
        stamp = stamp_ns(msg)
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if self._sync_trace.current is not None:
            self._sync_trace.current['validation_age_ms']=age*1000
        if stamp <= self.last_scan or not -.02 <= age <= .30:
            return
        self.last_scan = stamp
        # Paused scans are health probes, not work to replay. At 10Hz input this
        # runs geometry at 5Hz, within the unchanged 300ms observation lease.
        # KEEP_LAST(1) ensures each probe starts from the newest candidate.
        if self.execution_state == 'PAUSED_DATA':
            now = time.monotonic()
            if now-self._last_pause_probe < .15:
                if self._sync_trace.current is not None:
                    self._sync_trace.current['paused_probe_skipped'] = True
                return
        out = VehicleObservation()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.generation = self.generation
        with self._history_lock:
            history = [(entry.stamp, entry.pose) for entry in self.history]
            epoch = self._history_epoch
        if epoch != self._scan_epoch:
            self.reset()
            self._scan_epoch = epoch
        if self._sync_trace.current is not None:
            self._sync_trace.current.update(_SyncTrace.lookup(history, stamp, self.cfg.pose_sync_tolerance))
        pose = pose_at(history, stamp, self.cfg.pose_sync_tolerance)
        if self._sync_trace.current is not None:
            self._sync_trace.current.update(lookup_attempted=True, actual_found=pose is not None)
        if (pose is None or msg.header.frame_id.lstrip('/') != 'rplidar_link' or
                not math.isfinite(msg.angle_increment) or msg.angle_increment <= 0):
            self._sync_publish(out)
            return
        if self.execution_state == 'PAUSED_DATA':
            self._last_pause_probe = time.monotonic()
        out.synchronized = True
        out.scan_pose.x, out.scan_pose.y, out.scan_pose.theta = pose.x, pose.y, pose.yaw
        scan = Scan(stamp, msg.angle_min, msg.angle_increment, np.asarray(msg.ranges), msg.range_min, msg.range_max)
        points_indices = scan_points(scan, self.cfg)
        points, _ = points_indices
        out.scan_valid = len(points) >= self.cfg.line_min_points
        out.collision = bool(len(points) and np.any(np.linalg.norm(points, axis=1) < self.cfg.collision_distance))
        q, gaps = heading_segment(scan, self.cfg, points_indices)
        heading_info = robust_heading(q, self.cfg)
        near = q[np.abs(q[:, 0]) <= .10] if q is not None else None
        d = float(np.median(near[:, 1])) if near is not None and len(near) else None
        now = time.monotonic()
        # Raw-beam EDGE is evaluated before a new heading estimate, as in legacy perception.
        edge_fit = None
        if self.heading_world is not None and now-self.heading_time <= self.cfg.heading_freshness_s:
            tangent = line_heading(self.heading_world-pose.yaw)
            if near is not None and len(near):
                d = float(np.median(near @ np.array([-math.sin(tangent), math.cos(tangent)])))
            edge_fit = edge_from_raw_scan(scan, self.cfg, tangent, d, allow_without_lateral=d is None)
        candidate = bool(edge_fit is not None and edge_fit.endpoint is not None and
                         edge_fit.endpoint[0] > self.cfg.edge_forward_min)
        if not candidate and now-self.heading_attempt >= self.cfg.heading_observation_period_s:
            self.heading_attempt = now
            theta = heading_info["heading"]
            self.heading_valid = theta is not None
            if theta is not None:
                self.heading_world = wrap(pose.yaw+theta)
                self.heading_time = now
                self.last_valid_heading_stamp = stamp
        if self.heading_world is not None:
            out.surface_heading = line_heading(self.heading_world-pose.yaw)
            out.heading_valid = self.heading_valid and now-self.heading_time <= self.cfg.heading_freshness_s
        heading_info.update(gaps, scan_stamp_ns=stamp, generation=self.generation,
                            last_valid_heading_scan=self.last_valid_heading_stamp,
                            published_heading_valid=bool(out.heading_valid))
        self.heading_diagnostics.publish(String(data=json.dumps(heading_info)))
        out.lateral_valid = d is not None and math.isfinite(d) and d > 0 and not out.collision
        out.lateral = d if out.lateral_valid else 0.
        out.segment_span = float(np.linalg.norm(q[-1]-q[0])) if q is not None and len(q) else 0.
        out.new_face_valid = bool(out.lateral_valid and out.segment_span >= self.cfg.new_face_min_span_m and
                                  stamp > self.scan_after_generation)
        out.edge_candidate = candidate
        if candidate and out.heading_valid and not out.collision:
            endpoint = pose.world(edge_fit.endpoint+np.array([self.cfg.lidar_x, self.cfg.lidar_y]))
            heading = wrap(pose.yaw+edge_fit.tangent)
            if (self.candidate is None or np.linalg.norm(endpoint-self.candidate) > self.cfg.edge_world_tolerance or
                    abs(wrap(heading-self.candidate_heading)) > math.radians(8)):
                self.candidate = endpoint
                self.candidate_start = np.array([pose.x, pose.y])
                self.candidate_heading = heading
                self.edge_count = 1
            else:
                self.edge_count += 1
            advance = float((np.array([pose.x, pose.y])-self.candidate_start) @ np.array([math.cos(heading), math.sin(heading)]))
            out.edge_confirmed = self.edge_count >= self.cfg.edge_frames and advance >= self.cfg.edge_min_advance
            out.endpoint.x, out.endpoint.y = float(endpoint[0]), float(endpoint[1])
            out.endpoint_valid = True
        else:
            self.candidate = None
            self.edge_count = 0
        self._sync_publish(out)

    def _sync_publish(self, out):
        age = (self.get_clock().now().nanoseconds-_sync_stamp(out))*1e-9
        if not -.02 <= age <= .3:
            if self._sync_trace.current is not None:
                self._sync_trace.current['processing_expired'] = True
            return
        with self._history_lock:
            coherent = self._scan_epoch == self._history_epoch
        if not coherent:
            out.synchronized = False
            out.scan_valid = False
        if self._sync_trace.current is not None:
            self._sync_trace.current.update(published=True, observation_stamp=_sync_stamp(out),
                publish_generation=out.generation, scan_valid=bool(out.scan_valid),
                synchronized=bool(out.synchronized), publish_mono_ns=time.monotonic_ns())
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Perception()
    try:
        rclpy.spin(node, executor=_SyncExecutor())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
