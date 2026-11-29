"""Passive Mode48.1 timing evidence. No ROS dependency or control decisions."""
from collections import deque
from functools import wraps
import json
import math
import os
from pathlib import Path
import threading
import time


class TimingRecorder:
    def __init__(self, seconds=5.0, directory='/tmp'):
        self.seconds = seconds
        self.directory = Path(directory)
        self.samples = {k: deque(maxlen=12000) for k in ('odom', 'scan', 'callbacks')}
        self.previous = {}
        self.entries = {}
        self.trigger = None
        self.dump_started = False
        self.dump_path = None
        self.dump_error = None
        self.worker = None
        self.errors = 0
        self.clock_metadata = {}

    def new_session(self):
        self.trigger = None
        self.dump_started = False
        self.dump_path = None
        self.dump_error = None

    def append(self, kind, row):
        queue = self.samples[kind]
        queue.append(row)
        cutoff = row['steady_time'] - self.seconds
        while queue and queue[0]['steady_time'] < cutoff:
            queue.popleft()
        return row

    def header(self, kind, message, ros_ns, steady, state, timeout):
        stamp = message.header.stamp.sec*1000000000 + message.header.stamp.nanosec
        prev = self.previous.get(kind)
        entry = self.entries.get('_on_'+kind, (steady, ros_ns, state))
        row = dict(header_stamp=stamp, callback_receive_ros_time=entry[1],
                   callback_receive_steady_time=entry[0], steady_time=steady,
                   check_ros_time=ros_ns, header_age_ms=(ros_ns-stamp)/1e6,
                   callback_entry_header_age_ms=(entry[1]-stamp)/1e6,
                   callback_to_check_ms=(steady-entry[0])*1000,
                   callback_interval_ms=(entry[0]-prev[0])*1000 if prev else None,
                   header_stamp_delta_ms=(stamp-prev[1])/1e6 if prev else None,
                   ros_vs_steady_delta_ms=((entry[1]-prev[2])/1e6-(entry[0]-prev[0])*1000) if prev else None,
                   controller_state=state)
        self.previous[kind] = (entry[0], stamp, entry[1])
        if kind == 'odom':
            p, q = message.pose.pose.position, message.pose.pose.orientation
            row.update(x=p.x, y=p.y, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        self.append(kind, row)
        age = (ros_ns-stamp)*1e-9
        if kind == 'odom' and (not math.isfinite(age) or age < -.02 or age > timeout) and self.trigger is None:
            self.trigger = dict(trigger_now=ros_ns, trigger_steady_time=steady,
                                trigger_odom_stamp=stamp, trigger_header_age_ms=row['header_age_ms'],
                                trigger_receive_delay=row['callback_entry_header_age_ms'],
                                receive_delay_definition='callback entry ROS time minus header stamp; not DDS/network-only delay',
                                dds_receive_time=None, executor_queue_delay_ms=None,
                                controller_state=state, past_threshold_ms=timeout*1000,
                                future_threshold_ms=20., failure_direction='future' if age < -.02 else 'past')

    def sync(self, stamp, history, matched, duration_ms):
        if not self.samples['scan'] or self.samples['scan'][-1]['header_stamp'] != stamp:
            return
        times = [item[0] for item in history]
        nearest = min(times, key=lambda t: abs(t-stamp)) if times else None
        before = max((t for t in times if t <= stamp), default=None)
        after = min((t for t in times if t >= stamp), default=None)
        # Interpolation uses two stamps, not an invented single matched timestamp.
        self.samples['scan'][-1].update(sync_matched=matched, nearest_odom_stamp=nearest,
            scan_odom_nearest_delta_ms=(nearest-stamp)/1e6 if nearest is not None else None,
            bracket_odom_stamps=[before, after], history_size=len(times),
            history_oldest=times[0] if times else None, history_newest=times[-1] if times else None,
            sync_lookup_duration_ms=duration_ms)

    def finished(self, name, start, ros_ns, state_before, state_after):
        now = time.monotonic()
        prev = self.previous.get(name)
        self.previous[name] = start
        self.append('callbacks', dict(callback=name, steady_time=now, start_steady_time=start,
            start_ros_time=ros_ns, duration_ms=(now-start)*1000,
            interval_ms=(start-prev)*1000 if prev is not None else None,
            controller_state=state_before, state_after=state_after))

    def dump(self, state_after):
        if self.trigger is None or self.dump_started:
            return
        self.dump_started = True
        cutoff = self.trigger['trigger_steady_time']-self.seconds
        payload = dict(self.trigger, state_after_safety=state_after, diagnostic_errors=self.errors,
            clock=dict(self.clock_metadata),
            samples={k: [dict(row) for row in rows if row['steady_time'] >= cutoff]
                     for k, rows in self.samples.items()})
        self.dump_path = str(self.directory / ('mode48_1_odom_age_failure_%d_%d.json' %
                                              (self.trigger['trigger_now'], os.getpid())))
        path = self.dump_path
        def write():
            try:
                # Exclusive creation: never overwrite another run's evidence.
                with open(path, 'x', encoding='utf-8') as f:
                    json.dump(payload, f, ensure_ascii=False, allow_nan=True)
            except Exception as error:
                self.dump_error = str(error)
        self.worker = threading.Thread(target=write, name='mode481_timing_dump', daemon=True)
        self.worker.start()


def state_of(node):
    geometry = getattr(node, 'geometry', None)
    return getattr(geometry, 'state', 'INITIALIZING')


def diagnostic(node, method, *args):
    """Instrumentation must never interrupt original safety or control flow."""
    recorder = getattr(node, '_timing', None)
    if recorder is not None:
        try:
            return getattr(recorder, method)(*args)
        except Exception:
            recorder.errors += 1


def profiled(method):
    @wraps(method)
    def wrapper(self, *args, **kwargs):
        recorder = getattr(self, '_timing', None)
        if recorder is None:
            return method(self, *args, **kwargs)
        start = time.monotonic()
        state = state_of(self)
        try:
            ros_ns = self.get_clock().now().nanoseconds
            recorder.entries[method.__name__] = (start, ros_ns, state)
        except Exception:
            ros_ns = None
        try:
            return method(self, *args, **kwargs)
        finally:
            diagnostic(self, 'finished', method.__name__, start, ros_ns, state, state_of(self))
            # Original callback (including STOP/latch) completes before snapshot/IO.
            diagnostic(self, 'dump', state_of(self))
    return wrapper
