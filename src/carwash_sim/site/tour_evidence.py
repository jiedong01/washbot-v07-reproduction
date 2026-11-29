"""Independent Gazebo trajectory, contact and stationary-interval evidence."""

import gzip
import json
import math
from contextlib import contextmanager
from threading import Event, Thread
import time

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts

from maps.site_vehicle.inputs import put_json
from maps.site_vehicle.tour_layout import SweptClearance
from workpoint_tour import DURATION_NS, pose_tuple, stamp_ns, twist_speed


@contextmanager
def record_desktop(path):
    import cv2
    import numpy as np
    from PIL import ImageGrab

    # Grab once in the caller so unavailable X11 or codecs fail explicitly.
    frame = ImageGrab.grab()
    width, height = frame.width // 2 * 2, frame.height // 2 * 2
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 12, (width, height))
    if not writer.isOpened():
        raise RuntimeError(f"Unable to record desktop to {path}")
    stop = Event()
    errors = []

    def capture():
        while not stop.is_set():
            started = time.monotonic()
            try:
                frame = np.asarray(ImageGrab.grab())[:height, :width]
                writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            except (OSError, cv2.error) as error:
                errors.append(error)
                return
            stop.wait(max(0, 1/12 - (time.monotonic()-started)))

    # Release after completion even if the interactive Gazebo window stays open.
    def save():
        try:
            capture()
        finally:
            writer.release()

    thread = Thread(target=save, daemon=True)
    thread.start()
    try:
        yield stop
    finally:
        stop.set()
        thread.join()
        if errors:
            raise RuntimeError(f"Desktop recording failed: {errors[0]}")


class TourEvidence:
    def __init__(self, node, folder):
        self.node = node
        self.folder = folder
        self.latest_truth = None
        self.truth = []
        self.odometry = []
        self.contacts = []
        self.last_contact_ns = {}
        self.contact_messages = 0
        self.recording = True
        node.create_subscription(Odometry, "/sim/truth", self.record_truth, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self.record_odom, 10)
        node.create_subscription(Contacts, "/sim/contacts", self.record_contacts, qos_profile_sensor_data)

    def record_truth(self, message):
        if not self.recording:
            return
        speed, angular = twist_speed(message)
        self.latest_truth = dict(stamp_ns=stamp_ns(message.header.stamp),
                                 pose=pose_tuple(message.pose.pose),
                                 speed_m_s=speed, angular_rad_s=angular)
        self.truth.append(self.latest_truth)

    def record_odom(self, message):
        if not self.recording:
            return
        speed, angular = twist_speed(message)
        self.odometry.append(dict(stamp_ns=stamp_ns(message.header.stamp),
                                  speed_m_s=speed, angular_rad_s=angular))

    def record_contacts(self, message):
        if not self.recording:
            return
        self.contact_messages += 1
        now = self.node.get_clock().now().nanoseconds
        for collision in message.contacts:
            pair = tuple(sorted((collision.collision1.name, collision.collision2.name)))
            floor = any("sim_support_floor" in name for name in pair)
            body = any("body_collision" in name for name in pair)
            if floor and not body:
                continue
            previous = self.last_contact_ns.get(pair)
            if previous is None or now - previous > 200_000_000:
                self.contacts.append(dict(stamp_ns=now, pair=pair))
            self.last_contact_ns[pair] = now

    def save(self, tour, reference):
        """Score actual motion independently of success reported by the action server."""
        self.recording = False
        end = tour.finished_ns or tour.now_ns()
        start = tour.started_ns or end
        physical = [row for row in self.truth if start <= row["stamp_ns"] <= end]
        polygons = [obstacle["corners_m"] for obstacle in reference["obstacles"]]
        if reference["vehicle"] is not None:
            polygons.append(reference["vehicle"]["corners_m"])
        clearance = SweptClearance(tour.grid, tour.footprint, tour.padding, polygons)
        trace_xy = [row["pose"][:2] for row in physical]
        gap = clearance.path_gap(trace_xy) if trace_xy else None
        length = sum(math.dist(a, b) for a, b in zip(trace_xy, trace_xy[1:]))
        stops = []
        for index, stop in enumerate(tour.stops):
            row = dict(stop)
            target = row["target_pose"]
            if row.get("arrival_truth") is not None:
                x, y, yaw = row["arrival_truth"]["pose"]
                row.update(
                    position_error_m=math.hypot(x-target["x"], y-target["y"]),
                    yaw_error_rad=abs(math.remainder(yaw-target["yaw"], 2*math.pi)),
                    navigation_s=(row["arrived_ns"] - row["sent_ns"]) / 1e9,
                )
            if "dwell_end_ns" in row:
                begin, finish = row["dwell_start_ns"], row["dwell_end_ns"]
                settled = [p for p in physical if begin <= p["stamp_ns"] <= finish]
                next_sent = tour.stops[index+1]["sent_ns"] if index+1 < len(tour.stops) else None
                displacement = (
                    max(math.dist(settled[0]["pose"][:2], p["pose"][:2]) for p in settled)
                    if settled else None
                )
                angular_drift = max(
                    abs(math.remainder(p["pose"][2] - settled[0]["pose"][2], 2*math.pi))
                    for p in settled
                ) if settled else None
                gaps = [b["stamp_ns"] - a["stamp_ns"] for a, b in zip(settled, settled[1:])]
                covered = bool(
                    settled and settled[0]["stamp_ns"] - begin <= 100_000_000
                    and finish - settled[-1]["stamp_ns"] <= 100_000_000
                    and gaps and 0 < min(gaps) <= max(gaps) <= 150_000_000
                )
                row.update(
                    dwell_s=(finish-begin) / 1e9, dwell_truth_samples=len(settled),
                    dwell_truth_displacement_m=displacement, next_goal_sent_ns=next_sent,
                    dwell_truth_yaw_drift_rad=angular_drift,
                    dwell_pass=bool(covered and finish-begin >= DURATION_NS
                                    and displacement <= 0.06 and angular_drift <= 0.15
                                    and (next_sent is None or next_sent >= finish)),
                )
            stops.append(row)
        contacts = [row for row in self.contacts if start <= row["stamp_ns"] <= end]
        contact_publishers = self.node.count_publishers("/sim/contacts")
        positions_ok = len(stops) >= 6 and all(
            stop.get("position_error_m", math.inf) <= 0.22
            and stop.get("yaw_error_rad", math.inf) <= 0.22
            and abs(stop["arrival_truth"]["stamp_ns"] - stop["arrived_ns"]) <= 250_000_000
            for stop in stops
        )
        dwell_pass = sum(stop.get("dwell_pass", False) for stop in stops)
        pass_run = bool(
            tour.status == "completed" and dwell_pass == 6 and positions_ok
            and contact_publishers and not contacts and gap is not None and gap > 0 and length > 0
        )
        result = dict(
            status="PASS" if pass_run else "FAIL", execution_state=tour.status, reason=tour.reason,
            order=tour.order, planned_paths=tour.routes, stops=stops,
            trajectory_samples=len(physical), trajectory_length_m=length,
            min_swept_clearance_lower_m=gap, contact_events=len(contacts),
            contact_stream_publishers=contact_publishers, contact_messages=self.contact_messages,
            accepted_dwells=dwell_pass, arrival_poses_pass=positions_ok,
            elapsed_sim_s=(end-start)/1e9, started_ns=start, finished_ns=end,
        )
        with gzip.open(self.folder / "telemetry.jsonl.gz", "wt") as trace:
            for label, rows in (("truth", self.truth), ("odometry", self.odometry), ("contact", self.contacts)):
                for row in rows:
                    trace.write(json.dumps(dict(topic=label, **row), separators=(",", ":")) + "\n")
        put_json(self.folder / "tour-result.json", result)
        return result
