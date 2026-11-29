"""Measure actual Fortress motion, map localization and Nav2 actions in an isolated session."""

import argparse
import gzip
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, OccupancyGrid, Path as ROSPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from maps.verify_nav2 import verify_grid
from maps.site_geometry.grid import OccupancyMap
from scipy.ndimage import distance_transform_edt


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(t):
    return math.atan2(math.sin(t), math.cos(t))


def triple(p):
    return [p.position.x, p.position.y, yaw(p.orientation)]


def poly_distance(xy, origin, size):
    return np.linalg.norm(np.maximum(np.abs(np.asarray(xy) - origin) - size / 2, 0), axis=-1)


class Trial(Node):
    def __init__(self, site, run, out):
        expected_partition = f"washbot_site_{os.getuid()}_{os.environ.get('ROS_DOMAIN_ID')}"
        if (
            os.environ.get("ROS_LOCALHOST_ONLY") != "1"
            or os.environ.get("IGN_PARTITION") != expected_partition
        ):
            raise RuntimeError("Use scripts/site-lab in the independent simulation domain")
        super().__init__(
            "site_acceptance", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.run, self.out = run, out
        self.grid = OccupancyMap.load(site / "occupancy/map.yaml")
        self.meta = yaml.safe_load((site / "metadata.yaml").read_text())["occupancy"]
        self.analysis = json.loads((run / "sim/analysis.json").read_text())
        self.clearance = distance_transform_edt(self.grid.data == 0) * self.grid.resolution
        self.radius = math.hypot(*[s / 2 for s in self.analysis["robot"]["chassis_m"][:2]])
        self.boxes = np.array(
            [
                [
                    *np.fromstring(c.findtext("pose"), sep=" ")[:2],
                    *np.fromstring(c.findtext("geometry/box/size"), sep=" ")[:2],
                ]
                for c in ET.parse(run / "sim/site.sdf").findall(
                    ".//model[@name='archived_occupied']/link/collision"
                )
            ]
        )
        if abs(self.grid.origin[2]) > 1e-8:
            raise ValueError(
                "The acceptance route and ray fixtures are defined for site 20261124_site_v1"
            )
        self.obstacle = np.array([1.15, 0.26, 0.36, 0.40])
        self.spawned = False
        self.tfbuf = Buffer()
        self.listener = TransformListener(self.tfbuf, self)
        self.measurements = {}
        self.counts = {}
        self.time_s = 0.0
        self.contact_count = 0
        self.contact_ongoing = False
        self.no_tf = 0
        self.phase = "readiness"
        self.path = []
        self.prev_time = -1.0
        self.records = []
        self.max_gap = 0.0
        self.trace = gzip.open(out / "telemetry.jsonl.gz", "wt")
        self.status = {"tests": {}, "actions": []}
        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, typ, qos in [
            ("/sim/truth", Odometry, qos_profile_sensor_data),
            ("/scan", LaserScan, qos_profile_sensor_data),
            ("/sim/joints", JointState, qos_profile_sensor_data),
            ("/sim/wheel_odom", Odometry, qos_profile_sensor_data),
            ("/sim/imu", Imu, qos_profile_sensor_data),
            ("/sim/contacts", Contacts, qos_profile_sensor_data),
            ("/map", OccupancyGrid, latched),
            ("/global_costmap/costmap", OccupancyGrid, latched),
            ("/plan", ROSPath, 10),
            ("/odom", Odometry, 10),
        ]:
            self.create_subscription(typ, topic, lambda m, t=topic: self.record(t, m), qos)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.plan = ActionClient(self, ComputePathToPose, "compute_path_to_pose")

    def record(self, t, m):
        self.counts[t] = self.counts.get(t, 0) + 1
        self.measurements[t] = m
        if t == "/sim/contacts":
            hit = bool(m.contacts)
            self.contact_count += int(hit and not self.contact_ongoing)
            self.contact_ongoing = hit
        elif t == "/plan":
            self.path = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
        elif t == "/sim/truth":
            self.time_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if self.time_s - self.prev_time < 0.18:
                return
            xy = triple(m.pose.pose)
            try:
                tr = self.tfbuf.lookup_transform("map", "base_footprint", Time()).transform
                loc = [tr.translation.x, tr.translation.y, yaw(tr.rotation)]
            except TransformException:
                if self.phase != "readiness":
                    self.no_tf += 1
                loc = None
            uv = np.rint(self.grid.map_to_pixel([xy[:2]])[0]).astype(int)
            d_free = 0.0
            if 0 <= uv[0] < self.grid.width and 0 <= uv[1] < self.grid.height:
                d_free = self.clearance[uv[1], uv[0]]
            # Conservative lower bounds, including a cell half-diagonal for
            # raster clearance and a second for rounding the current centre.
            clear = (
                float(poly_distance(xy[:2], self.boxes[:, :2], self.boxes[:, 2:]).min())
                - self.radius
            )
            if self.spawned:
                clear = min(
                    clear,
                    float(poly_distance(xy[:2], self.obstacle[:2], self.obstacle[2:]))
                    - self.radius,
                )
            row = dict(
                t=self.time_s,
                phase=self.phase,
                truth=xy,
                localization=loc,
                path=self.path,
                fixture=self.spawned,
                clearance_lower_m=clear,
                nonfree_clearance_lower_m=d_free
                - self.radius
                - math.sqrt(2) * self.grid.resolution,
            )
            scan = self.measurements.get("/scan")
            if scan:
                row["scan"] = [
                    round(float(x), 3) if math.isfinite(x) else None for x in scan.ranges[::4]
                ]
                row["scan_start_step"] = [scan.angle_min, scan.angle_increment * 4]
            self.trace.write(json.dumps(row, separators=(",", ":")) + "\n")
            self.records.append((self.time_s, xy, loc, clear, row["nonfree_clearance_lower_m"]))
            if self.prev_time >= 0:
                self.max_gap = max(self.max_gap, self.time_s - self.prev_time)
            self.prev_time = self.time_s

    def wait(self, predicate, wall_timeout):
        deadline = time.monotonic() + wall_timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{self.phase} exceeded {wall_timeout} wall seconds")
            rclpy.spin_once(self, timeout_sec=0.08)

    def seconds(self, sim):
        until = self.time_s + sim
        self.wait(lambda: self.time_s >= until, sim * 4 + 10)

    def check(self, name, passed, **evidence):
        self.status["tests"][name] = {"status": "PASS" if passed else "FAIL", **evidence}
        self.flush()
        print(name, self.status["tests"][name], flush=True)

    def flush(self):
        (self.out / "navigation.json").write_text(json.dumps(self.status, indent=2) + "\n")

    def probe_scan(self):
        scan = self.measurements["/scan"]
        x, y, a = triple(self.measurements["/sim/truth"].pose.pose)
        robot = self.analysis["robot"]
        dx, dy, _ = robot["laser_world_at_spawn_m"]
        origin = [x + dx * math.cos(a) - dy * math.sin(a), y + dx * math.sin(a) + dy * math.cos(a)]
        angles = (
            a
            + robot["laser_yaw_rad"]
            + scan.angle_min
            + np.arange(len(scan.ranges)) * scan.angle_increment
        )
        directions = np.stack([np.cos(angles), np.sin(angles)], axis=1)
        boxes = np.row_stack([self.boxes, self.obstacle]) if self.spawned else self.boxes
        with np.errstate(divide="ignore"):
            lo = (boxes[None, :, :2] - boxes[None, :, 2:] / 2 - origin) / directions[:, None, :]
            hi = (boxes[None, :, :2] + boxes[None, :, 2:] / 2 - origin) / directions[:, None, :]
        enter = np.minimum(lo, hi).max(axis=2)
        leave = np.maximum(lo, hi).min(axis=2)
        predicted = np.where((leave >= enter) & (enter > 0), enter, np.inf).min(axis=1)
        seen = np.array(scan.ranges)
        both = np.isfinite(seen) & (predicted < scan.range_max)
        delta = np.abs(seen[both] - predicted[both])
        return dict(
            finite_matches=int(both.sum()),
            beams=len(seen),
            frame=scan.header.frame_id,
            hit_miss_agreement=float(
                np.mean(
                    (np.isfinite(seen) & (seen < scan.range_max)) == (predicted < scan.range_max)
                )
            ),
            range_p95_error_m=float(np.percentile(delta, 95)) if len(delta) else None,
        )

    def motion(self, label, v, w, duration):
        self.phase = label
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        start = triple(self.measurements["/sim/truth"].pose.pose)
        j0 = np.array(self.measurements["/sim/joints"].position)
        until = self.time_s + duration
        while self.time_s < until:
            self.command.publish(msg)
            self.seconds(0.10)
        self.command.publish(Twist())
        self.seconds(0.6)
        end = triple(self.measurements["/sim/truth"].pose.pose)
        length = (end[0] - start[0]) * math.cos(start[2]) + (end[1] - start[1]) * math.sin(start[2])
        angle = wrap(end[2] - start[2])
        wheels = np.array(self.measurements["/sim/joints"].position) - j0
        ok = length * np.sign(v) > 0.09 if v else angle * np.sign(w) > 0.25
        self.check(
            label,
            bool(ok and np.all(np.abs(wheels) > 0.4)),
            forward_m=length,
            delta_yaw_rad=angle,
            wheel_travel_rad=wheels.tolist(),
        )

    def target(self, goal):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = map(float, goal[:2])
        p.pose.orientation.z, p.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        return p

    def request(self, client, goal, timeout):
        f = client.send_goal_async(goal)
        self.wait(f.done, 8)
        handle = f.result()
        if not handle.accepted:
            return 0, None
        future = handle.get_result_async()
        try:
            self.wait(future.done, timeout)
        except TimeoutError:
            cancel = handle.cancel_goal_async()
            self.wait(cancel.done, 5)
            self.wait(future.done, 8)
            raise
        result = future.result()
        return result.status, result.result

    def navigate(self, label, goal, expect_success=True):
        self.phase = label
        i = len(self.records)
        contacts = self.contact_count
        req = NavigateToPose.Goal()
        req.pose = self.target(goal)
        if not expect_success:
            # Normal Nav2 planner/controller BT; an impossible request need not
            # run recovery spins to verify the terminal failure propagation.
            req.behavior_tree = str(
                Path(get_package_share_directory("nav2_bt_navigator"))
                / "behavior_trees/navigate_w_replanning_time.xml"
            )
        code, _ = self.request(self.nav, req, 160)
        self.seconds(0.6)
        sample = self.records[i:]
        poses = np.array([row[1] for row in sample])
        end = triple(self.measurements["/sim/truth"].pose.pose)
        err = math.dist(end[:2], goal[:2])
        ang = abs(wrap(end[2] - goal[2]))
        n_contacts = self.contact_count - contacts
        length = (
            float(np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1).sum())
            if len(poses) > 1
            else 0.0
        )
        # 0.15 m/rad controller tolerance plus one cell / small AMCL uncertainty.
        passed = code == 4 and err <= 0.22 and ang <= 0.22 if expect_success else code == 6
        min_known = min(row[4] for row in sample)
        evidence = dict(
            goal=goal,
            action_status=code,
            truth_end=end,
            position_error_m=err,
            yaw_error_rad=ang,
            trace_length_m=length,
            min_clearance_lower_m=min(row[3] for row in sample),
            min_known_clearance_lower_m=min_known,
            contact_events=n_contacts,
        )
        self.status["actions"].append(
            dict(name=label, expected_reachable=expect_success, **evidence)
        )
        self.check(label, passed and n_contacts == 0 and min_known >= 0, **evidence)

    def fixture(self, add):
        name = "sim_test_obstacle"
        if add:
            x, y, w, h = self.obstacle
            xml = f'<sdf version="1.8"><model name="{name}"><static>true</static><pose>{x} {y} .32 0 0 0</pose><link name="box">'
            for tag in ["collision", "visual"]:
                xml += (
                    f'<{tag} name="{tag}"><geometry><box><size>{w} {h} .64</size></box></geometry>'
                )
                if tag == "visual":
                    xml += "<material><ambient>1 .39 .07 1</ambient><diffuse>1 .39 .07 1</diffuse></material>"
                xml += f"</{tag}>"
            path = self.out / "test_fixture.sdf"
            path.write_text(xml + "</link></model></sdf>")
            service, typ, request = "create", "EntityFactory", f'sdf_filename: "{path.resolve()}"'
        else:
            service, typ, request = "remove", "Entity", f'name: "{name}", type: MODEL'
        result = subprocess.run(
            [
                "ign",
                "service",
                "-s",
                "/world/washbot_site/" + service,
                "--reqtype",
                "ignition.msgs." + typ,
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "4000",
                "--req",
                request,
            ],
            capture_output=True,
            text=True,
            timeout=7,
            check=True,
        )
        if "data: true" not in result.stdout:
            raise RuntimeError(f"fixture {service}: {result.stdout} {result.stderr}")
        self.spawned = add

    def execute(self, duration):
        self.wait(
            lambda: all(
                t in self.measurements
                for t in [
                    "/sim/truth",
                    "/sim/imu",
                    "/sim/wheel_odom",
                    "/scan",
                    "/odom",
                    "/map",
                    "/sim/joints",
                    "/global_costmap/costmap",
                ]
            )
            and self.nav.server_is_ready()
            and self.plan.server_is_ready()
            and self.tfbuf.can_transform("map", "base_link", Time()),
            35,
        )
        sim0 = self.time_s
        wall0 = time.monotonic()
        self.seconds(1.0)
        verify_grid(self.measurements["/map"], self.meta)
        self.check(
            "T03_T04",
            self.analysis["laser_slice_mismatch_cells"] == 0,
            live_map_cells=len(self.measurements["/map"].data),
            collision_boxes=self.analysis["collision_boxes"],
        )
        metrics = self.probe_scan()
        self.check(
            "T06_laser",
            metrics["finite_matches"] > 90
            and metrics["hit_miss_agreement"] > 0.93
            and metrics["range_p95_error_m"] < 0.10
            and metrics["frame"] == "rplidar_link",
            **metrics,
        )
        self.motion("forward", 0.14, 0.0, 1.3)
        self.motion("reverse", -0.14, 0.0, 1.3)
        self.motion("turn", 0.0, 0.40, 1.1)
        self.motion("turn_back", 0.0, -0.40, 1.1)
        p0 = triple(self.measurements["/sim/truth"].pose.pose)
        self.seconds(1.0)
        p1 = triple(self.measurements["/sim/truth"].pose.pose)
        self.check(
            "stop",
            math.dist(p1, p0) < 0.01,
            stationary_drift_m=math.dist(p1[:2], p0[:2]),
            stationary_drift_rad=abs(wrap(p1[2] - p0[2])),
        )
        self.navigate("single_point", [1.2, 0.30, 0])
        self.navigate("sequence_1", [2.65, 0.70, 0.25])
        self.navigate("sequence_2", [1.1, 0.95, math.pi])
        self.navigate("return_to_start", [0.0, 0.0, 0.0])
        goal = [2.45, 0.55, 0.05]
        baseline = ComputePathToPose.Goal()
        baseline.goal = self.target(goal)
        status, res = self.request(self.plan, baseline, 15)
        if status != 4 or not res.path.poses:
            raise RuntimeError("Missing unobstructed reference plan")
        planned = np.array([[p.pose.position.x, p.pose.position.y] for p in res.path.poses])
        crossing = float(poly_distance(planned, self.obstacle[:2], self.obstacle[2:]).min())
        self.fixture(True)
        self.seconds(2.0)
        scan = self.probe_scan()
        costmap = self.measurements["/global_costmap/costmap"]
        c = costmap.info
        ix = int((self.obstacle[0] - c.origin.position.x) / c.resolution)
        iy = int((self.obstacle[1] - c.origin.position.y) / c.resolution)
        window = np.array(costmap.data).reshape(c.height, c.width)[iy - 4 : iy + 5, ix - 4 : ix + 5]
        self.check(
            "fixture_detected",
            crossing < 0.03 and int(window.max()) == 100 and scan["hit_miss_agreement"] > 0.9,
            unobstructed_path_distance_to_test_box_m=crossing,
            marked_costmap_max=int(window.max()),
            scan=scan,
        )
        self.navigate("obstacle_detour", goal)
        self.fixture(False)
        for layer in ["global", "local"]:
            client = self.create_client(
                ClearEntireCostmap, f"/{layer}_costmap/clear_entirely_{layer}_costmap"
            )
            f = client.call_async(ClearEntireCostmap.Request())
            self.wait(f.done, 8)
        self.navigate("unreachable", [-4.0, -3.9, 0.0], False)
        self.navigate("final_return", [0.0, 0.0, 0.0])
        self.phase = "continuous_monitor"
        self.wait(lambda: self.time_s >= sim0 + duration, max(duration * 4, 60))
        elapsed = self.time_s - sim0
        wall = time.monotonic() - wall0
        self.check(
            "continuous",
            elapsed >= duration and self.no_tf == 0 and self.max_gap < 1.0,
            sim_s=elapsed,
            wall_s=wall,
            rtf=elapsed / wall,
            largest_sample_gap_sim_s=self.max_gap,
            missing_pose_samples=self.no_tf,
            topic_counts=self.counts,
        )
        active = [r for r in self.records if r[2] is not None]
        errors = np.array(
            [[math.dist(r[1][:2], r[2][:2]), abs(wrap(r[1][2] - r[2][2]))] for r in active]
        )
        self.status.update(
            localization_p95_xy_m_yaw_rad=np.percentile(errors, 95, axis=0).tolist(),
            contact_events=self.contact_count,
            minimum_clearance_lower_m=min(r[3] for r in active),
            total_trace_length_m=sum(
                math.dist(a[1][:2], b[1][:2]) for a, b in zip(active, active[1:])
            ),
        )
        self.flush()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", required=True, type=Path)
    p.add_argument("--run", required=True, type=Path)
    p.add_argument("--duration", type=float, default=600.0)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    out = args.out or args.run / "validation"
    out.mkdir(exist_ok=True, parents=True)
    rclpy.init()
    n = Trial(args.site, args.run, out)
    try:
        n.execute(args.duration)
    finally:
        if n.spawned:
            n.fixture(False)
        n.trace.close()
        n.destroy_node()
        rclpy.shutdown()
    from check_tf import check
    from measure_clearance import report

    check(args.site, out)
    report(args.run / "sim", out)
    return int(any(t["status"] != "PASS" for t in n.status["tests"].values()))


if __name__ == "__main__":
    sys.exit(main())
