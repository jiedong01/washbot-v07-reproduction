"""Plan and execute one six-stop Gazebo tour using Nav2 and timestamped odometry."""

import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import TransformException

from maps.site_vehicle.tour_layout import POINT_IDS, SweptClearance, best_order, tour_parameters


DWELL_SECONDS = tour_parameters()["dwell_seconds"]
DURATION_NS = int(DWELL_SECONDS * 1e9)


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def pose_tuple(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return [pose.position.x, pose.position.y, yaw]


def twist_speed(odom):
    twist = odom.twist.twist
    return math.hypot(twist.linear.x, twist.linear.y), abs(twist.angular.z)


def stopped(odom):
    speed, angular = twist_speed(odom)
    return speed <= 0.02 and angular <= 0.05


def matching_pose(target, other):
    return other is not None and (
        math.hypot(target["x"] - other["x"], target["y"] - other["y"]) < 0.10
        and abs(math.remainder(target["yaw"] - other["yaw"], 2 * math.pi)) < 0.15
    )


class WorkpointTour:
    def __init__(self, node, grid, footprint, padding, evidence, final_pose=None, *,
                 home=None, return_home=False, visit_order=None):
        self.node = node
        self.grid = grid
        self.footprint = footprint
        self.padding = padding
        self.evidence = evidence
        self.planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        self.navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        self.nav_state = node.create_client(GetState, "/bt_navigator/get_state")
        if return_home and home is None:
            raise ValueError("Returning HOME requires the starting pose")
        self.final_id = "HOME" if return_home else "final"
        terminal_pose = home if return_home else final_pose
        self.final_pose = dict(zip(("x", "y", "yaw"), terminal_pose)) if terminal_pose is not None else None
        self.home_m = list(home[:2]) if home is not None else None
        self.visit_order = tuple(visit_order) if visit_order is not None else None
        if self.visit_order is not None and (
            len(self.visit_order) != len(POINT_IDS) or set(self.visit_order) != set(POINT_IDS)
        ):
            raise ValueError("Workpoint visit order must list each of the six workpoints once")
        self.initial_path_m = []
        self.active_path_m = None
        self.targets = {}
        self.order = []
        self.routes = {}
        self.stops = []
        self.latest = {}
        self.status = "observing"
        self.reason = None
        self.goal_id = None
        self.future = None
        self.handle = None
        self.deadline = None
        self.dwell_since_ns = None
        self.last_odom_ns = None
        self.started_ns = None
        self.finished_ns = None
        self.first_scan_ns = None
        self.cancel_reason = None
        self.node.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.node.create_subscription(Path, "/workpoint_candidate_plan", self.on_plan, 10)
        self.node.create_timer(0.05, self.advance)

    @property
    def terminal(self):
        return self.status in ("completed", "failed")

    def now_ns(self):
        return self.node.get_clock().now().nanoseconds

    def update(self, status, reason=None):
        self.status, self.reason = status, reason
        if self.terminal:
            self.finished_ns = self.now_ns()
        self.node.get_logger().info(
            f"Workpoint tour: {status} {self.goal_id or ''} {reason or ''}".strip()
        )

    def wait(self, condition, seconds, label):
        end = time.monotonic() + seconds
        while rclpy.ok() and not condition():
            if time.monotonic() >= end:
                raise TimeoutError(label)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def ready(self):
        self.wait(self.nav_state.service_is_ready, 20, "Nav2 lifecycle state unavailable")
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            future = self.nav_state.call_async(GetState.Request())
            self.wait(future.done, 5, "Nav2 lifecycle state request timed out")
            if future.result().current_state.id == 3:
                return
            # Give the prior lifecycle transition an opportunity to complete.
            rclpy.spin_once(self.node, timeout_sec=0.1)
            time.sleep(0.1)
        raise TimeoutError("bt_navigator never became active")

    def pose(self, target):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(target["x"])
        pose.pose.position.y = float(target["y"])
        pose.pose.orientation.z = math.sin(target["yaw"] / 2)
        pose.pose.orientation.w = math.cos(target["yaw"] / 2)
        return pose

    def query(self, origin, destination, clearance):
        goal = ComputePathToPose.Goal()
        goal.goal = self.pose(self.targets[destination])
        goal.planner_id = "GridBased"
        if origin != "@start":
            goal.use_start = True
            goal.start = self.pose(self.targets[origin])
        future = self.planner.send_goal_async(goal)
        self.wait(future.done, 8, f"Planner request timed out: {origin} → {destination}")
        handle = future.result()
        if not handle.accepted:
            return {"status": "rejected"}
        future = handle.get_result_async()
        try:
            self.wait(future.done, 8, f"Planner result timed out: {origin} → {destination}")
        except TimeoutError:
            handle.cancel_goal_async()
            raise
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            return {"status": "no_path", "action_status": result.status}
        path = [pose_tuple(p.pose)[:2] for p in result.result.path.poses]
        # Include exact endpoint and allow a full turn at every sampled XY.
        target = self.targets[destination]
        path.append([target["x"], target["y"]])
        if origin == "@start":
            tf = self.node.buffer.lookup_transform("map", "base_footprint", Time())
            path.insert(0, [tf.transform.translation.x, tf.transform.translation.y])
        else:
            start = self.targets[origin]
            path.insert(0, [start["x"], start["y"]])
        gap = clearance.path_gap(path)
        return dict(
            status="valid" if gap > 0 else "insufficient_swept_clearance",
            length_m=sum(math.dist(a, b) for a, b in zip(path, path[1:])),
            clearance_lower_m=gap, path_m=path,
        )

    def observe(self, packet):
        self.latest = {
            p["id"]: p["target_pose"] for p in packet["workpoints"] if p["status"] == "valid"
        }
        if self.status != "observing":
            return
        if self.first_scan_ns is None:
            self.first_scan_ns = self.now_ns()
        if set(self.latest) != set(POINT_IDS):
            if self.now_ns() - self.first_scan_ns >= 5e9:
                details = ", ".join(f"{p['id']}={p['status']}" for p in packet["workpoints"])
                cause = details or packet.get("perception_error") or "no vehicle"
                self.update("failed", f"six valid points required ({cause})")
            return
        self.targets = dict(self.latest)
        terminal = self.final_id if self.final_pose is not None else None
        if terminal:
            self.targets[terminal] = self.final_pose
        polygons = [packet["vehicle"]["corners_m"]] + [
            obstacle["corners_m"] for obstacle in packet.get("independent_obstacles", [])
        ]
        clearance = SweptClearance(self.grid, self.footprint, self.padding, polygons)
        terminal_legs = (terminal,) if terminal else ()
        if self.visit_order is not None:
            route = (*self.visit_order, *terminal_legs)
            legs = zip(("@start", *route), route)
        else:
            legs = (
                (origin, destination)
                for origin in ("@start", *POINT_IDS)
                for destination in (*POINT_IDS, *terminal_legs)
                if origin != destination and (origin != "@start" or destination != terminal)
            )
        self.started_ns = self.now_ns()
        self.update("planning")
        try:
            self.ready()
            self.wait(
                lambda: self.planner.server_is_ready() and self.navigator.server_is_ready(),
                10, "Nav2 action unavailable",
            )
            costs = {}
            for origin, destination in legs:
                result = self.query(origin, destination, clearance)
                self.routes[f"{origin}→{destination}"] = result
                if result["status"] == "valid":
                    costs[(origin, destination)] = result["length_m"]
                elif self.visit_order is not None:
                    self.update("failed", f"{origin} → {destination}: {result['status']}")
                    return
        except (TimeoutError, TransformException) as error:
            self.update("failed", str(error))
            return
        if self.visit_order is None:
            order = best_order(POINT_IDS, costs, terminal=terminal)
            if not order:
                self.update("failed", "no complete Nav2 order with positive swept clearance")
                return
            route = (*order, *terminal_legs)
        self.order = list(route)
        for start, end in zip(("@start", *self.order), self.order):
            self.initial_path_m.extend(self.routes[f"{start}→{end}"]["path_m"])
        self.send_next()

    def on_odom(self, odom):
        stamp = stamp_ns(odom.header.stamp)
        continuous = self.last_odom_ns is not None and 0 < stamp - self.last_odom_ns <= 500_000_000
        self.last_odom_ns = stamp
        if self.status != "dwell" or not stopped(odom):
            self.dwell_since_ns = None
        elif not continuous or self.dwell_since_ns is None:
            self.dwell_since_ns = stamp

    def on_plan(self, path):
        if self.status not in ("dispatching", "navigating") or not path.poses:
            return
        if stamp_ns(path.header.stamp) < self.stops[-1]["sent_ns"]:
            return
        x, y, yaw = pose_tuple(path.poses[-1].pose)
        if matching_pose(self.targets[self.goal_id], dict(x=x, y=y, yaw=yaw)):
            self.active_path_m = [[p.pose.position.x, p.pose.position.y] for p in path.poses]

    def send_next(self):
        if len(self.stops) == len(self.order):
            self.update("completed")
            return
        self.goal_id = self.order[len(self.stops)]
        target = self.targets[self.goal_id]
        if self.goal_id in POINT_IDS and not matching_pose(target, self.latest.get(self.goal_id)):
            self.update("failed", "target geometry changed before dispatch")
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(target)
        self.active_path_m = None
        self.stops.append(dict(id=self.goal_id, target_pose=target, sent_ns=self.now_ns(), status="navigating"))
        self.future = self.navigator.send_goal_async(goal)
        self.deadline = time.monotonic() + 8
        self.update("dispatching")

    def advance(self):
        if self.status not in ("dispatching", "navigating", "canceling", "dwell"):
            return
        stop = self.stops[-1]
        if self.status == "dwell":
            if self.goal_id in POINT_IDS and not matching_pose(stop["target_pose"], self.latest.get(self.goal_id)):
                stop["status"] = "failed"
                self.update("failed", "target geometry changed during dwell")
                return
            if self.dwell_since_ns is not None and self.last_odom_ns - self.dwell_since_ns >= DURATION_NS:
                stop.update(dwell_start_ns=self.dwell_since_ns, dwell_end_ns=self.last_odom_ns,
                            status="completed")
                self.send_next()
                return
            if time.monotonic() >= self.deadline:
                stop["status"] = "failed"
                self.update("failed", f"stationary odometry did not establish a {DWELL_SECONDS:g}-second dwell")
            return
        if self.future.done():
            result = self.future.result()
            if self.status == "dispatching":
                if result.accepted:
                    self.handle = result
                    self.future = result.get_result_async()
                    self.deadline = time.monotonic() + 160
                    self.update("navigating")
                else:
                    stop["status"] = "failed"
                    self.update("failed", "NavigateToPose rejected goal")
                return
            stop["nav_action_status"] = result.status
            if self.status == "canceling" or result.status != GoalStatus.STATUS_SUCCEEDED:
                stop["status"] = "failed"
                self.update("failed", self.cancel_reason or f"Nav2 terminal status {result.status}")
                return
            stop.update(arrived_ns=self.now_ns(), arrival_truth=self.evidence.latest_truth)
            if self.goal_id not in POINT_IDS:
                stop["status"] = "completed"
                self.send_next()
                return
            self.dwell_since_ns = None
            self.deadline = time.monotonic() + 25
            stop["status"] = "dwell"
            self.update("dwell")
            return
        if self.status == "navigating":
            self.cancel_reason = None
            if self.goal_id in POINT_IDS and not matching_pose(stop["target_pose"], self.latest.get(self.goal_id)):
                self.cancel_reason = "target became blocked or moved"
            elif time.monotonic() >= self.deadline:
                self.cancel_reason = "NavigateToPose timed out"
            if self.cancel_reason:
                self.handle.cancel_goal_async()
                self.deadline = time.monotonic() + 8
                self.update("canceling", self.cancel_reason)
                return
        if time.monotonic() >= self.deadline:
            stop["status"] = "failed"
            self.update("failed", f"Nav2 {self.status} response timed out")

    def snapshot(self):
        remaining = None
        if self.status == "dwell":
            elapsed = 0 if self.dwell_since_ns is None else (self.last_odom_ns - self.dwell_since_ns) / 1e9
            remaining = max(0.0, DWELL_SECONDS - elapsed)
        upcoming = self.order[len(self.stops)] if len(self.stops) < len(self.order) else None
        return dict(
            status=self.status, reason=self.reason, current=self.goal_id,
            completed=sum(s["id"] in POINT_IDS and s["status"] == "completed" for s in self.stops),
            order=self.order, next=upcoming,
            remaining_s=remaining, point_states={s["id"]: s["status"] for s in self.stops},
            home_m=self.home_m, initial_path_m=self.initial_path_m,
            active_path_m=self.active_path_m if self.status in ("dispatching", "navigating") else None,
            trace_m=[row["pose"][:2] for row in self.evidence.truth[::4]],
        )
