from concurrent.futures import Future
import math
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import pytest

from maps.site_geometry.grid import OccupancyMap
from maps.site_vehicle.tour_layout import POINT_IDS
from parked_vehicle import station_pose
from workpoint_tour import DURATION_NS, GoalStatus, WorkpointTour


def test_station_pose_uses_the_selected_scene_table():
    bay = {"center": [1.0, 2.0], "yaw": math.pi / 2}
    scenes = {"stations": {"front_left": [3.8, 2.8, 0.1]}}
    assert station_pose(bay, "front_left", scenes) == pytest.approx([-1.8, 5.8, math.pi / 2 + 0.1])


def test_stationary_odometry_waits_for_configured_dwell_and_resets_on_motion():
    tour = WorkpointTour.__new__(WorkpointTour)
    target = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    tour.status, tour.goal_id = "dwell", "S1"
    tour.stops = [{"target_pose": target}]
    tour.latest = {"S1": target}
    tour.last_odom_ns = tour.dwell_since_ns = None
    tour.deadline = float("inf")
    tour.send_next = lambda: tour.stops.append({"id": "S2"})

    def odom(ns, speed=0.0):
        message = Odometry()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 10**9)
        message.twist.twist.linear.x = speed
        tour.on_odom(message)
        tour.advance()

    for t in range(0, 29):
        odom(t * 100_000_000)
    odom(2_900_000_000, speed=0.03)
    for t in range(30, 30 + DURATION_NS // 100_000_000):
        odom(t * 100_000_000)
    assert len(tour.stops) == 1
    odom(3_000_000_000 + DURATION_NS)
    assert tour.stops[0]["dwell_end_ns"] - tour.stops[0]["dwell_start_ns"] == DURATION_NS
    assert tour.stops[0]["status"] == "completed"
    assert tour.stops[1]["id"] == "S2"


def test_action_failure_reports_failed_target_and_does_not_dispatch_next():
    tour = WorkpointTour.__new__(WorkpointTour)
    tour.status, tour.goal_id, tour.cancel_reason = "navigating", "E1", None
    tour.stops = [{"status": "navigating"}]
    tour.future = Future()
    tour.future.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
    tour.update = lambda status, reason: setattr(tour, "diagnostics", (status, reason))
    tour.advance()
    assert tour.stops[0]["status"] == "failed"
    assert tour.diagnostics == ("failed", f"Nav2 terminal status {GoalStatus.STATUS_ABORTED}")


def test_live_plan_only_shows_paths_for_the_dispatched_leg():
    tour = WorkpointTour.__new__(WorkpointTour)
    tour.status, tour.goal_id = "navigating", "S2"
    tour.targets = {"S2": {"x": 2.0, "y": 3.0, "yaw": 0.0}}
    tour.stops = [{"sent_ns": 2_000_000_000}]
    tour.active_path_m = None

    path = Path()
    start = PoseStamped()
    goal = PoseStamped()
    goal.pose.position.x, goal.pose.position.y = 2.0, 3.0
    goal.pose.orientation.w = 1.0
    path.poses = [start, goal]
    path.header.stamp.sec = 1
    tour.on_plan(path)
    assert tour.active_path_m is None

    path.header.stamp.sec = 2
    tour.on_plan(path)
    assert tour.active_path_m == [[0.0, 0.0], [2.0, 3.0]]

    goal.pose.position.x = 4.0
    path.poses = [start, goal]
    tour.on_plan(path)
    assert tour.active_path_m == [[0.0, 0.0], [2.0, 3.0]]


@pytest.mark.parametrize("return_stops", [(), ("HOME",)])
def test_six_stops_dispatch_once_each_and_return_after_last_dwell(return_stops):
    def done(value):
        future = Future()
        future.set_result(value)
        return future

    tour = WorkpointTour.__new__(WorkpointTour)
    workpoints = ["E1", "S2", "S1", "E2", "S3", "S4"]
    tour.order = [*workpoints, *return_stops]
    tour.targets = {
        id_: {"x": float(i), "y": 0.0, "yaw": 0.0} for i, id_ in enumerate(tour.order)
    }
    tour.latest = {name: tour.targets[name] for name in workpoints}
    tour.stops = []
    tour.cancel_reason = None
    tour.now_ns = lambda: clock_ns
    tour.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: Odometry().header.stamp)))
    tour.evidence = SimpleNamespace(latest_truth=None)
    result = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: done(result))
    tour.navigator = SimpleNamespace(send_goal_async=lambda _goal: done(handle))
    tour.update = lambda status, reason=None: setattr(tour, "status", status)
    tour.last_odom_ns = None
    clock_ns = 0
    tour.send_next()
    for expected in workpoints:
        assert tour.goal_id == expected
        tour.advance()  # Goal accepted.
        tour.advance()  # Physical arrival is scored by the Gazebo evidence recorder.
        assert tour.status == "dwell"
        begin = clock_ns
        for sample in range(DURATION_NS // 100_000_000 + 1):
            clock_ns = begin + sample * 100_000_000
            message = Odometry()
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(clock_ns, 10**9)
            tour.on_odom(message)
            tour.advance()
        clock_ns += 100_000_000
    for expected in return_stops:
        assert tour.status == "dispatching" and tour.goal_id == expected
        tour.advance()
        assert tour.status == "navigating"
        tour.advance()
        assert "dwell_start_ns" not in tour.stops[-1]
    assert tour.status == "completed"
    assert [stop["id"] for stop in tour.stops] == tour.order
    assert all(stop["dwell_end_ns"] - stop["dwell_start_ns"] == DURATION_NS for stop in tour.stops[:6])
    assert all(next_["sent_ns"] >= stop["dwell_end_ns"] for stop, next_ in zip(tour.stops[:6], tour.stops[1:]))


@pytest.mark.parametrize("fixed, return_home, blocked", [
    (False, False, False), (True, True, False), (True, True, True),
])
def test_initial_tour_path_starts_at_home_and_includes_checked_return(fixed, return_home, blocked):
    home = [2.5, 1.0]
    order = ("E1", "S2", "S1", "E2", "S3", "S4")
    positions = {name: [float(i), 0.0] for i, name in enumerate(order)}
    positions.update({"@start": home, "HOME": home})
    full_route = (*order, "HOME") if return_home else order
    legs = list(zip(("@start", *full_route), full_route))
    tour = WorkpointTour.__new__(WorkpointTour)
    tour.grid = OccupancyMap(np.zeros((20, 20), np.int8), 0.1, (-1, -1, 0))
    tour.footprint = np.array([[-0.2, -0.2], [-0.2, 0.2], [0.2, 0.2], [0.2, -0.2]])
    tour.padding = 0.01
    tour.final_id = "HOME"
    tour.final_pose = {"x": home[0], "y": home[1], "yaw": 0.0} if return_home else None
    tour.visit_order = order if fixed else None
    tour.first_scan_ns = None
    tour.status, tour.initial_path_m, tour.routes, tour.order = "observing", [], {}, []
    tour.now_ns = lambda: 1
    def update(status, reason=None):
        tour.status, tour.reason = status, reason

    tour.update = update
    tour.ready = lambda: None
    tour.send_next = lambda: tour.update("dispatching")
    tour.wait = lambda *_: None

    def query(start, end, _clearance):
        if (start, end) not in legs or (blocked and end == "HOME"):
            return {"status": "no_path"}
        return {"status": "valid", "length_m": 1, "path_m": [positions[start], positions[end]]}

    tour.query = query
    tour.observe({
        "vehicle": {"corners_m": [[0, 0], [1, 0], [1, 1], [0, 1]]},
        "workpoints": [
            {"id": name, "status": "valid", "target_pose": dict(zip(("x", "y", "yaw"), [*positions[name], 0.0]))}
            for name in POINT_IDS
        ],
    })
    if fixed:
        assert list(tour.routes) == [f"{start}→{end}" for start, end in legs]
    if blocked:
        assert tour.status == "failed"
        assert tour.reason == "S4 → HOME: no_path"
        assert tour.order == tour.initial_path_m == []
        return
    assert tour.status == "dispatching"
    assert tour.order == list(full_route)
    assert tour.initial_path_m[:2] == [home, positions["E1"]]
    assert tour.initial_path_m[-1] == positions[full_route[-1]]
    if return_home:
        assert tour.routes[f"{full_route[-2]}→HOME"]["status"] == "valid"
