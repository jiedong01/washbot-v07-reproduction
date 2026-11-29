"""Start the existing site, vehicle visualization and optional simulation tour."""

import argparse
from collections import deque
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from maps.site_geometry.grid import OccupancyMap
from maps.site_review.planning import align_saved_rear_point
from maps.site_vehicle.capture import ScanCapture
from maps.site_vehicle.inputs import ROOT, digest, get_json, make_observation, put_json
from maps.site_vehicle.markers import render
from maps.site_vehicle.pipeline import VehiclePipeline
from maps.site_vehicle.tour_layout import left_nozzle, rectangle, tour_parameters
from washbot_mapping.vehicle_lidar import independent_obstacles
from washbot_mapping.vehicle_workpoints import generate_workpoints, load_workpoints
from parked_vehicle import install_case, station_pose, table, truth_from_scene
from tour_evidence import TourEvidence, record_desktop
from vehicle_trials import stop_group
from workpoint_tour import WorkpointTour, pose_tuple


def frame_camera(center):
    """Look down on the bay with map +X right and +Y up, like RViz."""
    x, y = center
    pose = (
        f"pose {{ position {{ x:{x} y:{y} z:10.0 }} "
        "orientation { x:-0.5 y:0.5 z:0.5 w:0.5 } }"
    )
    subprocess.run(
        [
            "ign",
            "service",
            "-s",
            "/gui/move_to/pose",
            "--reqtype",
            "ignition.msgs.GUICamera",
            "--reptype",
            "ignition.msgs.Boolean",
            "--timeout",
            "2000",
            "--req",
            pose,
        ],
        check=False,
    )


def workpoint_map(node, grid, corners, *, keep_unknown_blocked=False):
    """Publish sensor-estimated occupied geometry on a separate costmap topic."""
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid, "/workpoint_map", latched)
    occupied = np.zeros_like(grid.data, dtype=np.uint8)
    cv2.fillConvexPoly(occupied, np.rint(grid.map_to_pixel(corners)).astype(np.int32), 1)
    if keep_unknown_blocked:
        # Use the same cell-edge coverage as the swept clearance check.
        occupied = cv2.dilate(occupied, np.ones((3, 3), np.uint8))
    cells = grid.data.copy()
    cells[(occupied != 0) & (cells == 0)] = 100
    if keep_unknown_blocked:
        # Keep the archived unknown boundary unavailable even when a live ray clears a cell.
        cells[cells < 0] = 100
    message = OccupancyGrid()
    message.header.frame_id = "map"
    message.header.stamp = node.get_clock().now().to_msg()
    message.info.resolution = grid.resolution
    message.info.width, message.info.height = grid.width, grid.height
    message.info.origin.position.x, message.info.origin.position.y = grid.origin[:2]
    message.info.origin.orientation.z = math.sin(grid.origin[2] / 2)
    message.info.origin.orientation.w = math.cos(grid.origin[2] / 2)
    message.data = np.flipud(cells).ravel().tolist()
    pub.publish(message)


def simulated_localization(node):
    """Use Gazebo's pose for the compact robot's original-map driving trial."""
    poses = deque(maxlen=8)
    broadcaster = TransformBroadcaster(node)
    last_stamp_ns = 0

    def broadcast():
        nonlocal last_stamp_ns
        for sample in reversed(poses):
            stamp = Time.from_msg(sample.header.stamp)
            if stamp.nanoseconds <= last_stamp_ns:
                return
            if node.buffer.can_transform("odom", "base_footprint", stamp):
                break
        else:
            return
        odom = node.buffer.lookup_transform("odom", "base_footprint", stamp).transform
        x, y, heading = pose_tuple(sample.pose.pose)
        q = odom.rotation
        yaw = heading - math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = odom.translation.x, odom.translation.y
        correction = TransformStamped()
        correction.header.frame_id = "map"
        correction.child_frame_id = "odom"
        correction.header.stamp = (stamp + Duration(seconds=0.1)).to_msg()
        correction.transform.translation.x = x - (c * u - s * v)
        correction.transform.translation.y = y - (s * u + c * v)
        correction.transform.rotation.z = math.sin(yaw / 2)
        correction.transform.rotation.w = math.cos(yaw / 2)
        broadcaster.sendTransform(correction)
        last_stamp_ns = stamp.nanoseconds

    node.create_subscription(Odometry, "/sim/truth", poses.append, qos_profile_sensor_data)
    node.create_timer(0.02, broadcast)


def demo(args):
    scenes = get_json(args.scenes) if args.scenes else table()
    scenes["cases"].update(scenes.get("demo_cases", {}))
    pipeline = VehiclePipeline(args.site, args.run, args.test_bay, args.bay_id)
    if args.auto_workpoints:
        left_nozzle(pipeline.config)
    seed = None
    if args.tour_seed:
        seed = load_workpoints(
            args.tour_seed, args.site / "occupancy/map.yaml", pipeline.bays_path,
            allow_simulation_fixture=True,
        )
        if seed.get("scene_sha256") != digest(args.scenes.read_bytes()):
            raise ValueError("Multi-view workpoints do not correspond to the selected scene")
        if seed.get("sensor_source") != "LaserScan + AMCL/EKF map TF":
            raise ValueError("Tour workpoints require real Gazebo LaserScan captures")
    if args.confirmed_layout:
        seed = load_workpoints(args.confirmed_layout, args.site / "occupancy/map.yaml",
                               pipeline.bays_path, allow_manual_layout=True)
        if seed.get("layout", {}).get("case") != args.case or not seed["vehicle"]:
            raise ValueError("Saved layout must carry the selected vehicle and workpoints")
        seed = align_saved_rear_point(seed, pipeline.grid)
        spec = scenes["cases"][args.case]
        scenes["cases"][args.case] = {k: spec[k] for k in ("label", "dimensions") if k in spec}
    root = args.run / "vehicle"
    folder = root / "live"
    folder.mkdir(parents=True, exist_ok=True)
    previous_bays = args.run / "original-bays.json"
    original_bays = get_json(previous_bays) if previous_bays.exists() else []
    pose = args.initial_pose
    planning_grid = pipeline.grid
    footprint = np.asarray(pipeline.config["footprint_m"])
    model_navigation = []
    if args.confirmed_layout:
        profile = tour_parameters()["confirmed"]
        if pose is None:
            pose = profile["home_m_rad"]
        length, width, _ = get_json(args.run / "sim/analysis.json")["robot"]["chassis_m"]
        footprint = rectangle((0, 0), 0, length, width)
        n = profile["navigation_subdivisions"]
        planning_grid = OccupancyMap(
            pipeline.grid.data.repeat(n, axis=0).repeat(n, axis=1),
            pipeline.grid.resolution / n, pipeline.grid.origin,
        )
        model_navigation = [
            "simulation_footprint:=" + json.dumps(footprint.tolist()),
            f"simulation_costmap_resolution:={planning_grid.resolution}",
            "simulation_ground_truth_tf:=true",
        ]
        print(f"Gazebo chassis: {length:.3f} × {width:.3f} m, costmap {planning_grid.resolution:.3f} m", flush=True)
    if pose is None and args.test_bay:
        pose = scenes["cases"][args.case].get("demo_home_map", scenes["demo_home_map"])
    if pose is None:
        pose = station_pose(pipeline.bay, "northwest")
    print(f"Simulated HOME in map: x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={pose[2]:.3f}", flush=True)
    archived = root / "cases" / args.case / "workpoints.B.json"
    replay = None
    if archived.exists():
        candidate = get_json(archived)
        if candidate["bay_sha256"] == pipeline.context["bay_sha256"]:
            replay = load_workpoints(
                archived,
                args.site / "occupancy/map.yaml",
                pipeline.bays_path,
                allow_simulation_fixture=args.test_bay,
            )
    program = str(ROOT / "scripts/site-lab")
    rclpy.init()

    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    with ExitStack() as stack:
        stack.callback(lambda: rclpy.shutdown() if rclpy.ok() else None)

        def start(argv):
            p = subprocess.Popen([program, *argv], start_new_session=True)
            stack.callback(stop_group, p)
            return p

        sim = start(
            [
                "sim",
                "initial_pose:=" + " ".join(map(str, pose)),
                "use_astar:=" + str(args.use_astar).lower(),
                "dynamic_global_costmap:=" + str(args.auto_workpoints).lower(),
                "narrow_clearance:=" + str(args.narrow_clearance).lower(),
                "tour_vehicle_map:=" + str(bool(seed and seed["vehicle"])).lower(),
                "planner_plan_topic:=" + ("/workpoint_candidate_plan" if args.auto_workpoints else "/plan"),
                "rviz:=" + str(not args.headless).lower(),
                "gui:=" + str(not args.headless).lower(),
                *model_navigation,
            ]
        )
        web = None if args.no_web else start(["web", "--port", str(args.port)])
        node = ScanCapture()
        stack.callback(node.destroy_node)
        if args.confirmed_layout:
            simulated_localization(node)
        if seed and seed["vehicle"]:
            workpoint_map(node, planning_grid, seed["vehicle"]["corners_m"],
                          keep_unknown_blocked=args.confirmed_layout is not None)
        tour = None
        if args.auto_workpoints:
            evidence = TourEvidence(node, folder)
            padding = 0.005 if args.narrow_clearance else tour_parameters()["navigation"]["footprint_padding_m"]
            tour = WorkpointTour(
                node, planning_grid, footprint, padding, evidence, args.final_pose, home=pose,
                return_home=args.confirmed_layout is not None and args.final_pose is None,
                visit_order=profile["visit_order"] if args.confirmed_layout else None,
            )
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pubs = {
            k: node.create_publisher(MarkerArray, "/vehicle/" + k + "_markers", qos)
            for k in ("workpoints", "live", "truth")
        }
        if sim.poll() is not None or (web is not None and web.poll() is not None):
            raise RuntimeError("Simulation or web port already in use")
        empty = node.laser()
        placement = pipeline.bay
        if args.confirmed_layout:
            vehicle = seed["vehicle"]
            placement = dict(placement, center=vehicle["center_m"], yaw=vehicle["yaw_rad"])
        models = install_case(args.case, scenes, placement, folder)
        print(f"Gazebo case {args.case}: {scenes['cases'][args.case]['label']}", flush=True)
        reference = truth_from_scene(models, pipeline.bay["id"])
        put_json(folder / "truth.json", reference)
        reference_markers = render(reference, True)
        stored_markers = render(replay) if replay is not None else None
        if os.getenv("DISPLAY") and not args.headless:
            frame_camera(pipeline.bay["center"])
            query = args.case if replay is not None and tour is None else "live"
            if web is not None:
                subprocess.Popen(
                    ["xdg-open", f"http://127.0.0.1:{args.port}/?view=vehicle&case={query}"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
        if args.confirmed_layout:
            # Start navigation after the simulator has delivered a scan with a map TF.
            manager = node.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
            tour.wait(manager.service_is_ready, 20, "Navigation lifecycle manager unavailable")
            startup = manager.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
            tour.wait(startup.done, 25, "Navigation startup did not finish")
            if not startup.result().success:
                raise RuntimeError("Nav2 lifecycle manager could not activate navigation")
        video = stack.enter_context(record_desktop(args.video)) if args.video else None
        last = empty["stamp_ns"] + 700_000_000
        result = None
        while rclpy.ok() and sim.poll() is None and (web is None or web.poll() is None):
            scan = node.laser(last)
            # Range subtraction requires the original stationary sensor pose/bearing.
            rotation = scan["map_from_laser"]["quaternion_xyzw"]
            original = empty["map_from_laser"]["quaternion_xyzw"]
            angle = 2 * math.acos(min(1, abs(sum(a * b for a, b in zip(rotation, original)))))
            if (
                math.dist(scan["origin_m"], empty["origin_m"]) <= pipeline.grid.resolution
                and angle < 0.01
            ):
                scan.update(
                    empty_ranges_m=empty["ranges_m"],
                    empty_origin_m=empty["origin_m"],
                    empty_map_from_laser=empty["map_from_laser"],
                    empty_stamp_ns=empty["stamp_ns"],
                )
            observation = make_observation([scan], args.site)
            if seed and seed["vehicle"]:
                obstacles = independent_obstacles(observation, seed["vehicle"], pipeline.grid)
                if args.confirmed_layout:
                    packet = dict(seed, independent_obstacles=obstacles)
                else:
                    context = dict(pipeline.context, stamp_ns=seed["stamp_ns"],
                                   observation_id=seed["observation_id"])
                    packet = generate_workpoints(seed["vehicle"], pipeline.grid, context, pipeline.config, obstacles)
                    packet.update(independent_obstacles=obstacles, sensor_source=seed["sensor_source"],
                                  observation_view_count=seed["observation_view_count"])
            else:
                packet = pipeline.process(observation)
            progress = tour.snapshot() if tour is not None else None
            live_markers = render(packet, tour=progress)
            pubs["live"].publish(live_markers)
            pubs["workpoints"].publish(live_markers if tour is not None else stored_markers or live_markers)
            pubs["truth"].publish(reference_markers)
            put_json(
                folder / "frame.json",
                dict(
                    received_unix_s=time.time(),
                    case_id=args.case,
                    map_checksums=pipeline.context["map_checksums"],
                    packet=packet,
                    tour=progress,
                    original_bays=original_bays,
                    scan={k: scan[k] for k in ("points_m", "origin_m", "stamp_ns")},
                ),
            )
            if tour is not None:
                tour.observe(packet)
                if tour.terminal and result is None:
                    result = evidence.save(tour, reference)
                    if video is not None:
                        video.set()
                    print(f"Tour scored {result['status']}; see {folder / 'tour-result.json'}", flush=True)
                    if args.exit_on_tour:
                        return 0 if result["status"] == "PASS" else 1
            last = scan["stamp_ns"] + 700_000_000
        if rclpy.ok():
            raise RuntimeError("Simulation or local review exited during the vehicle demo")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", required=True, type=Path)
    p.add_argument("--run", required=True, type=Path)
    scenes = table()
    p.add_argument("--case", default="V13")
    p.add_argument("--scenes", type=Path)
    sources = p.add_mutually_exclusive_group()
    sources.add_argument("--tour-seed", type=Path)
    sources.add_argument("--confirmed-layout", type=Path, help="Visit a saved manual layout in Gazebo")
    p.add_argument("--exit-on-tour", action="store_true")
    p.add_argument("--no-web", action="store_true")
    p.add_argument("--video", type=Path)
    p.add_argument("--bay-id")
    p.add_argument("--test-bay", action="store_true")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--headless", action="store_true")
    p.add_argument("--use-astar", action="store_true", help="Use A* for the NavFn global planner")
    p.add_argument("--auto-workpoints", action="store_true", help="Navigate to the six simulation workpoints")
    p.add_argument("--narrow-clearance", action="store_true",
                   help="Use reduced Nav2 inflation and footprint padding in the test bay")
    p.add_argument("--final-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                   help="Map pose to visit after completing all six workpoints")
    p.add_argument(
        "--initial-pose",
        nargs=3,
        type=float,
        metavar=("X", "Y", "YAW"),
        help="Simulated chassis start in map coordinates (metres, metres, radians)",
    )
    args = p.parse_args()
    if args.scenes:
        scenes = get_json(args.scenes)
    if args.case not in {*scenes["cases"], *scenes.get("demo_cases", {})}:
        p.error("unknown scene case")
    if (args.tour_seed or args.exit_on_tour) and not (
        args.auto_workpoints and (args.scenes or args.confirmed_layout)
    ):
        p.error("scored tours require --auto-workpoints and an explicit scene")
    if args.confirmed_layout and (args.test_bay or not args.auto_workpoints):
        p.error("--confirmed-layout requires --auto-workpoints on the original map")
    if args.case in scenes.get("demo_cases", {}) and not args.test_bay:
        p.error("Demo-only vehicle cases require --test-bay")
    if args.auto_workpoints and not (args.test_bay or args.confirmed_layout):
        p.error("--auto-workpoints requires --test-bay or --confirmed-layout")
    if args.narrow_clearance and not args.test_bay:
        p.error("--narrow-clearance requires --test-bay")
    if args.final_pose and (not args.auto_workpoints or not all(map(math.isfinite, args.final_pose))):
        p.error("--final-pose requires --auto-workpoints and three finite values")
    try:
        raise SystemExit(demo(args))
    except KeyboardInterrupt:
        pass
