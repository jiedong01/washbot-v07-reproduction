"""Humble / Fortress closed loop for an archived WashBot occupancy map."""

from pathlib import Path
import os
import math
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_site(context):
    root = Path(LaunchConfiguration("workspace").perform(context))
    site = Path(LaunchConfiguration("site").perform(context))
    out = Path(LaunchConfiguration("sim_dir").perform(context))
    x, y, yaw = map(float, LaunchConfiguration("initial_pose").perform(context).split())
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError("Expected finite initial x y yaw in map")
    world_file = out / "site.sdf"
    if any((x, y, yaw)):
        world = ET.parse(world_file)
        model_pose = world.find(".//model[@name='washbot']/pose")
        height = model_pose.text.split()[2]
        model_pose.text = f"{x} {y} {height} 0 0 {yaw}"
        world_file = out / f"station-{os.environ['ROS_DOMAIN_ID']}.sdf"
        world.write(world_file, encoding="utf-8", xml_declaration=True)
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not os.environ.get("IGN_PARTITION"):
        raise RuntimeError("Use scripts/site-lab sim to select the local DDS and Gazebo domains")
    nav = yaml.safe_load((root / "src/washbot_bringup/config/nav2_params.yaml").read_text())
    # Unknown is unavailable to global planning even when simulated lidar rays cross it.
    planners = nav["planner_server"]["ros__parameters"]
    dynamic = LaunchConfiguration("dynamic_global_costmap").perform(context) == "true"
    if dynamic:
        # Keep the ID used by Nav2's behavior tree and the tour's preflight queries.
        planners["GridBased"] = {"plugin": "carwash_sim::DynamicRoadmap"}
    else:
        grid = planners["GridBased"]
        grid.update(allow_unknown=False, tolerance=0.0)
        if LaunchConfiguration("use_astar").perform(context) == "true":
            grid["use_astar"] = True
    global_map = nav["global_costmap"]["global_costmap"]["ros__parameters"]
    global_map["obstacle_layer"]["scan"]["clearing"] = dynamic
    if dynamic:
        global_map["obstacle_layer"]["plugin"] = "carwash_sim::ContinuousObstacleLayer"
    global_map["inflation_layer"]["inflate_around_unknown"] = True
    controller = nav["controller_server"]["ros__parameters"]["FollowPath"]
    controller["debug_trajectory_details"] = False
    simulation_footprint = LaunchConfiguration("simulation_footprint").perform(context)
    if simulation_footprint:
        nav["controller_server"]["ros__parameters"]["FollowPath"] = dict(
            plugin="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
            desired_linear_vel=controller["max_vel_x"],
            rotate_to_heading_angular_vel=controller["max_vel_theta"],
            max_angular_accel=controller["acc_lim_theta"],
            transform_tolerance=controller["transform_tolerance"],
            lookahead_dist=0.15,
            rotate_to_heading_min_angle=0.45,
            use_collision_detection=True,
            regulated_linear_scaling_min_speed=0.08,
        )
        resolution = float(LaunchConfiguration("simulation_costmap_resolution").perform(context))
    narrow_clearance = LaunchConfiguration("narrow_clearance").perform(context) == "true"
    tour_map = LaunchConfiguration("tour_vehicle_map").perform(context) == "true"
    if tour_map:
        from maps.site_vehicle.tour_layout import tour_parameters

        profile = tour_parameters()["navigation"]
        global_map["static_layer"]["map_topic"] = "/workpoint_map"
        local_map = nav["local_costmap"]["local_costmap"]["ros__parameters"]
        local_map["plugins"].insert(0, "vehicle_geometry")
        local_map["vehicle_geometry"] = dict(
            plugin="nav2_costmap_2d::StaticLayer", map_topic="/workpoint_map",
            map_subscribe_transient_local=True, use_maximum=True,
        )
    for cm in ["global_costmap", "local_costmap"]:
        costmap = nav[cm][cm]["ros__parameters"]
        costmap["use_sim_time"] = True
        if simulation_footprint:
            costmap["footprint"] = simulation_footprint
            costmap["resolution"] = resolution
        if tour_map:
            costmap["footprint_padding"] = profile["footprint_padding_m"]
            costmap["inflation_layer"].update(
                inflation_radius=profile["inflation_radius_m"],
                cost_scaling_factor=profile["cost_scaling_factor"],
            )
        if narrow_clearance:
            costmap["footprint_padding"] = 0.005
            costmap["inflation_layer"]["inflation_radius"] = 0.35
    if simulation_footprint:
        # Global plans connect centre points with clearance for the full turning envelope.
        # The local controller checks the rectangular body along its motion.
        padding = global_map["footprint_padding"]
        turning_radius = max(math.hypot(abs(px) + padding, abs(py) + padding)
                             for px, py in yaml.safe_load(simulation_footprint))
        sides = 32
        sweep_radius = turning_radius + (math.sqrt(2) + 0.25) * resolution
        radius = sweep_radius / math.cos(math.pi / sides)
        global_map["footprint"] = str([
            [radius * math.cos(i * math.tau / sides), radius * math.sin(i * math.tau / sides)]
            for i in range(sides)
        ])
        global_map["footprint_padding"] = 0.0  # Included in the turning envelope above.
    for node in nav.values():
        if "ros__parameters" in node:
            node["ros__parameters"]["use_sim_time"] = True
    stock = Path(get_package_share_directory("nav2_bringup"))
    amcl = yaml.safe_load((stock / "params/nav2_params.yaml").read_text())["amcl"][
        "ros__parameters"
    ]
    amcl.update(
        set_initial_pose=True,
        update_min_d=0.05,
        update_min_a=0.06,
        initial_pose=dict(x=x, y=y, z=0.0, yaw=yaw),
    )
    simulation_ground_truth = LaunchConfiguration("simulation_ground_truth_tf").perform(context) == "true"
    if simulation_ground_truth:
        amcl["tf_broadcast"] = False
    nav["amcl"] = {"ros__parameters": amcl}
    nav["map_server"] = {
        "ros__parameters": dict(use_sim_time=True, yaml_filename=str(site / "occupancy/map.yaml"))
    }
    nav_path = out / "navigation.yaml"
    nav_path.write_text(yaml.safe_dump(nav))

    def ros(package, exe, name, parameters=(), **kwargs):
        return Node(
            package=package,
            executable=exe,
            name=name,
            output="screen",
            parameters=list(parameters),
            **kwargs,
        )

    bridges = [
        "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
        "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
        "/sim/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
        "/sim/wheel_odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
        "/sim/truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
        "/sim/joints@sensor_msgs/msg/JointState[ignition.msgs.Model",
        "/sim/contacts@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts",
    ]
    navigation_urdf = out / "navigation_robot.urdf"
    if not navigation_urdf.is_file():
        navigation_urdf = site / "calibration/washbot_navigation.urdf"
    gz = ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", str(world_file)], output="screen")
    gui = ExecuteProcess(
        cmd=[
            "ign",
            "gazebo",
            "-g",
            "--gui-config",
            str(Path(get_package_share_directory("carwash_sim")) / "config/site-gui.config"),
        ],
        condition=IfCondition(LaunchConfiguration("gui")),
        output="screen",
    )
    actions = [
        gz,
        gui,
        ros("ros_gz_bridge", "parameter_bridge", "site_bridge", arguments=bridges),
        ros(
            "robot_state_publisher",
            "robot_state_publisher",
            "site_static_tf",
            [
                dict(
                    use_sim_time=True,
                    robot_description=navigation_urdf.read_text(),
                )
            ],
        ),
        ros(
            "robot_localization",
            "ekf_node",
            "ekf_filter_node",
            [
                str(site / "parameters/ekf_localization_p6.yaml"),
                dict(use_sim_time=True, odom0="/sim/wheel_odom", imu0="/sim/imu"),
            ],
            remappings=[("/odometry/filtered", "/odom")],
        ),
    ]
    nodes = [
        ("nav2_map_server", "map_server"),
        ("nav2_amcl", "amcl"),
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_behaviors", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator"),
    ]
    for package, exe in nodes:
        remappings = [("plan", LaunchConfiguration("planner_plan_topic"))] if exe == "planner_server" else []
        actions.append(ros(package, exe, exe, [str(nav_path)], remappings=remappings))
    # Give DDS time to discover the lifecycle service endpoints before autostart.
    for group, managed_nodes, delay in (
        ("localization", nodes[:2], 2.0),
        ("navigation", nodes[2:], 5.0),
    ):
        actions.append(
            TimerAction(period=delay, actions=[ros(
                "nav2_lifecycle_manager",
                "lifecycle_manager",
                f"lifecycle_manager_{group}",
                [dict(use_sim_time=True, autostart=not (group == "navigation" and simulation_ground_truth),
                      node_names=[exe for _, exe in managed_nodes])],
            )])
        )
    actions.append(
        ros(
            "rviz2",
            "rviz2",
            "site_rviz",
            [dict(use_sim_time=True)],
            arguments=[
                "-d",
                str(Path(get_package_share_directory("carwash_sim")) / "config/site.rviz"),
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("workspace"),
            DeclareLaunchArgument("site"),
            DeclareLaunchArgument("sim_dir"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("initial_pose", default_value="0 0 0"),
            DeclareLaunchArgument("use_astar", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("planner_plan_topic", default_value="/plan"),
            DeclareLaunchArgument("simulation_footprint", default_value=""),
            DeclareLaunchArgument("simulation_costmap_resolution", default_value="0.05"),
            DeclareLaunchArgument("simulation_ground_truth_tf", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument(
                "dynamic_global_costmap", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "narrow_clearance", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "tour_vehicle_map", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=launch_site),
        ]
    )
