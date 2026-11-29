import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import (
    IfCondition, UnlessCondition,
    LaunchConfigurationEquals, LaunchConfigurationNotEquals,
)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# This constant deliberately remains false in this delivery.  Enabling future
# motion requires a reviewed change after the final velocity safety chain and
# real low-speed base acceptance are complete.
FINAL_MOTION_CHAIN_READY = False


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _validate_motion_lock(context):
    profile = LaunchConfiguration('follow_controller_profile').perform(context)
    if profile not in ('legacy', 'mode48_1_geometry', 'mode48_1_nav2'):
        raise RuntimeError('Unknown follow controller profile: ' + profile)
    if profile in ('mode48_1_geometry', 'mode48_1_nav2') and _is_true(
            LaunchConfiguration('start_semantic').perform(context)):
        raise RuntimeError('Mode48.1 geometry is exclusive; semantic mode remains legacy')
    allow_motion = _is_true(
        LaunchConfiguration('allow_autonomous_motion').perform(context)
    )
    autostart_nav2 = _is_true(
        LaunchConfiguration('autostart_nav2').perform(context)
    )
    start_nav2 = _is_true(
        LaunchConfiguration('start_nav2').perform(context)
    )

    if allow_motion and not FINAL_MOTION_CHAIN_READY:
        raise RuntimeError(
            '最终运动安全链尚未完成。\n'
            '必须完成collision_monitor、motion_gate、\n'
            '/cmd_vel_final整链和真实底盘低速验收后，\n'
            '才能启用自主工位建图。'
        )
    if allow_motion:
        raise RuntimeError(
            'Autonomous execution is intentionally not implemented in this '
            'delivery.'
        )

    if autostart_nav2 and not allow_motion and profile != 'mode48_1_nav2':
        raise RuntimeError(
            'autostart_nav2=true requires allow_autonomous_motion=true. '
            'Nav2 cannot be activated by this launch while motion is locked.'
        )
    if start_nav2 and not allow_motion and profile != 'mode48_1_nav2':
        raise RuntimeError(
            'start_nav2=true requires allow_autonomous_motion=true. '
            'Plan-only launches cannot start Nav2 servers.'
        )
    return []


def generate_launch_description():
    bringup_share = get_package_share_directory('washbot_bringup')
    decision_share = get_package_share_directory('washbot_decision')

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_lidar = LaunchConfiguration('start_lidar')
    start_robot_state_publisher = LaunchConfiguration(
        'start_robot_state_publisher'
    )
    start_ekf = LaunchConfiguration('start_ekf')
    start_slam = LaunchConfiguration('start_slam')
    start_nav2 = LaunchConfiguration('start_nav2')
    autostart_nav2 = LaunchConfiguration('autostart_nav2')
    max_mapping_linear_speed = LaunchConfiguration(
        'max_mapping_linear_speed'
    )
    max_mapping_angular_speed = LaunchConfiguration(
        'max_mapping_angular_speed'
    )
    serial_port = LaunchConfiguration('serial_port')
    rviz = LaunchConfiguration('rviz')
    protocol_profile = LaunchConfiguration('protocol_profile')
    require_protocol5_inertial = LaunchConfiguration(
        'require_protocol5_inertial'
    )
    allow_unverified_camera = LaunchConfiguration(
        'allow_unverified_camera'
    )
    start_nfc_sim = LaunchConfiguration('start_nfc_sim')
    start_semantic = LaunchConfiguration('start_semantic')
    map_name = LaunchConfiguration('map_name')
    follow_cmd_vel_topic = LaunchConfiguration('follow_cmd_vel_topic')
    follow_motion_allow_topic = LaunchConfiguration(
        'follow_motion_allow_topic'
    )

    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_share, 'launch', 'washbot_mapping.launch.py'
            )
        ),
        launch_arguments={
            'protocol_profile': protocol_profile,
            'start_protocol5_task_coordinator': 'true',
            'require_protocol5_inertial': require_protocol5_inertial,
            'allow_unverified_camera': allow_unverified_camera,
            'use_sim_time': use_sim_time,
            'start_lidar': start_lidar,
            'start_robot_state_publisher': start_robot_state_publisher,
            'start_ekf': start_ekf,
            'start_slam': start_slam,
            'serial_port': serial_port,
            'rviz': rviz,
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_share, 'launch', 'washbot_navigation.launch.py'
            )
        ),
        launch_arguments={
            'protocol_profile': protocol_profile,
            'start_protocol5_task_coordinator': 'false',
            'use_sim_time': use_sim_time,
            'start_lidar': 'false',
            'start_robot_state_publisher': 'false',
            'start_ekf': 'false',
            'start_localization': 'false',
            'start_nav2': start_nav2,
            'autostart': autostart_nav2,
            'planner_allow_unknown': 'false',
            'max_nav_linear_speed': max_mapping_linear_speed,
            'max_nav_angular_speed': max_mapping_angular_speed,
            'mode48_1_nav2': PythonExpression(["'true' if '", LaunchConfiguration('follow_controller_profile'), "' == 'mode48_1_nav2' else 'false'"]),
            'mode48_output_topic': follow_cmd_vel_topic,
            'posegraph_path': '',
            'rviz': 'false',
            'serial_port': serial_port,
        }.items(),
    )

    manager = Node(
        package='washbot_decision',
        executable='vehicle_lidar_follow_node',
        name='vehicle_lidar_follow_node',
        output='screen',
        condition=LaunchConfigurationEquals('follow_controller_profile', 'legacy'),
        parameters=[
            os.path.join(
                decision_share,
                'config',
                'vehicle_lidar_follow.yaml',
            ),
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                ),
                'enable_semantic_capture': ParameterValue(
                    start_semantic, value_type=bool
                ),
                'cmd_vel_topic': follow_cmd_vel_topic,
                'motion_gate_allow_topic': follow_motion_allow_topic,
            },
        ],
    )

    geometry_manager = Node(
        package='washbot_decision',
        executable='vehicle_geometry_follow_node',
        name='vehicle_lidar_follow_node',
        output='screen',
        condition=LaunchConfigurationEquals('follow_controller_profile', 'mode48_1_geometry'),
        parameters=[
            os.path.join(
                decision_share,
                'config',
                'vehicle_geometry_follow.yaml',
            ),
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                ),
                'enable_semantic_capture': ParameterValue(
                    start_semantic, value_type=bool
                ),
                'cmd_vel_topic': follow_cmd_vel_topic,
                'motion_gate_allow_topic': follow_motion_allow_topic,
            },
        ],
    )

    rectangle_wheel_stops = Node(
        package='washbot_decision',
        executable='rectangle_wheel_stop_node',
        name='rectangle_wheel_stop_node',
        output='screen',
        condition=UnlessCondition(start_semantic),
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'wheel_stop_mode': 'rectangle',
            'map_name': map_name,
        }],
    )

    sight_share = get_package_share_directory('washbot_sight')

    nfc_sim = Node(
        package='washbot_decision',
        executable='nfc_tag_sim',
        name='nfc_tag_sim',
        output='screen',
        condition=IfCondition(start_nfc_sim),
    )

    semantic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sight_share, 'launch', 'tagged_keyframe.launch.py')
        ),
        condition=IfCondition(start_semantic),
    )

    return LaunchDescription([
        DeclareLaunchArgument('follow_controller_profile', default_value='legacy',
                              description='Mode48.1 only: mode48_1_geometry; all other modes: legacy'),
        DeclareLaunchArgument(
            'protocol_profile',
            default_value='4.4',
            description='Upper-base behavior profile: 4.4 or 5.0',
        ),
        DeclareLaunchArgument(
            'require_protocol5_inertial',
            default_value='true',
            description='Require P5 IMU before mapping admission',
        ),
        DeclareLaunchArgument(
            'allow_unverified_camera',
            default_value='false',
            description='Allow unverified LEVEL feedback for mapping',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulation clock',
        ),
        DeclareLaunchArgument(
            'start_lidar',
            default_value='false',
            description='Start the physical C1 driver (off by default)',
        ),
        DeclareLaunchArgument(
            'start_robot_state_publisher',
            default_value='true',
            description='Publish the navigation-only fixed TF tree',
        ),
        DeclareLaunchArgument(
            'start_ekf',
            default_value='false',
            description='Start EKF fusion of /wheel/odom',
        ),
        DeclareLaunchArgument(
            'start_slam',
            default_value='false',
            description='Start SLAM Toolbox in live mapping mode',
        ),
        DeclareLaunchArgument(
            'start_nav2',
            default_value='false',
            description='Start Nav2 servers; they remain inactive by default',
        ),
        DeclareLaunchArgument(
            'autostart_nav2',
            default_value='false',
            description='Activate Nav2 only after the motion lock is removed',
        ),
        DeclareLaunchArgument(
            'plan_only',
            default_value='true',
            description='Detect geometry and preview goals without actions',
        ),
        DeclareLaunchArgument(
            'allow_autonomous_motion',
            default_value='false',
            description='Hard-locked false until the final chain is accepted',
        ),
        DeclareLaunchArgument(
            'max_mapping_linear_speed',
            default_value='0.12',
            description='Nav2 linear ceiling for future mapping execution',
        ),
        DeclareLaunchArgument(
            'max_mapping_angular_speed',
            default_value='0.30',
            description='Nav2 angular ceiling for future mapping execution',
        ),
        DeclareLaunchArgument(
            'output_directory',
            default_value='',
            description='User-selected directory for validated map output',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='workbay_map',
            description='Base name for map and geometry files',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='C1 port; used only when start_lidar=true',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Start the SLAM Toolbox RViz profile',
        ),
        DeclareLaunchArgument(
            'start_nfc_sim',
            default_value='false',
            description='Publish simulated NFC tag for bench',
        ),
        DeclareLaunchArgument(
            'start_semantic',
            default_value='false',
            description=(
                'Start tagged_keyframe + semantic wheel_stop (auto mode). '
                'When false, use rectangle_wheel_stop from first-lap envelope'
            ),
        ),
        DeclareLaunchArgument(
            'follow_cmd_vel_topic',
            default_value='/cmd_vel_task',
            description='Twist topic published by vehicle_lidar_follow_node',
        ),
        DeclareLaunchArgument(
            'follow_motion_allow_topic',
            default_value='/motion_gate/allow_motion',
            description='Bool allow topic for vehicle_lidar_follow_node',
        ),
        OpaqueFunction(function=_validate_motion_lock),
        mapping_launch,
        navigation_launch,
        manager,
        geometry_manager,
        rectangle_wheel_stops,
        nfc_sim,
        semantic_launch,
    ])
