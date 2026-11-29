import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml


NAV2_LIFECYCLE_NODES = [
    'controller_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
]
SUPPORTED_PROTOCOL_PROFILES = ('4.4', '5.0')


def _mode48_lifecycle(context, parameters):
    if not _is_true(LaunchConfiguration('start_nav2').perform(context)):
        return []
    enabled = _is_true(LaunchConfiguration('mode48_1_nav2').perform(context))
    names = list(NAV2_LIFECYCLE_NODES)
    actions = []
    overrides = {}
    if enabled:
        decision_share = get_package_share_directory('washbot_decision')
        names += ['mode48_1_perception', 'mode48_1_bt_runner']
        # rclpy LifecycleNode has no Nav2 bond. The task runner continuously
        # verifies ACTIVE via GetState, plus independent sensor/command leases.
        overrides['bond_timeout'] = 0.0
        actions += [Node(package='washbot_decision', executable='mode48_1_perception',
                         name='mode48_1_perception', output='screen', parameters=[{
                             'use_sim_time': LaunchConfiguration('use_sim_time')}]),
                    Node(package='washbot_decision', executable='mode48_1_bt_runner',
                         output='screen', parameters=[{
                             'use_sim_time': LaunchConfiguration('use_sim_time'),
                             'tree_file': os.path.join(decision_share, 'config', 'bt', 'mode48_1.xml'),
                             'output_topic': LaunchConfiguration('mode48_output_topic')}]),
                    Node(package='washbot_decision', executable='mode48_safety_gate',
                         name='mode48_safety_gate', output='screen', parameters=[{
                             'use_sim_time': LaunchConfiguration('use_sim_time'),
                             'output_topic': LaunchConfiguration('mode48_output_topic')}])]
    overrides.update(autostart=LaunchConfiguration('autostart'), node_names=names)
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', output='screen',
                        parameters=[parameters, overrides]))
    return actions


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _validate_posegraph(context):
    profile = LaunchConfiguration('protocol_profile').perform(context)
    if profile not in SUPPORTED_PROTOCOL_PROFILES:
        raise RuntimeError('protocol_profile must be 4.4 or 5.0')
    start_localization = LaunchConfiguration(
        'start_localization'
    ).perform(context)
    if not _is_true(start_localization):
        return []

    base_path = LaunchConfiguration('posegraph_path').perform(context).strip()
    if not base_path:
        raise RuntimeError(
            'start_localization=true requires posegraph_path. Provide the '
            'base path shared by <path>.posegraph and <path>.data.'
        )
    if base_path.endswith(('.posegraph', '.data')):
        raise RuntimeError(
            'posegraph_path must be a base path without .posegraph or .data.'
        )

    missing = [
        candidate
        for candidate in (base_path + '.posegraph', base_path + '.data')
        if not os.path.isfile(candidate)
    ]
    if missing:
        raise RuntimeError(
            'SLAM Toolbox localization requires both posegraph files. '
            'Missing: ' + ', '.join(missing)
        )
    return []


def resolve_ekf_configuration(share, protocol_profile):
    if protocol_profile not in SUPPORTED_PROTOCOL_PROFILES:
        raise RuntimeError('protocol_profile must be 4.4 or 5.0')
    if protocol_profile == '5.0':
        mapping_share = get_package_share_directory('washbot_mapping')
        return os.path.join(
            mapping_share, 'config', 'ekf_localization_imu.yaml'
        )
    return os.path.join(share, 'config', 'ekf_localization.yaml')


def _launch_profile_actions(context, bringup_share):
    profile = LaunchConfiguration('protocol_profile').perform(context)
    ekf_parameters = resolve_ekf_configuration(bringup_share, profile)
    enable_odom_trust = _is_true(
        LaunchConfiguration('enable_odom_trust').perform(context)
    )
    actions = []
    if (
        profile == '5.0'
        and enable_odom_trust
        and _is_true(LaunchConfiguration('start_ekf').perform(context))
    ):
        mapping_share = get_package_share_directory('washbot_mapping')
        actions.append(Node(
            package='washbot_mapping',
            executable='odom_trust_scheduler',
            name='odom_trust_scheduler',
            output='screen',
            parameters=[
                os.path.join(
                    mapping_share, 'config', 'odom_trust_scheduler.yaml'
                ),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ))
    if _is_true(LaunchConfiguration('start_ekf').perform(context)):
        ekf_overrides = {'use_sim_time': LaunchConfiguration('use_sim_time')}
        if profile == '5.0' and not enable_odom_trust:
            ekf_overrides['odom0'] = '/wheel/odom'
            ekf_overrides['imu0'] = '/imu/data'
        actions.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                ekf_parameters,
                ekf_overrides,
            ],
            remappings=[('odometry/filtered', '/odom')],
        ))
    start_coordinator = _is_true(
        LaunchConfiguration(
            'start_protocol5_task_coordinator'
        ).perform(context)
    )
    if profile == '5.0' and start_coordinator:
        role = LaunchConfiguration('protocol5_navigation_role').perform(
            context
        )
        if role not in ('navigation', 'auto_navigation'):
            raise RuntimeError(
                'protocol5_navigation_role must be navigation or '
                'auto_navigation'
            )
        actions.append(Node(
            package='washbot_decision',
            executable='protocol5_task_coordinator',
            name='protocol5_navigation_task_coordinator',
            output='screen',
            parameters=[{
                'task_role': role,
                'require_imu': ParameterValue(
                    LaunchConfiguration('require_protocol5_inertial'),
                    value_type=bool,
                ),
            }],
        ))
    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory('washbot_bringup')
    description_share = get_package_share_directory('washbot_description')
    nav2_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_lidar = LaunchConfiguration('start_lidar')
    start_robot_state_publisher = LaunchConfiguration(
        'start_robot_state_publisher'
    )
    start_localization = LaunchConfiguration('start_localization')
    start_nav2 = LaunchConfiguration('start_nav2')
    autostart = LaunchConfiguration('autostart')
    planner_allow_unknown = LaunchConfiguration('planner_allow_unknown')
    max_nav_linear_speed = LaunchConfiguration('max_nav_linear_speed')
    max_nav_angular_speed = LaunchConfiguration('max_nav_angular_speed')
    posegraph_path = LaunchConfiguration('posegraph_path')
    rviz = LaunchConfiguration('rviz')
    serial_port = LaunchConfiguration('serial_port')

    navigation_xacro = os.path.join(
        description_share, 'urdf', 'washbot_navigation.urdf.xacro'
    )
    robot_description = ParameterValue(
        Command(['xacro ', navigation_xacro]), value_type=str
    )
    localization_params = os.path.join(
        bringup_share, 'config', 'slam_toolbox_localization.yaml'
    )
    nav2_params = PathJoinSubstitution([bringup_share, 'config', PythonExpression([
        "'nav2_mode48_1.yaml' if '", LaunchConfiguration('mode48_1_nav2'), "' == 'true' else 'nav2_params.yaml'"])])
    configured_nav2_params = ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration('nav2_params_file'),
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time,
                'allow_unknown': planner_allow_unknown,
                'max_vel_x': max_nav_linear_speed,
                'max_speed_xy': max_nav_linear_speed,
                'max_vel_theta': max_nav_angular_speed,
                # Only the Mode48.1 development Spin uses 0.15 rad/s.
                # Keep DWB and ordinary Nav2 angular limits unchanged.
                'max_rotational_vel': PythonExpression([
                    "'0.15' if '", LaunchConfiguration('mode48_1_nav2'),
                    "' == 'true' else '", max_nav_angular_speed, "'"]),
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    robot_state_publisher = Node(
        condition=IfCondition(start_robot_state_publisher),
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_share, 'launch', 'sllidar_c1_arrow_fov.launch.py'
            )
        ),
        condition=IfCondition(start_lidar),
        launch_arguments={
            'serial_port': serial_port,
            'serial_baudrate': '460800',
            'frame_id': 'rplidar_link',
        }.items(),
    )

    localization = Node(
        condition=IfCondition(start_localization),
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            localization_params,
            {
                'use_sim_time': use_sim_time,
                'map_file_name': posegraph_path,
            },
        ],
    )

    common_nav2_parameters = [configured_nav2_params]
    controller = Node(
        condition=IfCondition(start_nav2),
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=common_nav2_parameters,
        remappings=[('cmd_vel', PythonExpression(["'/mode48/nav2/cmd_vel' if '",
                    LaunchConfiguration('mode48_1_nav2'), "' == 'true' else '/cmd_vel_nav'"]))],
    )
    planner = Node(
        condition=IfCondition(start_nav2),
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=common_nav2_parameters,
    )
    behavior = Node(
        condition=IfCondition(start_nav2),
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=common_nav2_parameters,
        remappings=[('cmd_vel', PythonExpression(["'/mode48/nav2/cmd_vel' if '",
                    LaunchConfiguration('mode48_1_nav2'), "' == 'true' else '/cmd_vel_nav'"]))],
    )
    bt_navigator = Node(
        condition=IfCondition(start_nav2),
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=common_nav2_parameters,
    )
    waypoint_follower = Node(
        condition=IfCondition(start_nav2),
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=common_nav2_parameters,
    )
    lifecycle_manager = TimerAction(period=LaunchConfiguration('lifecycle_start_delay'),
        actions=[OpaqueFunction(function=_mode48_lifecycle, args=[configured_nav2_params])])

    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('nav2_params_file', default_value=nav2_params),
        DeclareLaunchArgument('lifecycle_start_delay',default_value='0.0',description='Optional service discovery delay before lifecycle manager startup'),
        DeclareLaunchArgument('mode48_1_nav2', default_value='false'),
        DeclareLaunchArgument('mode48_output_topic', default_value='/cmd_vel_real_test'),
        DeclareLaunchArgument(
            'protocol_profile',
            default_value='4.4',
            description='Upper-base behavior profile: 4.4 or 5.0',
        ),
        DeclareLaunchArgument(
            'start_protocol5_task_coordinator',
            default_value='true',
            description='Start the P5 navigation admission owner',
        ),
        DeclareLaunchArgument(
            'protocol5_navigation_role',
            default_value='navigation',
            description='P5 navigation mode without an implicit camera target',
        ),
        DeclareLaunchArgument(
            'require_protocol5_inertial',
            default_value='true',
            description='Require P5 IMU for navigation admission',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulation clock',
        ),
        DeclareLaunchArgument(
            'start_lidar',
            default_value='false',
            description='Start the physical C1 lidar driver',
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
            'enable_odom_trust',
            default_value='true',
            description=(
                'P5: run odom_trust_scheduler and feed EKF *_ekf topics; '
                'false bypasses to raw /wheel/odom and /imu/data'
            ),
        ),
        DeclareLaunchArgument(
            'start_localization',
            default_value='false',
            description='Start SLAM Toolbox localization',
        ),
        DeclareLaunchArgument(
            'start_nav2',
            default_value='false',
            description='Start the custom Nav2 servers without a smoother',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='false',
            description='Automatically activate the custom Nav2 servers',
        ),
        DeclareLaunchArgument(
            'planner_allow_unknown',
            default_value='true',
            description='Allow Navfn paths through unknown cells',
        ),
        DeclareLaunchArgument(
            'max_nav_linear_speed',
            default_value='0.30',
            description='DWB linear speed ceiling in metres per second',
        ),
        DeclareLaunchArgument(
            'max_nav_angular_speed',
            default_value='0.60',
            description='DWB and behavior angular speed ceiling',
        ),
        DeclareLaunchArgument(
            'posegraph_path',
            default_value='',
            description=(
                'Base path shared by the required .posegraph and .data files'
            ),
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Start RViz (optional for NoMachine stability)',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description=(
                'C1 lidar serial port; used only when start_lidar=true'
            ),
        ),
        OpaqueFunction(function=_validate_posegraph),
        robot_state_publisher,
        lidar,
        OpaqueFunction(
            function=_launch_profile_actions,
            args=[bringup_share],
        ),
        localization,
        controller,
        planner,
        behavior,
        bt_navigator,
        waypoint_follower,
        lifecycle_manager,
        rviz_node,
    ])
