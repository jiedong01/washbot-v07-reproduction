import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SUPPORTED_PROTOCOL_PROFILES = ('4.4', '5.0', '6.0-rc1')


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def resolve_ekf_configuration(share, protocol_profile):
    if protocol_profile not in SUPPORTED_PROTOCOL_PROFILES:
        raise RuntimeError('protocol_profile must be 4.4, 5.0 or 6.0-rc1')
    if protocol_profile == '6.0-rc1':
        return os.path.join(get_package_share_directory('washbot_mapping'),
                            'config', 'ekf_localization_p6.yaml')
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
    if profile == '6.0-rc1' and _is_true(LaunchConfiguration('start_ekf').perform(context)):
        actions.append(Node(
            package='washbot_mapping', executable='p6_mapping_inputs',
            name='p6_mapping_inputs', output='screen',
            parameters=[os.path.join(get_package_share_directory('washbot_mapping'),
                                     'config', 'p6_mapping_inputs.yaml')]))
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
            # Bypass scheduler: EKF consumes raw base_driver topics.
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
        actions.append(Node(
            package='washbot_decision',
            executable='protocol5_task_coordinator',
            name='protocol5_mapping_task_coordinator',
            output='screen',
            parameters=[{
                'task_role': 'mapping',
                'require_imu': ParameterValue(
                    LaunchConfiguration('require_protocol5_inertial'),
                    value_type=bool,
                ),
                'allow_unverified_camera': ParameterValue(
                    LaunchConfiguration('allow_unverified_camera'),
                    value_type=bool,
                ),
            }],
        ))
    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory('washbot_bringup')
    description_share = get_package_share_directory('washbot_description')
    slam_share = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_lidar = LaunchConfiguration('start_lidar')
    start_robot_state_publisher = LaunchConfiguration(
        'start_robot_state_publisher'
    )
    start_slam = LaunchConfiguration('start_slam')
    rviz = LaunchConfiguration('rviz')
    serial_port = LaunchConfiguration('serial_port')

    navigation_xacro = os.path.join(
        description_share, 'urdf', 'washbot_navigation.urdf.xacro'
    )
    robot_description = ParameterValue(
        Command(['xacro ', navigation_xacro]), value_type=str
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

    slam = Node(
        condition=IfCondition(start_slam),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(
                bringup_share, 'config', 'slam_toolbox_mapping.yaml'
            ),
            {'use_sim_time': use_sim_time},
        ],
    )

    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(
                slam_share, 'config', 'slam_toolbox_default.rviz'
            ),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'protocol_profile',
            default_value='4.4',
            description='Upper-base behavior profile: 4.4, 5.0 or 6.0-rc1',
        ),
        DeclareLaunchArgument(
            'start_protocol5_task_coordinator',
            default_value='true',
            description='Start the P5 mapping mode/camera admission owner',
        ),
        DeclareLaunchArgument(
            'require_protocol5_inertial',
            default_value='true',
            description='Require P5 IMU for mapping admission',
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
            'start_slam',
            default_value='false',
            description='Start SLAM Toolbox in mapping mode',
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
        robot_state_publisher,
        lidar,
        OpaqueFunction(
            function=_launch_profile_actions,
            args=[bringup_share],
        ),
        slam,
        rviz_node,
    ])
