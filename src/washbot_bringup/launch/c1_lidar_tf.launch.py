from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    sllidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('sllidar_ros2'),
                'launch',
                'sllidar_c1_launch.py'
            )
        ),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '460800',
            'frame_id': 'rplidar_link',
        }.items()
    )

    base_to_rplidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_rplidar_tf',
        arguments=[
            '--x', '0',
            '--y', '0.1515',
            '--z', '0.24665',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '1.570796',
            '--frame-id', 'base_link',
            '--child-frame-id', 'rplidar_link'
        ]
    )

    base_to_left_wheel_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_left_wheel_tf',
        arguments=[
            '--x', '0',
            '--y', '0.155',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'left_wheel_link'
        ]
    )

    base_to_right_wheel_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_right_wheel_tf',
        arguments=[
            '--x', '0',
            '--y', '-0.155',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'right_wheel_link'
        ]
    )

    return LaunchDescription([
        sllidar_launch,
        base_to_rplidar_tf,
        base_to_left_wheel_tf,
        base_to_right_wheel_tf,
    ])
