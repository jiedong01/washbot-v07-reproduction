from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = str(Path(get_package_share_directory("washbot_vehicle_detector")) / "config/detector.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("image_topic", default_value="/washbot/camera/color/image_raw"),
        Node(package="washbot_vehicle_detector", executable="vehicle_detector", output="screen",
             parameters=[LaunchConfiguration("config"), {"image_topic": LaunchConfiguration("image_topic")}]),
    ])
