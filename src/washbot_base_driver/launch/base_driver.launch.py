"""Only the explicitly versioned P6 RC1 profile can be selected."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def resolve_base_configuration(share, configuration, protocol_version):
    if protocol_version != "6.0-rc1":
        raise RuntimeError("only protocol_version=6.0-rc1 is supported")
    if configuration not in ("auto", "rc1"):
        raise RuntimeError("only configuration=auto or rc1 is supported")
    return os.path.join(share, "config", "base_driver_protocol6_rc1.yaml")


def _launch_base_driver(context):
    version = LaunchConfiguration("protocol_version").perform(context)
    configuration = LaunchConfiguration("configuration").perform(context)
    transport = LaunchConfiguration("transport").perform(context)
    if transport != "udp":
        raise RuntimeError("P6 RC1 supports only transport=udp")
    share = FindPackageShare("washbot_base_driver").perform(context)
    config = resolve_base_configuration(share, configuration, version)
    return [Node(
        package="washbot_base_driver",
        executable="base_driver_node",
        name="base_driver_node",
        output="screen",
        parameters=[config, {
            "protocol_version": version,
            "transport": transport,
            "state_dir": LaunchConfiguration("state_dir"),
            "local_ip": LaunchConfiguration("local_ip"),
            "local_port": ParameterValue(LaunchConfiguration("local_port"), value_type=int),
            "mcu_ip": LaunchConfiguration("mcu_ip"),
            "mcu_port": ParameterValue(LaunchConfiguration("mcu_port"), value_type=int),
            "odom_frame": LaunchConfiguration("odom_frame"),
            "base_frame": LaunchConfiguration("base_frame"),
        }],
    )]


def generate_launch_description():
    default_state_dir = os.path.expanduser("~/.local/state/washbot/p6_rc1")
    return LaunchDescription([
        DeclareLaunchArgument("protocol_version", default_value="6.0-rc1"),
        DeclareLaunchArgument("configuration", default_value="auto"),
        DeclareLaunchArgument("transport", default_value="udp"),
        DeclareLaunchArgument("state_dir", default_value=default_state_dir),
        DeclareLaunchArgument("local_ip", default_value="0.0.0.0"),
        DeclareLaunchArgument("local_port", default_value="20001"),
        DeclareLaunchArgument("mcu_ip", default_value="192.168.10.5"),
        DeclareLaunchArgument("mcu_port", default_value="20001"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        OpaqueFunction(function=_launch_base_driver),
    ])
