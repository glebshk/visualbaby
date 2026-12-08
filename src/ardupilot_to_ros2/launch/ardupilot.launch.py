"""ArduCopter bridge. SITL: the defaults. Drone: connection:=/dev/ttyAMA0 baud:=921600."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("connection", default_value="tcp:127.0.0.1:5760"),
        DeclareLaunchArgument("baud", default_value="921600"),
        Node(package="ardupilot_to_ros2", executable="ardupilot", name="ardupilot_to_ros2", output="screen",
             parameters=[{"connection": LaunchConfiguration("connection"),
                          "baud": ParameterValue(LaunchConfiguration("baud"), value_type=int)}]),
    ])
