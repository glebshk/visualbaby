"""The simulated Unitree L2 and, optionally, Point-LIO on it (Gazebo time).

Start after the simulation (scripts/launch-sim-aufdeckung.sh), whose ros_gz bridge already carries
/l2/points and /l2/imu (simulation/gz-bridge.yaml):

    ros2 launch aufdeckung_ros l2_lio_sim.launch.py            # emulator + transforms + Point-LIO
    ros2 launch aufdeckung_ros l2_lio_sim.launch.py lio:=false # emulator + transforms only

Without the emulator (emulator:=false) Point-LIO can re-run a recorded flight's L2 data
(scripts/lio_replay.sh); use_imu_as_input and blind override its settings for such experiments.

Point-LIO gets the same configuration as on the drone (point_lio's config/unilidar_l2.yaml and the
overrides of its mapping_unilidar_l2.launch.py), plus use_sim_time and one pose per scan: with
publish_odometry_without_downsample it publishes a pose and a TF after every point (each simulated
point has its own time, aufdeckung_ros.l2_format), tens of thousands per second.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Mounting of l2_link in simulation/x500_aufdeckung/model.sdf: under the frame, upside down.
L2_POSE = {"x": "-0.08", "y": "0", "z": "-0.10", "roll": "3.14159", "pitch": "0", "yaw": "0"}
# IMU origin in the L2 point cloud frame (aufdeckung_ros.l2_format.imu_offset_in_lidar).
IMU_IN_LIDAR = {"x": "-0.007698", "y": "-0.014655", "z": "0.00667"}


def _static_tf(parent: str, child: str, pose: dict) -> Node:
    args = []
    for key in ("x", "y", "z", "roll", "pitch", "yaw"):
        args += [f"--{key}", pose.get(key, "0")]
    return Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                arguments=[*args, "--frame-id", parent, "--child-frame-id", child],
                parameters=[{"use_sim_time": True}])


def generate_launch_description():
    lio = LaunchConfiguration("lio")
    emulator = LaunchConfiguration("emulator")
    point_lio_params = [
        PathJoinSubstitution([FindPackageShare("point_lio"), "config", "unilidar_l2.yaml"]),
        {
            "use_sim_time": True,
            "odometry.publish_odometry_without_downsample": False,  # one pose per scan (10 Hz)
            "use_imu_as_input": ParameterValue(LaunchConfiguration("use_imu_as_input"), value_type=bool),
            "preprocess.blind": ParameterValue(LaunchConfiguration("blind"), value_type=float),
            "prop_at_freq_of_imu": True,
            "check_satu": True,
            "init_map_size": 10,
            "point_filter_num": 1,
            "space_down_sample": True,
            "filter_size_surf": 0.1,
            "filter_size_map": 0.1,
            "cube_side_length": 1000.0,
            "runtime_pos_log_enable": False,
        },
    ]
    return LaunchDescription([
        DeclareLaunchArgument("lio", default_value="true", description="also start Point-LIO"),
        DeclareLaunchArgument("emulator", default_value="true", description="start the L2 emulator"),
        DeclareLaunchArgument("use_imu_as_input", default_value="false",
                              description="Point-LIO: IMU drives the prediction (true) or is a measurement"),
        DeclareLaunchArgument("blind", default_value="0.5",
                              description="Point-LIO: ignore points closer than this [m]"),
        Node(package="aufdeckung_ros", executable="l2_emulator", output="screen",
             parameters=[{"use_sim_time": True}], condition=IfCondition(emulator)),
        _static_tf("base_link", "unilidar_lidar", L2_POSE),
        _static_tf("unilidar_lidar", "unilidar_imu", IMU_IN_LIDAR),
        Node(package="point_lio", executable="pointlio_mapping", name="laserMapping", output="screen",
             parameters=point_lio_params, condition=IfCondition(lio)),
    ])
