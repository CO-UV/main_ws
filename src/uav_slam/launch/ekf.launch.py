"""robot_localization EKF: fuses /vo/odom + /uav/imu -> /odometry/filtered.

Owns odom -> base_link TF (publish_tf: true in ekf.yaml).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [FindPackageShare("uav_slam"), "config", "ekf.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="robot_localization EKF params.",
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",  # must match top-level key in ekf.yaml
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
