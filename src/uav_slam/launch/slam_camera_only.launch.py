"""Compatibility alias for the main camera-only SLAM bringup.

New commands should use slam_bringup.launch.py. This alias remains so existing
scripts and shell history using slam_camera_only.launch.py keep working.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    main_launch = PythonLaunchDescriptionSource(
        PathJoinSubstitution(
            [FindPackageShare("uav_slam"), "launch", "slam_bringup.launch.py"]
        )
    )
    return LaunchDescription(
        [
            LogInfo(
                msg="slam_camera_only.launch.py is an alias; "
                "prefer slam_bringup.launch.py."
            ),
            IncludeLaunchDescription(main_launch),
        ]
    )
