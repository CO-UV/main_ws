"""Main-PC SLAM bringup: (Part1 decompress) + RSP + VO + EKF + RTAB-Map.

Startup order matches MAIN_PC_SLAM_SETUP.md section 8. Assumes the UAV (Pi)
is already publishing /uav/camera/* and /uav/imu.

    ros2 launch uav_slam slam_bringup.launch.py            # full pipeline
    ros2 launch uav_slam slam_bringup.launch.py rviz:=true
    ros2 launch uav_slam slam_bringup.launch.py decompress:=false  # Part1 elsewhere
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(pkg, launch_file, condition=None, launch_arguments=None):
    src = PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare(pkg), "launch", launch_file])
    )
    include = IncludeLaunchDescription(
        src, launch_arguments=(launch_arguments or {}).items()
    )
    # Wrap in a scoped GroupAction so launch args declared inside the included
    # file (e.g. depth_registration's depth_topic) do NOT leak into this
    # parent scope and override later includes (rgbd_odometry/rtabmap depth).
    return GroupAction([include], condition=condition)


def generate_launch_description():
    slam_share = FindPackageShare("uav_slam")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "decompress",
                default_value="true",
                description="Also run the Part 1 image decompressor nodes.",
            ),
            DeclareLaunchArgument(
                "register_depth",
                default_value="true",
                description="Reproject raw depth into the color frame "
                "(needed unless the UAV already aligns depth to color).",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="false", description="Launch RViz2."
            ),
            # 1) Part 1 image decompression (/main/uav/camera/*)
            _include(
                "uav_camera_receiver",
                "uav_camera_receiver.launch.py",
                condition=IfCondition(LaunchConfiguration("decompress")),
            ),
            # 2) Static sensor TF (robot_state_publisher / URDF)
            _include("uav_slam", "robot_state_publisher.launch.py"),
            # 2b) Register raw depth onto the color image grid (uses static TF)
            _include(
                "uav_slam",
                "depth_registration.launch.py",
                condition=IfCondition(LaunchConfiguration("register_depth")),
            ),
            # 3) Visual Odometry -> /vo/odom
            _include("uav_slam", "rgbd_odometry.launch.py"),
            # 4) EKF -> /odometry/filtered, odom->base_link
            _include("uav_slam", "ekf.launch.py"),
            # 5) RTAB-Map -> /map, map->odom
            _include("uav_slam", "rtabmap.launch.py"),
            # 6) Optional RViz2
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=[
                    "-d",
                    PathJoinSubstitution([slam_share, "rviz", "slam.rviz"]),
                ],
            ),
        ]
    )
