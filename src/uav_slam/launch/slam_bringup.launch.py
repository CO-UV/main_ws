"""Main camera-only RGB-D SLAM bringup.

Pipeline: decompress -> static camera TF -> depth registration -> timestamp
monitor -> visual odometry -> RTAB-Map -> optional RViz.

Visual odometry publishes /vo/odom and owns odom -> base_link. RTAB-Map
consumes /vo/odom and owns map -> odom. No IMU or EKF is used.

    ros2 launch uav_slam slam_bringup.launch.py
    ros2 launch uav_slam slam_bringup.launch.py decompress:=false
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
    source = PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare(pkg), "launch", launch_file])
    )
    include = IncludeLaunchDescription(
        source, launch_arguments=(launch_arguments or {}).items()
    )
    # Isolate arguments declared by each included launch file. In particular,
    # depth_registration's raw depth_topic must not override the registered
    # depth_topic consumed by visual odometry and RTAB-Map.
    return GroupAction([include], condition=condition)


def generate_launch_description():
    slam_share = FindPackageShare("uav_slam")
    default_model = PathJoinSubstitution(
        [slam_share, "urdf", "camera_only.urdf.xacro"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "decompress",
                default_value="true",
                description="Run the UAV compressed-image receiver nodes.",
            ),
            DeclareLaunchArgument(
                "register_depth",
                default_value="true",
                description="Reproject raw depth into the color frame.",
            ),
            DeclareLaunchArgument(
                "model",
                default_value=default_model,
                description="Camera-only robot xacro/URDF path.",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="Launch RViz2."
            ),
            DeclareLaunchArgument(
                "stamp_monitor",
                default_value="true",
                description="Report rolling RGB-depth timestamp statistics.",
            ),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.05",
                description="Maximum RGB-depth stamp difference in seconds.",
            ),
            DeclareLaunchArgument(
                "slam_depth_topic",
                default_value="/main/uav/camera/depth_registered/image_rect",
                description="Depth topic consumed by VO and RTAB-Map.",
            ),
            DeclareLaunchArgument("sync_queue_size", default_value="10"),
            DeclareLaunchArgument(
                "odom_reset_countdown",
                default_value="10",
                description="Consecutive VO failures before automatic reset.",
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value="~/.ros/rtabmap.db",
                description="Absolute path of the RTAB-Map database.",
            ),
            DeclareLaunchArgument(
                "delete_db_on_start",
                default_value="true",
                description="Delete the selected database before mapping.",
            ),
            _include(
                "uav_camera_receiver",
                "uav_camera_receiver.launch.py",
                condition=IfCondition(LaunchConfiguration("decompress")),
            ),
            _include(
                "uav_slam",
                "robot_state_publisher.launch.py",
                launch_arguments={"model": LaunchConfiguration("model")},
            ),
            _include(
                "uav_slam",
                "depth_registration.launch.py",
                condition=IfCondition(LaunchConfiguration("register_depth")),
            ),
            Node(
                package="uav_camera_receiver",
                executable="rgbd_stamp_monitor_node",
                name="rgbd_stamp_monitor",
                output="screen",
                condition=IfCondition(LaunchConfiguration("stamp_monitor")),
                parameters=[
                    {
                        "color_topic": "/main/uav/camera/color/image_raw",
                        "depth_topic": "/main/uav/camera/depth/image_rect_raw",
                        "pair_max_interval": 0.1,
                        "sync_queue_size": 30,
                        "window_seconds": 30.0,
                    }
                ],
            ),
            _include(
                "uav_slam",
                "rgbd_odometry.launch.py",
                launch_arguments={
                    "depth_topic": LaunchConfiguration("slam_depth_topic"),
                    "approx_sync_max_interval": LaunchConfiguration(
                        "approx_sync_max_interval"
                    ),
                    "topic_queue_size": "10",
                    "sync_queue_size": LaunchConfiguration("sync_queue_size"),
                    "odom_reset_countdown": LaunchConfiguration(
                        "odom_reset_countdown"
                    ),
                },
            ),
            _include(
                "uav_slam",
                "rtabmap.launch.py",
                launch_arguments={
                    "database_path": LaunchConfiguration("database_path"),
                    "delete_db_on_start": LaunchConfiguration(
                        "delete_db_on_start"
                    ),
                    "depth_topic": LaunchConfiguration("slam_depth_topic"),
                    "approx_sync_max_interval": LaunchConfiguration(
                        "approx_sync_max_interval"
                    ),
                    "topic_queue_size": "10",
                    "sync_queue_size": LaunchConfiguration("sync_queue_size"),
                },
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=[
                    "-d",
                    PathJoinSubstitution(
                        [slam_share, "rviz", "camera_only_slam.rviz"]
                    ),
                ],
            ),
        ]
    )
