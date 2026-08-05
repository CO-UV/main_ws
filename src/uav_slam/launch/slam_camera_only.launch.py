"""Camera-only SLAM: pure visual RGB-D, no IMU, no EKF.

For bench-testing SLAM before the camera is mounted on the drone. The FC
IMU (/uav/imu) is not used, so rgbd_odometry runs pure visual odometry and
owns odom->base_link itself; RTAB-Map consumes /vo/odom directly.

Pipeline: (Part1 decompress) -> RSP (static TF) -> depth registration ->
rgbd_odometry (visual, publishes odom->base_link) -> RTAB-Map.

    ros2 launch uav_slam slam_camera_only.launch.py
    ros2 launch uav_slam slam_camera_only.launch.py rviz:=true
    ros2 launch uav_slam slam_camera_only.launch.py decompress:=false  # Part1 elsewhere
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
    camera_only_model = PathJoinSubstitution(
        [slam_share, "urdf", "camera_only.urdf.xacro"]
    )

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
                description="Reproject raw depth into the color frame.",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="Launch RViz2."
            ),
            DeclareLaunchArgument(
                "stamp_monitor",
                default_value="true",
                description="Report rolling RGB-depth capture stamp statistics.",
            ),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.05",
                description="Initial RGB-depth sync limit; tighten after measurement.",
            ),
            DeclareLaunchArgument("sync_queue_size", default_value="10"),
            DeclareLaunchArgument(
                "odom_reset_countdown",
                default_value="10",
                description="Consecutive VO failures before automatic reset.",
            ),
            # 1) Part 1 image decompression (/main/uav/camera/*)
            _include(
                "uav_camera_receiver",
                "uav_camera_receiver.launch.py",
                condition=IfCondition(LaunchConfiguration("decompress")),
            ),
            # 2) Static sensor TF (robot_state_publisher / URDF)
            _include(
                "uav_slam",
                "robot_state_publisher.launch.py",
                launch_arguments={"model": camera_only_model},
            ),
            # 2b) Register raw depth onto the color image grid (uses static TF)
            _include(
                "uav_slam",
                "depth_registration.launch.py",
                condition=IfCondition(LaunchConfiguration("register_depth")),
            ),
            # 2c) Observe original capture stamps before registration. The
            # monitor never rewrites or republishes image timestamps.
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
            # 3) Visual Odometry (no IMU) -> /vo/odom, publishes odom->base_link
            _include(
                "uav_slam",
                "rgbd_odometry.launch.py",
                launch_arguments={
                    "use_imu": "false",
                    "publish_tf": "true",
                    "approx_sync_max_interval": LaunchConfiguration(
                        "approx_sync_max_interval"
                    ),
                    "topic_queue_size": "10",
                    "sync_queue_size": LaunchConfiguration("sync_queue_size"),
                    "odom_reset_countdown": LaunchConfiguration(
                        "odom_reset_countdown"
                    ),
                    # WiFi delivers frames in bursts; process in order so VO
                    # compares consecutive frames instead of skipping to newest.
                    "always_process_most_recent_frame": "false",
                },
            ),
            # 4) RTAB-Map -> /map, map->odom; consumes VO odom directly (no EKF)
            _include(
                "uav_slam",
                "rtabmap.launch.py",
                launch_arguments={
                    "odom_topic": "/vo/odom",
                    "use_imu": "false",
                    "approx_sync_max_interval": LaunchConfiguration(
                        "approx_sync_max_interval"
                    ),
                    "topic_queue_size": "10",
                    "sync_queue_size": LaunchConfiguration("sync_queue_size"),
                },
            ),
            # 5) Optional RViz2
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
