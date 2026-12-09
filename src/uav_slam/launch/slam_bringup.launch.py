"""Main camera-only RGB-D SLAM bringup.

Pipeline: decompress -> static camera TF -> depth registration -> timestamp
monitor -> visual odometry -> RTAB-Map -> ArUco detection -> optional RViz.

Visual odometry publishes /vo/odom and owns odom -> base_link. RTAB-Map
consumes /vo/odom and owns map -> odom.

The FC IMU is used for gravity only -- odometry starts levelled and the pose
graph is optimised without losing level. It never contributes position: the
accelerometer is not fused, and no EKF takes part. Pass imu:=false for a
camera-only run.

ArUco detection runs as an independent consumer of the color stream and the
TF tree; it publishes no transforms, so it cannot perturb odometry or mapping.
Confirmed markers are appended next to the RTAB-Map database.

    ros2 launch uav_slam slam_bringup.launch.py
    ros2 launch uav_slam slam_bringup.launch.py decompress:=false
    ros2 launch uav_slam slam_bringup.launch.py aruco:=false
    ros2 launch uav_slam slam_bringup.launch.py imu:=false
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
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


def _aruco_group(context, *args, **kwargs):
    """Include ArUco detection, defaulting its log next to the database.

    Keeping the marker log beside rtabmap.db is what lets the post-processing
    step find the two together: markers are placed on the finished map using
    that database's own per-submap alignment transforms.
    """
    configured = LaunchConfiguration("marker_log_path").perform(context).strip()
    if configured:
        log_path = str(Path(configured).expanduser())
    else:
        database = Path(
            LaunchConfiguration("database_path").perform(context)
        ).expanduser()
        log_path = str(database.parent / "aruco_markers.jsonl")
    return [
        _include(
            "uav_aruco",
            "aruco_detector.launch.py",
            launch_arguments={
                "marker_log_path": log_path,
                "dictionary": LaunchConfiguration("marker_dictionary"),
                "marker_length": LaunchConfiguration("marker_length"),
                "allowed_ids": LaunchConfiguration("allowed_ids"),
                "marker_roles": LaunchConfiguration("marker_roles"),
                "hold_seconds": LaunchConfiguration("marker_hold_seconds"),
                "depth_topic": LaunchConfiguration("slam_depth_topic"),
            },
        )
    ]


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
                "odom_strategy",
                default_value="0",
                description="Odom/Strategy: 0=Frame-to-Map, 1=Frame-to-Frame.",
            ),
            DeclareLaunchArgument(
                "cor_nndr",
                default_value="0.75",
                description="Vis/CorNNDR: lower rejects more ambiguous "
                "descriptor matches. RTAB-Map default is 0.8.",
            ),
            DeclareLaunchArgument(
                "feature_type",
                default_value="8",
                description="Vis/FeatureType: 8=GFTT/ORB, 2=ORB, 1=SIFT.",
            ),
            DeclareLaunchArgument(
                "imu",
                default_value="true",
                description="Use the FC IMU for gravity. Odometry starts "
                "levelled and the pose graph is held level; set false for a "
                "camera-only run.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/uav/imu",
                description="FC IMU topic.",
            ),
            DeclareLaunchArgument(
                "gravity_sigma",
                default_value="0.3",
                description="How hard the graph is held level; 0 disables.",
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
                description="Consecutive VO failures before automatic reset. "
                "0 disables it, which strands odometry on the first real "
                "loss.",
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
            DeclareLaunchArgument(
                "aruco",
                default_value="true",
                description="Detect and record ArUco markers during mapping.",
            ),
            DeclareLaunchArgument(
                "marker_log_path",
                default_value="",
                description="Confirmed-marker JSONL path; empty places it "
                "beside database_path as aruco_markers.jsonl.",
            ),
            DeclareLaunchArgument(
                "marker_dictionary",
                default_value="DICT_4X4_50",
                description="OpenCV ArUco dictionary the mission markers use.",
            ),
            DeclareLaunchArgument(
                "marker_length",
                default_value="0.22",
                description="OUTER black-border side length in metres.",
            ),
            DeclareLaunchArgument(
                "allowed_ids",
                default_value="-1",
                description="Marker ID whitelist; -1 keeps all.",
            ),
            DeclareLaunchArgument(
                "marker_roles",
                # One marker now, on the UGV: DICT_4X4_50, id 1, 0.22 m
                # outer border. The survivor marker was taken off the
                # hardware, so nothing should be filed under that role.
                default_value="1:ugv",
                description="ID:role pairs for the UGV and survivor markers.",
            ),
            DeclareLaunchArgument(
                "marker_hold_seconds",
                default_value="0.0",
                description="Continuous detection required to confirm a marker; "
                "0 records it on the first read.",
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
                    "imu": LaunchConfiguration("imu"),
                    "imu_topic": LaunchConfiguration("imu_topic"),
                    "cor_nndr": LaunchConfiguration("cor_nndr"),
                    "odom_strategy": LaunchConfiguration("odom_strategy"),
                    "feature_type": LaunchConfiguration("feature_type"),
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
                    "imu": LaunchConfiguration("imu"),
                    "imu_topic": LaunchConfiguration("imu_topic"),
                    "gravity_sigma": LaunchConfiguration("gravity_sigma"),
                },
            ),
            OpaqueFunction(
                function=_aruco_group,
                condition=IfCondition(LaunchConfiguration("aruco")),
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
