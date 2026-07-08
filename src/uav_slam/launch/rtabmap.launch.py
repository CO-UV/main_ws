"""RTAB-Map SLAM. Consumes EKF odom (/odometry/filtered); owns map -> odom TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_node(context, *args, **kwargs):
    delete_db = LaunchConfiguration("delete_db_on_start").perform(context)
    node_args = ["--delete_db_on_start"] if delete_db.lower() == "true" else []

    node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        parameters=[
            {
                "frame_id": "base_link",
                "subscribe_depth": True,
                "subscribe_rgbd": False,
                "approx_sync": True,
                "wait_for_transform": 0.3,
                "Rtabmap/DetectionRate": "1.0",
                "RGBD/NeighborLinkRefining": "true",
                "Mem/IncrementalMemory": "true",
            }
        ],
        remappings=[
            ("rgb/image", LaunchConfiguration("rgb_topic")),
            ("depth/image", LaunchConfiguration("depth_topic")),
            ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
            ("odom", LaunchConfiguration("odom_topic")),
            ("imu", LaunchConfiguration("imu_topic")),
        ],
        arguments=node_args,
    )
    return [node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rgb_topic", default_value="/main/uav/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                # Registered depth (aligned to color) from depth_registration.launch.py.
                "depth_topic",
                default_value="/main/uav/camera/depth_registered/image_rect",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/uav/camera/color/camera_info",
            ),
            DeclareLaunchArgument("odom_topic", default_value="/odometry/filtered"),
            DeclareLaunchArgument("imu_topic", default_value="/uav/imu"),
            DeclareLaunchArgument(
                "delete_db_on_start",
                default_value="true",
                description="Wipe rtabmap.db at start for a fresh map.",
            ),
            OpaqueFunction(function=_make_node),
        ]
    )
