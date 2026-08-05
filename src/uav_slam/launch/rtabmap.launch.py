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
                "Mem/IncrementalMemory": "true",
                "RGBD/NeighborLinkRefining": "true",
                # --- loop closure tuning: reduce ghosting/double-walls by
                # firing more (and accepting more) drift corrections. ---
                # Local loop closures when we re-enter a previously mapped area
                # (corrects drift even without recognizing the exact same image).
                "RGBD/ProximityBySpace": "true",
                "RGBD/ProximityByTime": "false",
                # More detection attempts per second (was 1.0).
                "Rtabmap/DetectionRate": "2.0",
                # Denser pose graph -> more revisit/closure opportunities.
                "RGBD/LinearUpdate": "0.05",   # add a node every ~5 cm (def 0.1)
                "RGBD/AngularUpdate": "0.05",  # add a node every ~3 deg (def 0.1)
                # Accept registration/closures in the sparser down-facing views
                # (we saw closures rejected at "inliers 0..7/20"). Default 20.
                "Vis/MinInliers": "15",
                # Guard against BAD closures: reject any that push the graph
                # optimization error above this (m). Keeps MinInliers=15 safe.
                "RGBD/OptimizeMaxError": "3.0",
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
