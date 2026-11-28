"""RTAB-Map SLAM consuming /vo/odom, with gravity constraints from the FC IMU.

With imu:=true the IMU is attached to every node of the pose graph, and
graph optimisation preserves gravity orientation (Optimizer/GravitySigma,
which is already non-zero by default and supported by the GTSAM strategy
this build uses). A visual-odometry rotation error that tilts the map is
then pulled back at every node, continuously, rather than only at the start.

Gravity fixes roll and pitch only. Yaw has no gravity reference, so heading
drift is untouched by this and the IMU's own magnetic yaw is not consumed.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_node(context, *args, **kwargs):
    delete_db = LaunchConfiguration("delete_db_on_start").perform(context)
    node_args = ["--delete_db_on_start"] if delete_db.lower() == "true" else []
    max_interval = float(
        LaunchConfiguration("approx_sync_max_interval").perform(context)
    )
    use_imu = (
        LaunchConfiguration("imu").perform(context).lower() == "true"
    )

    parameters = {
        "frame_id": "base_link",
        "database_path": LaunchConfiguration("database_path").perform(context),
        "subscribe_depth": True,
        "subscribe_rgbd": False,
        "approx_sync": True,
        "topic_queue_size": int(
            LaunchConfiguration("topic_queue_size").perform(context)
        ),
        "sync_queue_size": int(
            LaunchConfiguration("sync_queue_size").perform(context)
        ),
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
    if use_imu:
        # Take gravity from the IMU attached to each node rather than from
        # the odometry pose: Mem/UseOdomGravity assumes the odometry is
        # already a gravity-aligned VIO, and ours is vision-only even when
        # its origin was levelled at startup.
        parameters["Mem/UseOdomGravity"] = "false"
        # Explicit rather than inherited. The default is already 0.3, but a
        # value this consequential should not be invisible in the launch
        # file - it sets how hard the graph is pulled back towards level.
        parameters["Optimizer/GravitySigma"] = LaunchConfiguration(
            "gravity_sigma"
        ).perform(context)
    if max_interval > 0.0:
        parameters["approx_sync_max_interval"] = max_interval

    remappings = [
        ("rgb/image", LaunchConfiguration("rgb_topic")),
        ("depth/image", LaunchConfiguration("depth_topic")),
        ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
        ("odom", LaunchConfiguration("odom_topic")),
    ]
    if use_imu:
        remappings.append(("imu", LaunchConfiguration("imu_topic")))
    node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        # Without this the node runs in the root namespace and publishes
        # /cloud_map, /mapData and /info, which no RViz config or monitor in
        # this workspace subscribes to. Every consumer expects /rtabmap/*.
        namespace="rtabmap",
        output="screen",
        parameters=[parameters],
        remappings=remappings,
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
                default_value="/main/uav/camera/color/camera_info",
            ),
            DeclareLaunchArgument("odom_topic", default_value="/vo/odom"),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.0",
                description="Maximum RGB-depth stamp difference; 0 keeps the "
                "RTAB-Map default.",
            ),
            DeclareLaunchArgument("topic_queue_size", default_value="10"),
            DeclareLaunchArgument("sync_queue_size", default_value="10"),
            DeclareLaunchArgument(
                "database_path",
                default_value="~/.ros/rtabmap.db",
                description="Absolute path of the RTAB-Map database.",
            ),
            DeclareLaunchArgument(
                "delete_db_on_start",
                default_value="true",
                description="Wipe rtabmap.db at start for a fresh map.",
            ),
            DeclareLaunchArgument(
                "imu",
                default_value="true",
                description="Add IMU gravity constraints to the pose graph.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/uav/imu",
                description="FC IMU. Its frame_id must exist in the URDF.",
            ),
            DeclareLaunchArgument(
                "gravity_sigma",
                default_value="0.3",
                description="Gravity constraint sigma; 0 disables it.",
            ),
            OpaqueFunction(function=_make_node),
        ]
    )
