"""Visual odometry from registered RGB-D data, initialised against gravity.

Publishes /vo/odom and owns the odom -> base_link TF. No external odometry
filter is part of this pipeline: the IMU is used only to decide which way is
down, never to estimate position.

With imu:=true the node waits for /uav/imu before it starts and aligns the
odom frame with gravity. Without it, odom inherits whatever attitude the
vehicle happened to hold at the first frame, and keeps it for the whole run -
measured at 4.6 to 32 degrees of floor tilt across recent flights, and it is
re-rolled from scratch on every odometry reset.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_node(context, *args, **kwargs):
    max_interval = float(
        LaunchConfiguration("approx_sync_max_interval").perform(context)
    )
    topic_queue_size = int(
        LaunchConfiguration("topic_queue_size").perform(context)
    )
    sync_queue_size = int(
        LaunchConfiguration("sync_queue_size").perform(context)
    )
    reset_countdown = int(
        LaunchConfiguration("odom_reset_countdown").perform(context)
    )
    use_imu = (
        LaunchConfiguration("imu").perform(context).lower() == "true"
    )

    params = {
        "frame_id": "base_link",
        "approx_sync": True,
        # Keep this wide while validating the UAV's DQBUF timestamps. Tighten
        # it only after the independent stamp monitor reports a stable p95.
        "approx_sync_max_interval": max_interval,
        "topic_queue_size": topic_queue_size,
        "sync_queue_size": sync_queue_size,
        "publish_tf": True,
        # Frames arrive over WiFi in bursts (arrival gap << stamp gap), so the
        # default "keep only newest" drops intermediate frames and compares
        # non-consecutive frames -> VO can't get inliers. false = process in
        # order so tracking sees consecutive frames.
        "always_process_most_recent_frame": False,
        "Odom/Strategy": "0",
        # RTAB-Map clamps this parameter to 8, so use the real minimum instead
        # of requesting 6 and relying on a runtime correction.
        "Vis/MinInliers": "8",
        "Vis/MaxFeatures": "1000",
        # Camera-only bringup uses a longer grace period because its depth
        # stream can arrive in short bursts.
        "Odom/ResetCountdown": str(reset_countdown),
    }
    if use_imu:
        # Hold initialisation until an IMU sample has fixed the gravity
        # direction, so odom starts level instead of tilted by however the
        # vehicle was sitting. This also re-runs after an odometry reset,
        # which is where the worst tilts came from.
        params["wait_imu_to_init"] = True

    remappings = [
        ("rgb/image", LaunchConfiguration("rgb_topic")),
        ("depth/image", LaunchConfiguration("depth_topic")),
        ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
        ("odom", "/vo/odom"),
    ]
    if use_imu:
        remappings.append(("imu", LaunchConfiguration("imu_topic")))
    return [
        Node(
            package="rtabmap_odom",
            executable="rgbd_odometry",
            name="rgbd_odometry",
            output="screen",
            parameters=[params],
            remappings=remappings,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rgb_topic", default_value="/main/uav/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                # Registered depth (aligned to color) from depth_registration.launch.py.
                # Use the raw /main/uav/camera/depth/image_rect_raw only if depth is
                # already aligned to color upstream.
                "depth_topic",
                default_value="/main/uav/camera/depth_registered/image_rect",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/main/uav/camera/color/camera_info",
            ),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.05",
                description="Maximum RGB-depth stamp difference in seconds.",
            ),
            DeclareLaunchArgument("topic_queue_size", default_value="10"),
            DeclareLaunchArgument("sync_queue_size", default_value="5"),
            DeclareLaunchArgument(
                "odom_reset_countdown",
                default_value="3",
                description="Consecutive VO failures before automatic reset.",
            ),
            DeclareLaunchArgument(
                "imu",
                default_value="true",
                description="Wait for the IMU and start odom gravity-aligned.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/uav/imu",
                description="FC IMU. Its frame_id must exist in the URDF.",
            ),
            OpaqueFunction(function=_make_node),
        ]
    )
