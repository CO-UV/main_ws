"""Visual Odometry from RGB-D (+ optional FC IMU) -> /vo/odom.

Two modes, selected by args:
  use_imu:=true  publish_tf:=false  (default) -> drone pipeline: waits for
      /uav/imu to init, publishes no TF (EKF owns odom->base_link).
  use_imu:=false publish_tf:=true            -> camera-only pipeline: pure
      visual odometry, publishes odom->base_link itself (no EKF).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() == "true"


def _make_node(context, *args, **kwargs):
    use_imu = _as_bool(context, "use_imu")
    publish_tf = _as_bool(context, "publish_tf")
    process_recent_only = _as_bool(context, "always_process_most_recent_frame")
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

    params = {
        "frame_id": "base_link",
        "approx_sync": True,
        # Keep this wide while validating the UAV's DQBUF timestamps. Tighten
        # it only after the independent stamp monitor reports a stable p95.
        "approx_sync_max_interval": max_interval,
        "topic_queue_size": topic_queue_size,
        "sync_queue_size": sync_queue_size,
        "wait_imu_to_init": use_imu,
        "publish_tf": publish_tf,
        # Frames arrive over WiFi in bursts (arrival gap << stamp gap), so the
        # default "keep only newest" drops intermediate frames and compares
        # non-consecutive frames -> VO can't get inliers. false = process in
        # order so tracking sees consecutive frames.
        "always_process_most_recent_frame": process_recent_only,
        "Odom/Strategy": "0",
        # RTAB-Map clamps this parameter to 8, so use the real minimum instead
        # of requesting 6 and relying on a runtime correction.
        "Vis/MinInliers": "8",
        "Vis/MaxFeatures": "1000",
        # Camera-only bringup uses a longer grace period because its depth
        # stream can arrive in short bursts.
        "Odom/ResetCountdown": str(reset_countdown),
    }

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
            DeclareLaunchArgument("imu_topic", default_value="/uav/imu"),
            DeclareLaunchArgument(
                "use_imu",
                default_value="true",
                description="Wait for /uav/imu to initialize VO (drone pipeline).",
            ),
            DeclareLaunchArgument(
                "publish_tf",
                default_value="false",
                description="Publish odom->base_link from VO (true when no EKF).",
            ),
            DeclareLaunchArgument(
                "always_process_most_recent_frame",
                default_value="true",
                description="true=drop all but newest frame (default); false="
                "process in order (helps when WiFi delivers frames in bursts).",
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
            OpaqueFunction(function=_make_node),
        ]
    )
