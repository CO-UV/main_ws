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

    params = {
        "frame_id": "base_link",
        "approx_sync": True,
        # Measured live: color 15fps / depth 9fps, nearest color-depth
        # interval median 15ms / max 52ms. 20ms dropped ~34% of depth
        # frames; 50ms keeps ~98%.
        "approx_sync_max_interval": 0.05,
        "wait_imu_to_init": use_imu,
        "publish_tf": publish_tf,
        # Frames arrive over WiFi in bursts (arrival gap << stamp gap), so the
        # default "keep only newest" drops intermediate frames and compares
        # non-consecutive frames -> VO can't get inliers. false = process in
        # order so tracking sees consecutive frames.
        "always_process_most_recent_frame": process_recent_only,
        "Odom/Strategy": "0",
        # The Wi-Fi RGB-D stream is sparse (depth ~5-9 Hz). Requiring RTAB-Map's
        # default 20 visual inliers prevented initialization even when 7 valid
        # inliers were observed. Six is a practical floor for PnP while still
        # rejecting the repeated 0-inlier matches seen in the failure log.
        "Vis/MinInliers": "6",
        "Vis/MaxFeatures": "1000",
        # Clear the frame-to-map state after consecutive failures so a bad
        # initial reference does not make every later frame compare to node -1.
        "Odom/ResetCountdown": "3",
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
                default_value="/uav/camera/color/camera_info",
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
            OpaqueFunction(function=_make_node),
        ]
    )
