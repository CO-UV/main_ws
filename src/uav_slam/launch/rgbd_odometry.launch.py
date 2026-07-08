"""Visual Odometry from RGB-D + FC IMU init -> /vo/odom (no TF; EKF owns it)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rgb_topic = LaunchConfiguration("rgb_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    camera_info_topic = LaunchConfiguration("camera_info_topic")
    imu_topic = LaunchConfiguration("imu_topic")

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
            Node(
                package="rtabmap_odom",
                executable="rgbd_odometry",
                name="rgbd_odometry",
                output="screen",
                parameters=[
                    {
                        "frame_id": "base_link",
                        "approx_sync": True,
                        # Measured live: color 15fps / depth 9fps, nearest
                        # color-depth interval median 15ms / max 52ms. At 20ms
                        # ~34% of depth frames were dropped; 50ms keeps ~98%.
                        "approx_sync_max_interval": 0.05,
                        "wait_imu_to_init": True,
                        "publish_tf": False,  # EKF owns odom->base_link
                        "Odom/Strategy": "0",
                        "Vis/MaxFeatures": "1000",
                    }
                ],
                remappings=[
                    ("rgb/image", rgb_topic),
                    ("depth/image", depth_topic),
                    ("rgb/camera_info", camera_info_topic),
                    ("imu", imu_topic),
                    ("odom", "/vo/odom"),
                ],
            ),
        ]
    )
