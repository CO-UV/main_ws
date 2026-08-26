"""
Run the ArUco detector against the main-PC color stream.

    ros2 launch uav_aruco aruco_detector.launch.py marker_length:=0.15
    ros2 launch uav_aruco aruco_detector.launch.py allowed_ids:="1,2"

By default a marker is recorded the moment it is read; raise hold_seconds
and min_samples to require it to stay in view first.
Confirmed markers append to marker_log_path in the odometry frame, which is
what the map post-processing needs; leave it empty to detect without saving.

View the annotated result:
    ros2 run rqt_image_view rqt_image_view /main/aruco/debug_image
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _float(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _int(name):
    return ParameterValue(LaunchConfiguration(name), value_type=int)


def _bool(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _str(name):
    return ParameterValue(LaunchConfiguration(name), value_type=str)


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "image_topic", default_value="/main/uav/camera/color/image_raw"
        ),
        DeclareLaunchArgument(
            "camera_info_topic",
            default_value="/main/uav/camera/color/camera_info",
            description="Locally republished CameraInfo, stamped to the images.",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="/main/uav/camera/depth_registered/image_rect",
        ),
        DeclareLaunchArgument("use_depth", default_value="true"),
        DeclareLaunchArgument("dictionary", default_value="DICT_4X4_50"),
        DeclareLaunchArgument(
            "marker_length",
            default_value="0.181",
            description="OUTER black-border side length in metres (measured: 18.1 cm).",
        ),
        DeclareLaunchArgument(
            "allowed_ids",
            default_value="-1",
            description="Marker ID whitelist, comma-separated; -1 keeps all (e.g. 1 or 1,2).",
        ),
        DeclareLaunchArgument(
            "marker_roles",
            default_value="1:ugv,2:survivor",
            description="ID:role pairs; set these to the printed marker IDs.",
        ),
        DeclareLaunchArgument("near_m", default_value="1.0"),
        DeclareLaunchArgument("far_m", default_value="3.0"),
        DeclareLaunchArgument(
            "reference_frame",
            default_value="odom",
            description="Frame confirmed markers are stored in. Must match the "
            "frame RTAB-Map's exported node poses use.",
        ),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/vo/odom",
            description="Odometry RTAB-Map consumes; markers are anchored to it.",
        ),
        DeclareLaunchArgument(
            "odom_source",
            default_value="topic",
            description="'topic' anchors markers on odom_topic (the pose "
            "RTAB-Map records); 'tf' reverts to a transform lookup, which "
            "another publisher of the odometry child frame can take over.",
        ),
        DeclareLaunchArgument("odom_child_frame", default_value="base_link"),
        DeclareLaunchArgument(
            "max_odom_gap_seconds",
            default_value="0.3",
            description="Largest odometry gap a sighting may be interpolated "
            "across; wider gaps drop the sighting instead of guessing.",
        ),
        DeclareLaunchArgument(
            "cross_check_settle_seconds",
            default_value="1.0",
            description="Seconds after an odometry restart where TF and the "
            "topic may disagree while both catch up.",
        ),
        DeclareLaunchArgument(
            "tf_cross_check_m",
            default_value="0.05",
            description="Report when TF and the odometry topic disagree by more "
            "than this; 0 disables.",
        ),
        DeclareLaunchArgument(
            "max_position_spread_m",
            default_value="0.20",
            description="Refuse a confirmation whose samples scatter more than "
            "this; 0 disables.",
        ),
        DeclareLaunchArgument(
            "hold_seconds",
            default_value="0.0",
            description="Continuous detection required before a marker counts. "
            "0 with min_samples=1 records it on the first read.",
        ),
        DeclareLaunchArgument(
            "max_gap_seconds",
            default_value="0.5",
            description="Detection gap that breaks the run and restarts the clock.",
        ),
        DeclareLaunchArgument(
            "min_samples",
            default_value="1",
            description="Minimum frames in a run. Above 1, two stray sightings "
            "straddling the window cannot confirm a marker.",
        ),
        DeclareLaunchArgument("tf_timeout_seconds", default_value="1.0"),
        DeclareLaunchArgument(
            "status_period_seconds",
            default_value="5.0",
            description="How often to log what the detector is seeing; "
            "0 disables.",
        ),
        DeclareLaunchArgument(
            "marker_log_path",
            default_value="",
            description="JSONL file confirmed markers append to; empty disables saving.",
        ),
    ]

    node = Node(
        package="uav_aruco",
        executable="aruco_detector_node",
        name="aruco_detector_node",
        output="screen",
        parameters=[
            {
                "image_topic": LaunchConfiguration("image_topic"),
                "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                "depth_topic": LaunchConfiguration("depth_topic"),
                "use_depth": _bool("use_depth"),
                "dictionary": LaunchConfiguration("dictionary"),
                "marker_length": _float("marker_length"),
                "allowed_ids": _str("allowed_ids"),
                "marker_roles": _str("marker_roles"),
                "near_m": _float("near_m"),
                "far_m": _float("far_m"),
                "reference_frame": LaunchConfiguration("reference_frame"),
                "map_frame": LaunchConfiguration("map_frame"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "odom_source": LaunchConfiguration("odom_source"),
                "odom_child_frame": LaunchConfiguration("odom_child_frame"),
                "max_odom_gap_seconds": _float("max_odom_gap_seconds"),
                "tf_cross_check_m": _float("tf_cross_check_m"),
                "cross_check_settle_seconds": _float("cross_check_settle_seconds"),
                "max_position_spread_m": _float("max_position_spread_m"),
                "hold_seconds": _float("hold_seconds"),
                "max_gap_seconds": _float("max_gap_seconds"),
                "min_samples": _int("min_samples"),
                "tf_timeout_seconds": _float("tf_timeout_seconds"),
                "status_period_seconds": _float("status_period_seconds"),
                "marker_log_path": _str("marker_log_path"),
            }
        ],
    )
    return LaunchDescription(args + [node])
