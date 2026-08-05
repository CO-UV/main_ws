"""
Run the ArUco detector against the main-PC color stream.

    ros2 launch uav_aruco aruco_detector.launch.py marker_length:=0.15
    ros2 launch uav_aruco aruco_detector.launch.py allowed_ids:="[1]"

View the annotated result:
    ros2 run rqt_image_view rqt_image_view /main/aruco/debug_image
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "image_topic", default_value="/main/uav/camera/color/image_raw"
        ),
        DeclareLaunchArgument(
            "camera_info_topic", default_value="/uav/camera/color/camera_info"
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
        DeclareLaunchArgument("near_m", default_value="1.0"),
        DeclareLaunchArgument("far_m", default_value="3.0"),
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
                "use_depth": ParameterValue(
                    LaunchConfiguration("use_depth"), value_type=bool
                ),
                "dictionary": LaunchConfiguration("dictionary"),
                "marker_length": ParameterValue(
                    LaunchConfiguration("marker_length"), value_type=float
                ),
                "allowed_ids": ParameterValue(
                    LaunchConfiguration("allowed_ids"), value_type=str
                ),
                "near_m": ParameterValue(
                    LaunchConfiguration("near_m"), value_type=float
                ),
                "far_m": ParameterValue(
                    LaunchConfiguration("far_m"), value_type=float
                ),
            }
        ],
    )
    return LaunchDescription(args + [node])
