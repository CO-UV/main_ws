"""Reproject the raw depth into the color optical frame (registration).

The UAV publishes UNregistered depth: the depth stream keeps the depth
sensor's own intrinsics/FOV (fx~390) instead of the color camera's (fx~606),
so depth pixels do not line up with color. rgbd_odometry / rtabmap assume
depth is aligned to color and projected with the color camera_info.

depth_image_proc::RegisterNode reprojects depth onto the color image grid
using both camera_infos + the static TF between
uav_realsense_depth_optical_frame and uav_realsense_color_optical_frame
(published by robot_state_publisher from the URDF). Output:
  /main/uav/camera/depth_registered/image_rect  (aligned to color, color intrinsics)
  /main/uav/camera/depth_registered/camera_info

NOTE: the TF uses the URDF's *nominal* d435 extrinsic, not the device's
factory-calibrated one, so alignment is approximate. Good enough to unblock
VO/SLAM; tighten the camera_mount / d435 extrinsic in the URDF if depth
edges visibly lag color.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "color_info_topic",
                default_value="/main/uav/camera/color/camera_info",
            ),
            DeclareLaunchArgument(
                "depth_info_topic",
                default_value="/main/uav/camera/depth/camera_info",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/main/uav/camera/depth/image_rect_raw",
            ),
            DeclareLaunchArgument(
                "registered_topic",
                default_value="/main/uav/camera/depth_registered/image_rect",
            ),
            DeclareLaunchArgument(
                "registered_info_topic",
                default_value="/main/uav/camera/depth_registered/camera_info",
            ),
            ComposableNodeContainer(
                name="depth_registration_container",
                namespace="",
                package="rclcpp_components",
                executable="component_container",
                output="screen",
                composable_node_descriptions=[
                    ComposableNode(
                        package="depth_image_proc",
                        plugin="depth_image_proc::RegisterNode",
                        name="depth_register",
                        remappings=[
                            ("rgb/camera_info", LaunchConfiguration("color_info_topic")),
                            ("depth/camera_info", LaunchConfiguration("depth_info_topic")),
                            ("depth/image_rect", LaunchConfiguration("depth_topic")),
                            (
                                "depth_registered/image_rect",
                                LaunchConfiguration("registered_topic"),
                            ),
                            (
                                "depth_registered/camera_info",
                                LaunchConfiguration("registered_info_topic"),
                            ),
                        ],
                    ),
                ],
            ),
        ]
    )
