"""Publish the static camera TF tree from the camera-only URDF (xacro).

Owns base_link <-> camera/optical frames. Visual odometry owns
odom -> base_link and RTAB-Map owns map -> odom.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_urdf = PathJoinSubstitution(
        [FindPackageShare("uav_slam"), "urdf", "camera_only.urdf.xacro"]
    )

    model_arg = DeclareLaunchArgument(
        "model", default_value=default_urdf, description="Path to robot xacro/urdf."
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="false", description="Use /clock if true."
    )

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]), value_type=str
    )

    return LaunchDescription(
        [
            model_arg,
            use_sim_time_arg,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                    }
                ],
            ),
        ]
    )
