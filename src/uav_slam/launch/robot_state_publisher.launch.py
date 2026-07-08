"""Publish the static sensor TF tree from the S500 URDF (xacro).

Owns: base_link <-> {camera links/optical frames, imu_link}. Does NOT own
odom->base_link (EKF) or map->odom (RTAB-Map).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_urdf = PathJoinSubstitution(
        [FindPackageShare("uav_slam"), "urdf", "s500_real.urdf.xacro"]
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
