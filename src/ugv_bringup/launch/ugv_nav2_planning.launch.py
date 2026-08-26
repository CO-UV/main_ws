"""Launch a static Nav2 global planner for a generated UGV map."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('ugv_bringup')
    default_params = os.path.join(share, 'config', 'global_planner.yaml')
    default_rviz = os.path.join(share, 'rviz', 'nav2_global_planning.rviz')

    map_yaml = LaunchConfiguration('map')
    # robot_radius lives inside the costmap's own parameter namespace, so it
    # can only be overridden by rewriting the file the servers read.
    params_file = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'robot_radius': LaunchConfiguration('robot_radius')},
        convert_types=True,
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_rviz = LaunchConfiguration('launch_rviz')
    cloud_topic = LaunchConfiguration('cloud_topic')
    marker_topic = LaunchConfiguration('marker_topic')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='ugv_nav2_planning_rviz',
        output='screen',
        condition=IfCondition(launch_rviz),
        arguments=[
            '-d', default_rviz,
            '--ros-args',
            '-r', ['/rtabmap_db/cloud_all:=', cloud_topic],
            '-r', ['/rtabmap_db/markers:=', marker_topic],
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            description='Absolute path to the generated Nav2 map YAML',
        ),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument(
            'robot_radius',
            default_value='0.16',
            description='Inscribed radius used for the untraversable band '
            'around obstacles. Raise to the circumscribed radius (0.22) for a '
            'circular chassis.',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/rtabmap_db/cloud_all'
        ),
        DeclareLaunchArgument(
            'marker_topic',
            default_value='/rtabmap_db/markers',
            description='Confirmed ArUco markers placed on the levelled map',
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                params_file,
                {'yaml_filename': map_yaml, 'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='ugv_bringup',
            executable='global_path_requester',
            name='ugv_global_path_requester',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_ugv_planning',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['map_server', 'planner_server'],
            }],
        ),
        rviz_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=rviz_node,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='UGV Nav2 planning RViz was closed'
                        )
                    )
                ],
            )
        ),
    ])
