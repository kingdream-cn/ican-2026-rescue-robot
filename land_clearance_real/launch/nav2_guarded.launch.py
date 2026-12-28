"""Guarded Nav2 launch reusing official ican_example_nav2 params/map.

Safety isolation verified against the real robot on 2026-12-22:
  1. Official navigation.launch.py starts velocity_smoother (publishes /cmd_vel)
     and behavior_server (5 publishers on /cmd_vel) -> total 6 publishers on /cmd_vel.
  2. We omit velocity_smoother and behavior_server. The controller publishes /cmd_vel_nav
     and velocity_guard is the SOLE publisher on /cmd_vel (Publisher count = 1).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    example_share = get_package_share_directory('ican_example_nav2')
    default_map = os.path.join(example_share, 'maps', 'land_shoot_map.yaml')
    default_params = os.path.join(example_share, 'config', 'nav2_params.yaml')
    safe_through_poses_xml = os.path.join(
        get_package_share_directory('land_clearance_real'), 'config',
        'navigate_through_poses_no_spin_recovery.xml')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    bond_timeout = LaunchConfiguration('bond_timeout')
    publish_initial_pose = LaunchConfiguration('publish_initial_pose')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml,
            'autostart': autostart,
        },
        convert_types=True,
    )

    localization_nodes = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[configured_params],
            remappings=remappings,
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[configured_params],
            # nav2_amcl hardcodes subscription topic 'scan' in Humble.
            remappings=remappings + [('scan', 'scan_filtered')],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': ['map_server', 'amcl']},
                {'bond_timeout': bond_timeout},
            ],
        ),
    ]

    # Notice: velocity_smoother and behavior_server are intentionally omitted:
    #   - navigate_no_spin_recovery.xml only uses ClearEntireCostmap (no Spin/BackUp/Wait);
    #   - velocity_guard bridges /cmd_vel_nav -> /cmd_vel as the SOLE publisher.
    navigation_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_params, {
                'general_goal_checker.xy_goal_tolerance': 0.16,
                'general_goal_checker.yaw_goal_tolerance': 0.12,
            }],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
            remappings=remappings,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params, {'default_nav_through_poses_bt_xml': safe_through_poses_xml}],
            remappings=remappings,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': [
                    'controller_server',
                    'planner_server',
                    'bt_navigator',
                ]},
                {'bond_timeout': bond_timeout},
            ],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('bond_timeout', default_value='30.0'),
        DeclareLaunchArgument('publish_initial_pose', default_value='true'),
        DeclareLaunchArgument('localization_only', default_value='false'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        *localization_nodes,
        GroupAction(actions=navigation_nodes,
                    condition=UnlessCondition(LaunchConfiguration('localization_only'))),
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ican_example_nav2',
                    executable='ican_initial_pose_node',
                    output='screen',
                    condition=IfCondition(publish_initial_pose),
                    parameters=[{
                        'use_sim_time': False,
                        'x': initial_x,
                        'y': initial_y,
                        'yaw': initial_yaw,
                    }],
                )
            ],
        ),
    ])
