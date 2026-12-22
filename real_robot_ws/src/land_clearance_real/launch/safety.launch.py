"""Safety foundation only. The official hardware/Nav2 stack is started separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from land_clearance_real.configuration import load_config


def launch_nodes(context):
    config_dir = LaunchConfiguration('config_dir').perform(context)
    _, control = load_config(config_dir)
    nodes = [
        Node(package='land_clearance_real', executable='velocity_guard',
             output='screen', parameters=[{'use_sim_time': False,
                                           'maximum_speed': control['maximum_speed'],
                                           'check_other_publishers': True,
                                           'nav_cmd_vel_topic': '/cmd_vel_nav'}]),
        Node(package='land_clearance_real', executable='competition_node',
             output='screen', parameters=[{'use_sim_time': False, 'dry_run': True,
                                           'config_dir': config_dir}]),
    ]
    if LaunchConfiguration('enable_ground_vision').perform(context).lower() == 'true':
        nodes.append(Node(package='land_clearance_real', executable='ground_vision',
                          output='screen', parameters=[{'use_sim_time': False,
                          'model_path': LaunchConfiguration('model_path').perform(context)}]))
    return [*[RegisterEventHandler(OnProcessExit(target_action=node,
              on_exit=[EmitEvent(event=Shutdown(reason='team safety/perception node exited'))]))
              for node in nodes], *nodes]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=
                              get_package_share_directory('land_clearance_real') + '/config'),
        DeclareLaunchArgument('enable_ground_vision', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('model_path', default_value=''),
        OpaqueFunction(function=launch_nodes),
    ])
