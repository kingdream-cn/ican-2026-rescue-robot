"""Hardware standby and dry navigation only; no executor driver is launched."""
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from land_clearance_real.configuration import load_config
from land_clearance_real.dry_bringup import load_navigation


def launch_stack(context):
    share = Path(get_package_share_directory('land_clearance_real'))
    get = lambda key: LaunchConfiguration(key).perform(context)
    # Validate every file before returning any hardware launch action.
    load_config(get('config_dir'))
    params = load_navigation(get('nav_params'), get('map'),
                             share/'behavior_trees/navigate_dry.xml')
    temporary = tempfile.NamedTemporaryFile(mode='w', prefix='ican-dry-nav-',
                                           suffix='.yaml', delete=False)
    with temporary:
        yaml.safe_dump(params, temporary)
    parameter_path = Path(temporary.name)
    nodes = []
    for package, executable, name in (
            ('nav2_map_server', 'map_server', 'map_server'),
            ('nav2_amcl', 'amcl', 'amcl'),
            ('nav2_controller', 'controller_server', 'controller_server'),
            ('nav2_planner', 'planner_server', 'planner_server'),
            ('nav2_behaviors', 'behavior_server', 'behavior_server'),
            ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator')):
        nodes.append(Node(package=package, executable=executable, name=name,
                          output='screen', parameters=[str(parameter_path)],
                          remappings=[('cmd_vel', '/cmd_vel_nav'), ('scan', '/scan_filtered')]))
    for group, names in (
            ('localization', ['map_server', 'amcl']),
            ('navigation', ['controller_server', 'planner_server',
                            'behavior_server', 'bt_navigator'])):
        nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                          name='lifecycle_manager_'+group, output='screen',
                          parameters=[{'use_sim_time': False, 'autostart': True,
                                       'node_names': names, 'bond_timeout': 30.}]))
    def remove_parameters(_context, *args, **kwargs):
        parameter_path.unlink(missing_ok=True)
        return []
    # A node exiting unexpectedly must terminate this bringup, not leave a partial stack.
    exits = [RegisterEventHandler(OnProcessExit(
        target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='dry navigation node exited'))]))
        for node in nodes]
    platform = Path(get_package_share_directory('ican_bringup'))/'launch/platform.launch.py'
    safety = share/'launch/safety.launch.py'
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_parameters)])),
        *exits,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(safety)),
            launch_arguments={'config_dir': get('config_dir'), 'enable_ground_vision': 'true',
                              'model_path': get('model_path')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(platform)),
            launch_arguments={'enable_slam': 'false', 'enable_rviz': 'false',
                              'enable_speech': 'true', 'use_sim_time': 'false',
                              'use_imu': 'false'}.items()),
        *nodes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', description='External team calibration directory'),
        DeclareLaunchArgument('map', description='Operator-confirmed map YAML'),
        DeclareLaunchArgument('nav_params', description='Original Nav2 parameters YAML'),
        DeclareLaunchArgument('model_path', default_value='', description='Optional ground ONNX model'),
        OpaqueFunction(function=launch_stack),
    ])
