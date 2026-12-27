"""Team match launch: camera (MJPG + CameraInfo) + velocity_guard + vision_node + competition_node."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import land_clearance_real
from land_clearance_real.configuration import load_config


def launch_nodes(context):
    config_dir = LaunchConfiguration('config_dir').perform(context)
    model_path = LaunchConfiguration('model_path').perform(context)
    calib_file = LaunchConfiguration('calib_file').perform(context)
    dry_run = LaunchConfiguration('dry_run').perform(context).lower() in ('true', '1', 'yes')
    use_mjpg_camera = LaunchConfiguration('use_mjpg_camera').perform(context).lower() in ('true', '1', 'yes')
    max_points = int(LaunchConfiguration('max_points').perform(context))
    _, control = load_config(config_dir)

    nodes = []
    if use_mjpg_camera:
        mjpg_script = str(Path(land_clearance_real.__file__).resolve().parent / 'camera_mjpg_pub.py')
        nodes.append(
            ExecuteProcess(
                cmd=[
                    'python3', '-u', mjpg_script,
                    '--ros-args',
                    '-p', 'use_sim_time:=false',
                    '-p', f'calib_file:={calib_file}',
                ],
                output='screen',
            )
        )
    else:
        nodes.append(
            Node(
                package='land_clearance_real',
                executable='camera_info_pub',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'calib_file': calib_file,
                    'topic': '/camera/camera_info',
                    'frame_id': 'camera_link',
                    'rate_hz': 2.0,
                }],
            )
        )

    nodes.extend([
        Node(
            package='land_clearance_real',
            executable='velocity_guard',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'maximum_speed': control['maximum_speed'],
                'check_other_publishers': True,
                'nav_cmd_vel_topic': '/cmd_vel_nav',
            }],
        ),
        Node(
            package='land_clearance_real',
            executable='vision_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'model_path': model_path,
                'allow_recv_stamp_fallback': control['allow_recv_stamp_fallback'],
            }],
        ),
        Node(
            package='land_clearance_real',
            executable='competition_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'dry_run': dry_run,
                'config_dir': config_dir,
                'max_points': max_points,
            }],
        ),
    ])
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('land_clearance_real'))
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=str(share / 'config' / 'profiles' / 'field1')),
        DeclareLaunchArgument('model_path', default_value=str(share / 'models' / 'ground_cls.onnx')),
        DeclareLaunchArgument('calib_file', default_value=str(share / 'config' / 'camera_info_640x480.yaml')),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('use_mjpg_camera', default_value='true'),
        DeclareLaunchArgument('max_points', default_value='4'),
        OpaqueFunction(function=launch_nodes),
    ])
