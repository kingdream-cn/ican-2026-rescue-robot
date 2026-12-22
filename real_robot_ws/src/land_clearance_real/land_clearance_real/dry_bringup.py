"""Build isolated dry-navigation parameters without modifying the original stack."""
from copy import deepcopy
from pathlib import Path

import yaml


def navigation_parameters(source, map_path, tree_path):
    params = deepcopy(source)
    if not isinstance(params, dict):
        raise ValueError('navigation parameters must be a mapping')
    for name in ('map_server', 'amcl', 'controller_server', 'planner_server',
                 'bt_navigator', 'behavior_server'):
        if not isinstance(params.get(name, {}).get('ros__parameters'), dict):
            raise ValueError('missing navigation node parameters: ' + name)
    # All nested costmaps and nodes must use hardware time too.
    def wall_time(value):
        if isinstance(value, dict):
            for key, item in value.items():
                if key == 'ros__parameters' and isinstance(item, dict):
                    item['use_sim_time'] = False
                wall_time(item)
    wall_time(params)
    params['map_server']['ros__parameters']['yaml_filename'] = str(map_path)
    amcl = params['amcl']['ros__parameters']
    amcl.update(set_initial_pose=False, always_reset_initial_pose=False,
                base_frame_id='base_footprint', global_frame_id='map', odom_frame_id='odom')
    bt = params['bt_navigator']['ros__parameters']
    bt.update(default_nav_to_pose_bt_xml=str(tree_path),
              default_nav_through_poses_bt_xml=str(tree_path),
              global_frame='map', robot_base_frame='base_footprint', odom_topic='/odom')
    behavior = params['behavior_server']['ros__parameters']
    behavior['behavior_plugins'] = ['wait']
    behavior['wait'] = {'plugin': 'nav2_behaviors/Wait'}
    return params


def load_navigation(nav_path, map_path, tree_path):
    nav_path, map_path, tree_path = map(Path, (nav_path, map_path, tree_path))
    for path in (nav_path, map_path, tree_path):
        if not path.is_file():
            raise ValueError('required file is missing: ' + str(path))
    map_data = yaml.safe_load(map_path.read_text())
    image = map_data.get('image') if isinstance(map_data, dict) else None
    if not isinstance(image, str) or not (map_path.parent/image).is_file():
        raise ValueError('map YAML image is missing')
    return navigation_parameters(yaml.safe_load(nav_path.read_text()),
                                 map_path.resolve(), tree_path.resolve())
