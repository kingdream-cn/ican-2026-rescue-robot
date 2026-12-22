from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from land_clearance_real.dry_bringup import load_navigation, navigation_parameters


def original_parameters():
    params = {name: {'ros__parameters': {'use_sim_time': True}}
              for name in ('map_server', 'amcl', 'controller_server', 'planner_server',
                           'bt_navigator', 'behavior_server')}
    params['local_costmap'] = {'local_costmap': {'ros__parameters': {'use_sim_time': True}}}
    params['behavior_server']['ros__parameters']['behavior_plugins'] = ['backup', 'spin']
    return params


def test_dry_navigation_has_no_motion_recovery_and_preserves_original():
    source = original_parameters(); before = deepcopy(source)
    result = navigation_parameters(source, '/map.yaml', '/dry.xml')
    assert source == before
    assert result['behavior_server']['ros__parameters']['behavior_plugins'] == ['wait']
    assert result['amcl']['ros__parameters']['set_initial_pose'] is False
    assert result['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] == '/dry.xml'
    assert result['local_costmap']['local_costmap']['ros__parameters']['use_sim_time'] is False


def test_map_image_required(tmp_path):
    nav, map_path, tree = (tmp_path/n for n in ('nav.yaml', 'map.yaml', 'tree.xml'))
    nav.write_text(yaml.safe_dump(original_parameters()))
    map_path.write_text('image: map.pgm\n')
    tree.write_text('<root/>')
    with pytest.raises(ValueError, match='image'):
        load_navigation(nav, map_path, tree)
    (tmp_path/'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    assert load_navigation(nav, map_path, tree)['map_server']['ros__parameters']['yaml_filename'] == str(map_path)


def test_missing_navigation_node_refused():
    params = original_parameters(); del params['controller_server']
    with pytest.raises(ValueError, match='controller_server'):
        navigation_parameters(params, '/map', '/tree')


def test_packaged_bt_has_only_path_planning_and_following():
    tree = ET.parse(Path(__file__).parents[1]/'behavior_trees/navigate_dry.xml')
    tags = {e.tag for e in tree.iter()}
    assert tags == {'root', 'BehaviorTree', 'PipelineSequence', 'RateController',
                    'ComputePathToPose', 'FollowPath'}
