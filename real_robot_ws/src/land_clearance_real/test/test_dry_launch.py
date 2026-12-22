"""Construct launch actions only; never start processes or hardware."""
import importlib.util
from pathlib import Path

import pytest
import yaml

pytest.importorskip('launch_ros')
from launch import LaunchContext

ROOT = Path(__file__).parents[1]


def load_launch(name):
    spec = importlib.util.spec_from_file_location(name, ROOT/'launch'/name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_full_dry_launch_routes_velocity_and_omits_executor(tmp_path, monkeypatch):
    module = load_launch('dry_match.launch.py')
    nav = tmp_path/'nav.yaml'; map_path = tmp_path/'map.yaml'
    nav.write_text(yaml.safe_dump({n: {'ros__parameters': {}}
        for n in ('map_server', 'amcl', 'controller_server', 'planner_server',
                  'bt_navigator', 'behavior_server')}))
    map_path.write_text('image: map.pgm\n')
    (tmp_path/'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda p: str(ROOT if p == 'land_clearance_real' else tmp_path))
    records = []
    real_node = module.Node
    def record_node(**kwargs):
        records.append(kwargs)
        return real_node(**kwargs)
    monkeypatch.setattr(module, 'Node', record_node)
    context = LaunchContext()
    context.launch_configurations.update(config_dir=str(ROOT/'config'),
        map=str(map_path), nav_params=str(nav), model_path='')
    actions = module.launch_stack(context)
    assert actions
    assert {r['package'] for r in records} == {
        'nav2_map_server', 'nav2_amcl', 'nav2_controller', 'nav2_planner',
        'nav2_behaviors', 'nav2_bt_navigator', 'nav2_lifecycle_manager'}
    for record in records:
        if record['name'] in ('controller_server', 'behavior_server'):
            assert ('cmd_vel', '/cmd_vel_nav') in record['remappings']
    generated = Path(records[0]['parameters'][0])
    try:
        parameters = yaml.safe_load(generated.read_text())
        assert parameters['behavior_server']['ros__parameters']['behavior_plugins'] == ['wait']
    finally:
        generated.unlink()


def test_safety_launch_has_guard_manual_gate_and_ground_only(monkeypatch):
    module = load_launch('safety.launch.py')
    records = []; real_node = module.Node
    def record_node(**kwargs):
        records.append(kwargs)
        return real_node(**kwargs)
    monkeypatch.setattr(module, 'Node', record_node)
    context = LaunchContext()
    context.launch_configurations.update(config_dir=str(ROOT/'config'),
        enable_ground_vision='true', model_path='')
    assert module.launch_nodes(context)
    assert {r['executable'] for r in records} == {'velocity_guard', 'competition_node', 'ground_vision'}
    mission = next(r for r in records if r['executable'] == 'competition_node')
    assert mission['parameters'][0]['dry_run'] is True
