import copy
import math
from pathlib import Path

import pytest
import yaml

from land_clearance_real.safety import GuardPolicy, limit_planar
from land_clearance_real.geometry import inside_point
from land_clearance_real.configuration import load_config

CONFIG = Path(__file__).parents[1] / 'config'
FOOT = {'half_length': .22, 'half_width': .16, 'x_offset': 0., 'y_offset': 0.}
BOX = {'length': .53, 'width': .38, 'margin': .01}
HOME = {'x': 0., 'y': 0., 'yaw_rad': 0., 'box_yaw_rad': 0.}


def moving_policy():
    p = GuardPolicy()
    p.odometry(0., 0., 0., 10.)
    p.select('nav', 10.)
    p.command('nav', (.3, .3, .1), 10.)
    return p


@pytest.mark.parametrize('angle', range(0, 360, 15))
def test_vector_limit_preserves_direction(angle):
    a = math.radians(angle)
    x, y = limit_planar(math.cos(a), math.sin(a))
    assert math.hypot(x, y) == pytest.approx(.45)
    assert x == pytest.approx(.45*math.cos(a))
    assert y == pytest.approx(.45*math.sin(a))


@pytest.mark.parametrize('maximum', [0., -.1, .450001, float('inf'), float('nan'), True])
def test_invalid_limit_is_rejected(maximum):
    with pytest.raises(ValueError):
        GuardPolicy(maximum)


def test_launch_and_unselected_commands_cannot_move():
    p = GuardPolicy()
    p.command('nav', (.4, 0., 0.), 10.)
    p.odometry(0., 0., 0., 10.)
    assert p.output(10.) == (0., 0., 0.)


def test_nav_stop_nav_needs_a_new_command():
    p = moving_policy()
    assert p.output(10.01)[0] > 0
    p.select('stop', 10.02)
    p.command('nav', (.4, 0., 0.), 10.03)
    p.select('nav', 10.04)
    assert p.output(10.04) == (0., 0., 0.)
    p.command('nav', (.2, 0., 0.), 10.05)
    assert p.output(10.05)[0] == .2


def test_same_mode_heartbeat_does_not_erase_a_fresh_command():
    p = moving_policy()
    p.select('nav', 10.01)
    assert p.output(10.02)[0] > 0


@pytest.mark.parametrize('x,y,z', [(.49, 0., 0.), (.35, .35, 0.),
                                 (float('nan'), 0., 0.), (0., 0., float('inf'))])
def test_first_bad_sample_brakes_without_waiting_for_the_third(x, y, z):
    p = moving_policy()
    assert p.odometry(x, y, z, 10.01)
    assert not p.emergency
    assert p.output(10.01) == (0., 0., 0.)
    p.odometry(0., 0., 0., 10.02)
    assert p.output(10.02) == (0., 0., 0.)  # Recovery cannot restore the old command.


def test_three_consecutive_bad_samples_latch_the_stop():
    p = moving_policy()
    for i in range(3):
        p.odometry(.5, 0., 0., 10.01+i*.01)
    assert p.emergency
    p.odometry(0., 0., 0., 10.04)
    p.command('nav', (.2, 0., 0.), 10.05)
    assert p.output(10.05) == (0., 0., 0.)


def test_separate_glitches_do_not_count_as_consecutive():
    p = moving_policy()
    for i in range(5):
        p.odometry(.5, 0., 0., 10.+i*.02)
        p.odometry(0., 0., 0., 10.01+i*.02)
    assert not p.emergency


@pytest.mark.parametrize('kind', ['command', 'mode', 'odom'])
def test_stale_source_stops_and_clears_old_commands(kind):
    p = moving_policy()
    now = 10.6
    if kind != 'mode':
        p.select('nav', now)
    if kind != 'odom':
        p.odometry(0., 0., 0., now)
    if kind != 'command':
        p.command('nav', (.3, 0., 0.), now)
    assert p.output(now) == (0., 0., 0.)
    assert not p.inputs


def test_rotated_box_and_body_fit_in_map_frame():
    box_pose = {**HOME, 'x': 3., 'y': 4., 'box_yaw_rad': math.pi/2}
    assert inside_point((3., 4., math.pi/2), box_pose, FOOT, BOX)
    assert not inside_point((3., 4., 0.), box_pose, FOOT, BOX)


def test_center_inside_does_not_imply_four_vertices_inside():
    assert inside_point((0., 0., 0.), HOME, FOOT, BOX)
    assert not inside_point((.05, 0., 0.), HOME, FOOT, BOX)
    assert not inside_point((0., .025, 0.), HOME, FOOT, BOX)


def test_body_offset_and_margin_are_used():
    assert not inside_point((0., 0., 0.), HOME, {**FOOT, 'x_offset': .05}, BOX)
    assert not inside_point((float('nan'), 0., 0.), HOME, FOOT, BOX)


def test_agreed_example_config_remains_uncalibrated():
    mission, control = load_config(CONFIG)
    assert mission['calibrated'] is False
    assert control['maximum_speed'] == .45
    assert set(mission['points']) == {1, 2, 3, 4}


@pytest.mark.parametrize('change', ['angle', 'nan', 'missing_point', 'bool_key', 'speed', 'calibrated', 'size'])
def test_config_rejects_unsafe_inputs(tmp_path, change):
    mission = yaml.safe_load((CONFIG/'mission_points.yaml').read_text())
    control = yaml.safe_load((CONFIG/'control_calib.yaml').read_text())
    if change == 'angle':
        mission['home']['yaw_rad'] = 90
    elif change == 'nan':
        mission['points'][1]['shoot']['x'] = float('nan')
    elif change == 'missing_point':
        del mission['points'][4]
    elif change == 'bool_key':
        point = mission['points'].pop(1)
        mission['points'][True] = point
    elif change == 'speed':
        control['maximum_speed'] = .49
    elif change == 'calibrated':
        mission['calibrated'] = 'true'
    elif change == 'size':
        mission['robot_footprint']['half_width'] = 1.
    (tmp_path/'mission_points.yaml').write_text(yaml.safe_dump(mission))
    (tmp_path/'control_calib.yaml').write_text(yaml.safe_dump(control))
    with pytest.raises(ValueError):
        load_config(tmp_path)
