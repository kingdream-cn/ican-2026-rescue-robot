"""External YAML contracts. Placeholder calibration never authorizes departure."""
import math
from pathlib import Path
import yaml


def number(value, name, positive=False):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or (positive and value <= 0)):
        raise ValueError('invalid finite number: ' + name)
    return float(value)


def pose(value):
    result = {k: number(value[k], k) for k in ('x', 'y', 'yaw_rad')}
    result['box_yaw_rad'] = number(value.get('box_yaw_rad', value['yaw_rad']), 'box_yaw_rad')
    if any(abs(result[k]) > 3.15 for k in ('yaw_rad', 'box_yaw_rad')):
        raise ValueError('pose angles must be radians with absolute value <= 3.15')
    return result


def load_config(directory):
    directory = Path(directory)
    with (directory / 'mission_points.yaml').open() as f:
        mission = yaml.safe_load(f)
    with (directory / 'control_calib.yaml').open() as f:
        control = yaml.safe_load(f)
    if mission.get('frame_id', 'map') != 'map' or type(mission.get('calibrated')) is not bool:
        raise ValueError('map frame and boolean calibrated are required')
    if (set(mission['points']) != {1, 2, 3, 4}
            or any(type(k) is not int for k in mission['points'])):
        raise ValueError('exactly four integer point keys 1..4 are required')
    footprint = mission['robot_footprint']
    for key in ('half_length', 'half_width'):
        footprint[key] = number(footprint[key], key, positive=True)
    for key in ('x_offset', 'y_offset'):
        footprint[key] = number(footprint.get(key, 0.), key)
    box = mission['box_size']
    for key in ('length', 'width'):
        box[key] = number(box[key], key, positive=True)
    box['margin'] = number(box['margin'], 'margin')
    if not 0 <= box['margin'] < min(box['length'], box['width']) / 2:
        raise ValueError('invalid box margin')
    if (2 * footprint['half_length'] > box['length'] - 2 * box['margin']
            or 2 * footprint['half_width'] > box['width'] - 2 * box['margin']):
        raise ValueError('robot cannot fit the configured box')
    mission['home'] = pose(mission['home'])
    if 'return_home' in mission:
        mission['return_home'] = pose(mission['return_home'])
    for option in ('reverse_return', 'turn_after_three'):
        if type(mission.get(option, False)) is not bool:
            raise ValueError(option + ' must be bool')
    for i, point in mission['points'].items():
        expected = 'ring' if i == 1 else ('wheel' if i == 2 else 'moving')
        if point['target_type'] != expected:
            raise ValueError('incorrect target type for point ' + str(i))
        for key in ('approach', 'shoot'):
            point[key] = pose(point[key])
    for key, value in control.items():
        if key == 'allow_recv_stamp_fallback':
            if type(value) is not bool:
                raise ValueError('allow_recv_stamp_fallback must be bool')
        else:
            number(value, key)
    if not 0 < control['fine_min_lin'] <= control['fine_max_lin'] <= control['maximum_speed'] <= .45:
        raise ValueError('require 0 < fine_min_lin <= fine_max_lin <= maximum_speed <= 0.45')
    if not 0 < control['aim_min_ang'] <= control['aim_max_ang'] <= .7:
        raise ValueError('invalid angular limits')
    for key in ('stop_speed_tol', 'stop_rotation_tol', 'recognize_timeout_sec', 'aim_timeout_sec'):
        number(control[key], key, positive=True)
    if control['announce_wait_sec'] < 0:
        raise ValueError('negative announcement wait')
    for key, upper in (('ring_shots', 4), ('dynamic_shots', 1)):
        if type(control[key]) is not int or not 0 <= control[key] <= upper:
            raise ValueError('invalid request budget: ' + key)
    references = mission.get('parking_references', [])
    if references:
        from .box_alignment import BoxReference
        if any(type(point) is not int or point not in mission['points'] for point in references):
            raise ValueError('parking references require valid points')
        mission['parking_references'] = {
            point: BoxReference(directory / f'box{point}.json') for point in references
        }
    return mission, control
