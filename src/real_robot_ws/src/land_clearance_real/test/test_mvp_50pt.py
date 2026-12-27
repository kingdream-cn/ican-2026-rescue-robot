"""Tests for 50-point MVP: ONNX preprocessing/gating, field1 profile, zero-shot 4-point route."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from land_clearance_real.configuration import load_config
from land_clearance_real.ground_classifier import (
    BACKGROUND_INDEX,
    INPUT_SIZE,
    NUM_CLASSES,
    decide_ground,
    decode_ros_image,
    preprocess_ground_roi,
    softmax_logits,
    to_rgb,
)
from land_clearance_real.rules import CATEGORIES, PHRASES

PKG_CONFIG = Path(__file__).parents[1] / 'config'
FIELD1_CONFIG = PKG_CONFIG / 'profiles' / 'field1'


def test_guarded_nav2_has_safe_through_poses_bt_xml():
    tree_file = PKG_CONFIG / 'navigate_through_poses_no_spin_recovery.xml'
    tree = ET.parse(tree_file)
    tags = {element.tag for element in tree.iter()}
    assert {'ComputePathThroughPoses', 'FollowPath', 'ClearEntireCostmap'} <= tags
    assert tags.isdisjoint({'Spin', 'BackUp', 'Wait', 'DriveOnHeading'})
    launch = (PKG_CONFIG.parent / 'launch' / 'nav2_guarded.launch.py').read_text()
    assert 'default_nav_through_poses_bt_xml' in launch and tree_file.name in launch


def test_field1_profile_loads_with_zero_shots():
    mission, control = load_config(FIELD1_CONFIG)
    assert type(mission['calibrated']) is bool
    assert control['ring_shots'] == 0
    assert control['dynamic_shots'] == 0
    assert control['maximum_speed'] <= 0.45


def test_default_config_still_has_nonzero_shots_for_stage_one_contract():
    _, control = load_config(PKG_CONFIG)
    assert control['ring_shots'] == 1
    assert control['dynamic_shots'] == 1


def test_to_rgb_and_decode_ros_image_with_step_padding():
    # bgr8 with 4 extra padding bytes per row
    h, w = 20, 30
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    bgr[:, :, 0] = 10   # B
    bgr[:, :, 1] = 20   # G
    bgr[:, :, 2] = 200  # R
    padded = np.pad(bgr.reshape(h, w * 3), ((0, 0), (0, 4)), constant_values=255)
    decoded = decode_ros_image(padded.tobytes(), w, h, w * 3 + 4, 'bgr8')
    assert decoded.shape == (h, w, 3)
    rgb = to_rgb(decoded, 'bgr8')
    assert int(rgb[0, 0, 0]) == 200 and int(rgb[0, 0, 2]) == 10

    gray = np.full((h, w), 123, dtype=np.uint8)
    gpadded = np.pad(gray, ((0, 0), (0, 2)), constant_values=0)
    gdec = decode_ros_image(gpadded.tobytes(), w, h, w + 2, 'mono8')
    grgb = to_rgb(gdec, 'mono8')
    assert grgb.shape == (h, w, 3)
    assert np.all(grgb == 123)


def test_preprocess_ground_roi_shape_dtype_and_normalization():
    img = np.full((480, 640, 3), 255, dtype=np.uint8)
    tensor = preprocess_ground_roi(img, 'bgr8')
    assert tensor.shape == (1, 3, INPUT_SIZE, INPUT_SIZE)
    assert tensor.dtype == np.float32
    assert np.all(np.isfinite(tensor))
    # Pure white (1.0) normalized by ImageNet mean/std should match (1 - mean) / std.
    expected_r = (1.0 - 0.485) / 0.229
    assert abs(float(tensor[0, 0, 0, 0]) - expected_r) < 1e-4


def test_softmax_stability_and_background_rejection_first():
    logits = np.array([[1000.0, 999.0, 998.0, 997.0, 996.0, 1005.0]], dtype=np.float32)
    probs = softmax_logits(logits)
    assert probs.shape == (NUM_CLASSES,)
    assert abs(float(probs.sum()) - 1.0) < 1e-6
    decision = decide_ground(probs)
    assert decision['accepted'] is False
    assert decision['class_id'] == BACKGROUND_INDEX
    assert decision['category'] is None


def test_decide_ground_probability_and_margin_gates():
    # High prob + high margin accepted.
    good = np.array([0.85, 0.05, 0.03, 0.03, 0.02, 0.02])
    res = decide_ground(good)
    assert res['accepted'] is True and res['category'] == CATEGORIES[0]

    # Top1 >= 0.75? No -> rejected.
    low_prob = np.array([0.70, 0.10, 0.05, 0.05, 0.05, 0.05])
    assert decide_ground(low_prob)['accepted'] is False

    # Top1 >= 0.75 but margin < 0.25 -> impossible on simplex unless top2 > 0.50 (impossible),
    # test exact boundary with custom threshold.
    ambiguous = np.array([0.55, 0.35, 0.025, 0.025, 0.025, 0.025])
    assert decide_ground(ambiguous, min_prob=0.50, min_margin=0.25)['accepted'] is False


def test_zero_shot_four_point_full_route_and_return_home(monkeypatch):
    rclpy = pytest.importorskip('rclpy', reason='ROS 2 runtime is required for ROS adapter tests')
    _ = rclpy
    from builtin_interfaces.msg import Time as TimeMsg
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from land_clearance_real.camera_info_pub import load_camera_info_msg
    from land_clearance_real.competition_node import CompetitionNode

    # CameraInfo YAML loads cleanly.
    cam_msg = load_camera_info_msg(str(PKG_CONFIG / 'camera_info_640x480.yaml'), 'camera_link')
    assert cam_msg.width == 640 and cam_msg.height == 480
    assert abs(cam_msg.k[0] - 426.56426) < 1e-4

    class Pub:
        def __init__(self):
            self.messages = []

        def publish(self, m):
            self.messages.append(m)

    class Fut:
        def __init__(self, value):
            self.value, self.callbacks = value, []

        def result(self):
            return self.value

        def add_done_callback(self, cb):
            self.callbacks.append(cb)
            cb(self)

    class Handle:
        accepted = True

        def __init__(self, node_ref):
            self.node_ref = node_ref
            self.res = None

        def cancel_goal_async(self):
            pass

        def get_result_async(self):
            self.res = Fut(NS(status=4))
            return self.res

    clock = [10.0]
    monkeypatch.setattr('land_clearance_real.competition_node.time.monotonic', lambda: clock[0])

    n = object.__new__(CompetitionNode)
    n.config, n.control = load_config(FIELD1_CONFIG)
    n.config['calibrated'] = True
    for name in ('cmd', 'mode', 'vision_request', 'events', 'detections', 'declaration', 'finish'):
        setattr(n, name, Pub())
    n.get_logger = lambda: NS(info=lambda text: None)
    n.ros_now = lambda: 100.0
    n.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: TimeMsg(sec=100)))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
    tf.header.stamp.sec = 100
    tf.transform.rotation.w = 1.0
    n.tf = NS(lookup_transform=lambda *args, **kwargs: tf)
    n.state, n.point, n.token = 'wait_start', 1, 0
    n.started = n.return_pending = n.finish_published = False
    n.map_pose, n.camera = (0.0, 0.0, 0.0), cam_msg
    scan = LaserScan()
    scan.header.stamp.sec = 100
    scan.angle_increment, scan.range_min, scan.range_max = 0.02, 0.05, 10.0
    scan.ranges = [1.0] * 360
    n.scan = scan
    n.odom_at = n.scan_at = n.guard_at = 10.0
    n.odom_stamp = 99.95
    n.speed = n.rotation = 0.0
    n.guard_state = {'braking': False, 'emergency': False}
    n.stop_since = n.last_motion_at = 9.5
    n.state_at = 10.0
    n.nav_goal_seq, n.active_goal = 0, None
    n.pending_nav_future = n.pending_shoot_future = None
    n.pending_shoot_point = None
    n.shots_by_point = {i: 0 for i in range(1, 5)}
    n.results, n.completed_points = [], set()
    n.votes, n.last_frame_seq, n.last_vote_at = [], -1, None
    n.category = n.selected_id = None
    n.last_request, n.last_request_at = None, 0.0
    shoot_calls = []

    def nav_send(goal):
        # Snap map_pose directly to goal on nav completion.
        p = goal.pose.pose.position
        o = goal.pose.pose.orientation
        import math
        yaw = math.atan2(2.0 * (o.w * o.z), 1.0 - 2.0 * (o.z * o.z))
        n.map_pose = (float(p.x), float(p.y), float(yaw))
        n.read_map_pose = lambda: True
        return Fut(Handle(n))

    def shoot_send(_req):
        shoot_calls.append(1)
        return Fut(Trigger.Response(success=True, message='should-not-happen'))

    n.nav = NS(server_is_ready=lambda: True, send_goal_async=nav_send)
    n.shooter = NS(service_is_ready=lambda: True, call_async=shoot_send)

    # Start mission via /mission/start
    resp = Trigger.Response()
    n.on_start(Trigger.Request(), resp)
    assert resp.success is True

    seq = 0
    for pt in (1, 2, 3, 4):
        assert n.point == pt
        # Precision -> recognize
        n.tick()
        assert n.state == 'recognize'
        cat = CATEGORIES[pt - 1]
        for _ in range(3):
            seq += 1
            payload = {
                'mode': 'ground',
                'point': pt,
                'token': n.token,
                'frame_seq': seq,
                'stamp': 99.95,
                'stamp_valid': True,
                'stamp_source': 'camera_header',
                'items': [{'category': cat, 'prob': 0.96, 'top2_prob': 0.02, 'accepted': True}],
            }
            n.on_vision(String(data=json.dumps(payload)))
        # recognize -> announce
        n.tick()
        assert n.state == 'announce'
        # announce wait elapsed -> navigating (auto-succeeds into precision)
        clock[0] += 1.0
        n.odom_at = n.scan_at = n.guard_at = clock[0]
        n.tick()
        assert n.state == 'precision'
        # precision -> declare
        n.tick()
        assert n.state == 'declare'
        # declare -> aim
        n.tick()
        assert n.state == 'aim'
        # aim with budget==0 -> immediately next (no 18s wait, no shoot!)
        n.tick()
        assert n.state == 'next'
        # next -> next point approach or home
        n.tick()

    # Final home precision -> home_settle -> done
    assert n.state == 'precision' and n.nav_phase == 'home'
    n.tick()
    assert n.state == 'home_settle'
    n.tick()
    assert n.state == 'done'
    assert n.finish_published is True
    assert len(shoot_calls) == 0
    assert [m.data for m in n.detections.messages] == [PHRASES[CATEGORIES[i]] for i in range(4)]
    assert [m.data for m in n.declaration.messages] == ['shoot_1', 'shoot_2', 'shoot_3', 'shoot_4']
    assert [m.data for m in n.finish.messages] == ['finish:return_start']


def test_max_points_one_runs_only_point_1_and_returns_home(monkeypatch):
    pytest.importorskip('rclpy', reason='ROS 2 runtime is required for ROS adapter tests')
    from builtin_interfaces.msg import Time as TimeMsg
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from land_clearance_real.camera_info_pub import load_camera_info_msg
    from land_clearance_real.competition_node import CompetitionNode

    class Pub:
        def __init__(self):
            self.messages = []

        def publish(self, m):
            self.messages.append(m)

    class Fut:
        def __init__(self, value):
            self.value = value

        def result(self):
            return self.value

        def add_done_callback(self, cb):
            cb(self)

    class Handle:
        accepted = True

        def cancel_goal_async(self):
            pass

        def get_result_async(self):
            return Fut(NS(status=4))

    clock = [10.0]
    monkeypatch.setattr('land_clearance_real.competition_node.time.monotonic', lambda: clock[0])

    n = object.__new__(CompetitionNode)
    n.config, n.control = load_config(FIELD1_CONFIG)
    n.config['calibrated'] = True
    n.max_points = 1
    for name in ('cmd', 'mode', 'vision_request', 'events', 'detections', 'declaration', 'finish'):
        setattr(n, name, Pub())
    n.get_logger = lambda: NS(info=lambda text: None)
    n.ros_now = lambda: 100.0
    n.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: TimeMsg(sec=100)))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
    tf.header.stamp.sec = 100
    tf.transform.rotation.w = 1.0
    n.tf = NS(lookup_transform=lambda *args, **kwargs: tf)
    n.state, n.point, n.token = 'wait_start', 1, 0
    n.started = n.return_pending = n.finish_published = False
    n.map_pose = (0.0, 0.0, 0.0)
    n.camera = load_camera_info_msg(str(PKG_CONFIG / 'camera_info_640x480.yaml'), 'camera_link')
    scan = LaserScan()
    scan.header.stamp.sec = 100
    scan.angle_increment, scan.range_min, scan.range_max = 0.02, 0.05, 10.0
    scan.ranges = [1.0] * 360
    n.scan = scan
    n.odom_at = n.scan_at = n.guard_at = 10.0
    n.odom_stamp = 99.95
    n.speed = n.rotation = 0.0
    n.guard_state = {'braking': False, 'emergency': False}
    n.stop_since = n.last_motion_at = 9.5
    n.state_at = 10.0
    n.nav_goal_seq, n.active_goal = 0, None
    n.pending_nav_future = n.pending_shoot_future = None
    n.pending_shoot_point = None
    n.shots_by_point = {i: 0 for i in range(1, 5)}
    n.results, n.completed_points = [], set()
    n.votes, n.last_frame_seq, n.last_vote_at = [], -1, None
    n.category = n.selected_id = None
    n.last_request, n.last_request_at = None, 0.0
    shoot_calls = []

    def nav_send(goal):
        import math
        p = goal.pose.pose.position
        o = goal.pose.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z), 1.0 - 2.0 * (o.z * o.z))
        n.map_pose = (float(p.x), float(p.y), float(yaw))
        n.read_map_pose = lambda: True
        return Fut(Handle())

    n.nav = NS(server_is_ready=lambda: True, send_goal_async=nav_send)
    n.shooter = NS(service_is_ready=lambda: True, call_async=lambda _r: shoot_calls.append(1))

    resp = Trigger.Response()
    n.on_start(Trigger.Request(), resp)
    assert resp.success is True
    n.tick()
    assert n.state == 'recognize' and n.point == 1
    for seq in (1, 2, 3):
        n.on_vision(String(data=json.dumps({
            'mode': 'ground', 'point': 1, 'token': n.token, 'frame_seq': seq,
            'stamp': 99.95, 'stamp_valid': True, 'stamp_source': 'camera_header',
            'items': [{'category': CATEGORIES[0], 'prob': 0.96, 'top2_prob': 0.02, 'accepted': True}],
        })))
    n.tick()
    assert n.state == 'announce'
    clock[0] += 1.0
    n.odom_at = n.scan_at = n.guard_at = clock[0]
    n.tick()
    assert n.state == 'precision'
    n.tick()
    assert n.state == 'declare'
    n.tick()
    assert n.state == 'aim'
    n.tick()
    assert n.state == 'next' and n.point == 1
    n.tick()
    assert n.state == 'precision' and n.nav_phase == 'home'
    n.tick()
    assert n.state == 'home_settle'
    n.tick()
    assert n.state == 'done'
    assert n.point == 1
    assert len(shoot_calls) == 0
    assert [m.data for m in n.declaration.messages] == ['shoot_1']
    assert [m.data for m in n.finish.messages] == ['finish:return_start']


def test_field2_live_four_points_fires_once_per_point_and_returns_home(monkeypatch):
    pytest.importorskip('rclpy', reason='ROS 2 runtime is required for ROS adapter tests')
    import math
    from builtin_interfaces.msg import Time as TimeMsg
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from land_clearance_real.camera_info_pub import load_camera_info_msg
    from land_clearance_real.competition_node import CompetitionNode

    field2_cfg = PKG_CONFIG / 'profiles' / 'field2'
    mission, control = load_config(field2_cfg)
    assert mission['calibrated'] is True
    assert control['ring_shots'] == 1 and control['dynamic_shots'] == 1
    assert 2 in mission['parking_references']

    class Pub:
        def __init__(self):
            self.messages = []

        def publish(self, m):
            self.messages.append(m)

    class Fut:
        def __init__(self, value):
            self.value = value

        def result(self):
            return self.value

        def add_done_callback(self, cb):
            cb(self)

    class Handle:
        accepted = True

        def cancel_goal_async(self):
            pass

        def get_result_async(self):
            return Fut(NS(status=4))

    clock = [10.0]
    monkeypatch.setattr('land_clearance_real.competition_node.time.monotonic', lambda: clock[0])

    n = object.__new__(CompetitionNode)
    n.config, n.control = mission, control
    n.config['parking_references'] = {}
    n.config['turn_after_three'] = False
    n.dry_run = False
    n.max_points = 4
    for name in ('cmd', 'mode', 'vision_request', 'events', 'detections', 'declaration', 'finish'):
        setattr(n, name, Pub())
    n.get_logger = lambda: NS(info=lambda text: None)
    n.ros_now = lambda: 100.0
    n.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: TimeMsg(sec=100)))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
    tf.header.stamp.sec = 100
    tf.transform.translation.x = mission['home']['x']
    tf.transform.translation.y = mission['home']['y']
    tf.transform.rotation.z = math.sin(mission['home']['yaw_rad'] / 2.0)
    tf.transform.rotation.w = math.cos(mission['home']['yaw_rad'] / 2.0)
    n.tf = NS(lookup_transform=lambda *args, **kwargs: tf)
    n.state, n.point, n.token = 'wait_start', 1, 0
    n.started = n.return_pending = n.finish_published = False
    n.map_pose = (mission['home']['x'], mission['home']['y'], mission['home']['yaw_rad'])
    n.camera = load_camera_info_msg(str(PKG_CONFIG / 'camera_info_640x480.yaml'), 'camera_link')
    scan = LaserScan()
    scan.header.stamp.sec = 100
    scan.angle_increment, scan.range_min, scan.range_max = 0.02, 0.05, 10.0
    scan.ranges = [1.0] * 360
    n.scan = scan
    n.odom_at = n.scan_at = n.guard_at = 10.0
    n.odom_stamp = 99.95
    n.speed = n.rotation = 0.0
    n.guard_state = {'braking': False, 'emergency': False}
    n.stop_since = n.last_motion_at = 9.5
    n.state_at = 10.0
    n.nav_goal_seq, n.active_goal = 0, None
    n.pending_nav_future = n.pending_shoot_future = None
    n.pending_shoot_point = None
    n.shots_by_point = {i: 0 for i in range(1, 5)}
    n.results, n.completed_points = [], set()
    n.votes, n.last_frame_seq, n.last_vote_at = [], -1, None
    n.category = n.selected_id = None
    n.last_request, n.last_request_at = None, 0.0
    shoot_calls = []

    def nav_send(goal):
        p = goal.pose.pose.position
        o = goal.pose.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z), 1.0 - 2.0 * (o.z * o.z))
        n.map_pose = (float(p.x), float(p.y), float(yaw))
        n.read_map_pose = lambda: True
        return Fut(Handle())

    def shoot_send(_req):
        shoot_calls.append(n.point)
        return Fut(Trigger.Response(success=True, message='fired'))

    n.nav = NS(server_is_ready=lambda: True, send_goal_async=nav_send)
    n.shooter = NS(service_is_ready=lambda: True, call_async=shoot_send)

    resp = Trigger.Response()
    n.on_start(Trigger.Request(), resp)
    assert resp.success is True

    seq = 0
    for pt in (1, 2, 3, 4):
        assert n.point == pt
        n.tick()
        assert n.state == 'recognize'
        cat = CATEGORIES[pt - 1]
        for _ in range(3):
            seq += 1
            n.on_vision(String(data=json.dumps({
                'mode': 'ground', 'point': pt, 'token': n.token, 'frame_seq': seq,
                'stamp': 99.95, 'stamp_valid': True, 'stamp_source': 'camera_header',
                'items': [{'category': cat, 'prob': 0.96, 'top2_prob': 0.02, 'accepted': True}],
            })))
        n.tick()
        assert n.state == 'announce'
        clock[0] += 1.0
        n.odom_at = n.scan_at = n.guard_at = clock[0]
        n.tick()
        assert n.state == 'precision'
        n.tick()
        assert n.state == 'declare'
        n.tick()
        assert n.state == 'aim'
        n.tick()
        assert n.state == 'await_settle'
        assert shoot_calls[-1] == pt
        clock[0] += 1.1
        n.odom_at = n.scan_at = n.guard_at = clock[0]
        n.tick()
        assert n.state == 'next'
        n.tick()

    assert n.state == 'precision' and n.nav_phase == 'home'
    n.tick()
    assert n.state == 'home_settle'
    n.tick()
    assert n.state == 'done'
    assert shoot_calls == [1, 2, 3, 4]
    assert n.shots_by_point == {1: 1, 2: 1, 3: 1, 4: 1}
    accepted = [json.loads(m.data) for m in n.events.messages
                if json.loads(m.data)['event'] == 'execution_accepted']
    assert [e['category'] for e in accepted] == list(CATEGORIES[:4])
    assert [m.data for m in n.finish.messages] == ['finish:return_start']
