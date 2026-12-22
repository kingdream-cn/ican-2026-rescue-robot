"""Callback fault injection. No ROS graph, vehicle, or hardware service is started."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

# Keep this module collectible by the pure-Python CI runner without a ROS install.
pytest.importorskip('rclpy', reason='ROS 2 runtime is required for adapter tests')

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import LookupException

from land_clearance_real.competition_node import CompetitionNode
from land_clearance_real.velocity_guard import VelocityGuard
from land_clearance_real.configuration import load_config
from land_clearance_real.safety import GuardPolicy

CONFIG = Path(__file__).parents[1] / 'config'


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Future:
    def __init__(self, value=None, error=None):
        self.value, self.error, self.callbacks = value, error, []

    def result(self):
        if self.error:
            raise self.error
        return self.value

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def finish(self):
        for callback in self.callbacks:
            callback(self)


class Handle:
    accepted = True

    def __init__(self):
        self.cancelled = 0
        self.result = Future(NS(status=4))

    def cancel_goal_async(self):
        self.cancelled += 1

    def get_result_async(self):
        return self.result


@pytest.fixture
def node(monkeypatch):
    clock = [10.]
    monkeypatch.setattr('land_clearance_real.competition_node.time.monotonic', lambda: clock[0])
    n = object.__new__(CompetitionNode)
    n.config, n.control = load_config(CONFIG)
    n.config['calibrated'] = True
    for name in ('cmd', 'mode', 'vision_request', 'events', 'detections', 'declaration', 'finish'):
        setattr(n, name, Publisher())
    n.get_logger = lambda: NS(info=lambda text: None)
    n.ros_now = lambda: 100.
    n.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: TimeMsg(sec=100)))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
    tf.header.stamp.sec = 100
    tf.transform.rotation.w = 1.
    n.tf = NS(lookup_transform=lambda *args, **kwargs: tf)
    n.state, n.point, n.token = 'wait_start', 1, 0
    n.started = n.return_pending = n.finish_published = False
    n.map_pose, n.camera = (0., 0., 0.), object()
    scan = LaserScan()
    scan.header.stamp.sec = 100
    scan.angle_increment, scan.range_min, scan.range_max = .02, .05, 10.
    scan.ranges = [1.] * 360
    n.scan = scan
    n.odom_at = n.scan_at = n.guard_at = 10.
    n.odom_stamp = 99.95
    n.speed = n.rotation = 0.
    n.guard_state = {'braking': False, 'emergency': False}
    n.stop_since = n.last_motion_at = 9.5
    n.state_at = 10.
    n.nav_goal_seq, n.active_goal = 0, None
    n.pending_nav_future = n.pending_shoot_future = None
    n.pending_shoot_point = None
    n.shots_by_point = {i: 0 for i in range(1, 5)}
    n.results, n.completed_points = [], set()
    n.votes, n.last_frame_seq, n.last_vote_at = [], -1, None
    n.category = n.selected_id = None
    n.last_request, n.last_request_at = None, 0.
    n.sent_goals, n.sent_requests = [], []

    def nav_send(goal):
        future = Future(Handle())
        n.sent_goals.append((goal, future))
        return future

    def shoot_send(request):
        future = Future(Trigger.Response(success=True, message='dry-run accepted'))
        n.sent_requests.append(future)
        return future

    n.nav = NS(server_is_ready=lambda: True, send_goal_async=nav_send)
    n.shooter = NS(service_is_ready=lambda: True, call_async=shoot_send)
    return n, clock, tf


def keep_inputs_fresh(n, clock, at):
    clock[0] = at
    n.odom_at = n.scan_at = n.guard_at = at


def set_point_pose(n, point):
    n.point, n.started = point, True
    p = n.config['points'][point]['shoot']
    n.map_pose = (p['x'], p['y'], p['yaw_rad'])
    n.read_map_pose = lambda: True


def test_no_start_no_motion_no_navigation_no_execution(node):
    n, clock, _ = node
    for i in range(10):
        clock[0] += .1
        n.tick()
    assert n.state == 'wait_start'
    assert not n.sent_goals and not n.sent_requests
    assert all(m.linear.x == m.linear.y == m.angular.z == 0 for m in n.cmd.messages)


def test_start_checks_readiness_and_does_not_restart(node):
    n, _, _ = node
    result = n.on_start(Trigger.Request(), Trigger.Response())
    assert result.success and len(n.sent_goals) == 1
    assert n.state == 'navigating'
    result = n.on_start(Trigger.Request(), Trigger.Response())
    assert not result.success and len(n.sent_goals) == 1


def test_uncalibrated_start_is_refused(node):
    n, _, _ = node
    n.config['calibrated'] = False
    assert not n.on_start(Trigger.Request(), Trigger.Response()).success
    assert n.state == 'wait_start' and not n.sent_goals


def test_start_refuses_a_body_corner_outside_home(node):
    n, _, tf = node
    tf.transform.translation.y = .03
    assert not n.on_start(Trigger.Request(), Trigger.Response()).success
    assert not n.started


def test_position_never_comes_from_odometry(node):
    n, _, _ = node
    n.map_pose = (3., 4., .1)
    msg = Odometry()
    msg.header.stamp.sec = 100
    msg.pose.pose.position.x, msg.pose.pose.position.y = 999., -999.
    msg.twist.twist.linear.x = .02
    n.on_odom(msg)
    assert n.map_pose == (3., 4., .1)
    assert n.speed == .02


def test_tf_lookup_is_map_only_and_nonblocking(node):
    n, _, tf = node
    calls = []

    def lookup(*args, **kwargs):
        calls.append((args, kwargs))
        return tf

    n.tf.lookup_transform = lookup
    assert n.read_map_pose()
    args, kwargs = calls[0]
    assert args[:2] == ('map', 'base_footprint')
    assert kwargs['timeout'].nanoseconds == 0


@pytest.mark.parametrize('bad', ['missing', 'stale', 'future', 'nan', 'quaternion'])
def test_bad_tf_invalidates_pose_without_odom_fallback(node, bad):
    n, _, tf = node
    if bad == 'missing':
        def missing(*args, **kwargs):
            raise LookupException('missing')
        n.tf.lookup_transform = missing
    elif bad == 'stale':
        tf.header.stamp.sec = 99
    elif bad == 'future':
        tf.header.stamp.sec = 101
    elif bad == 'nan':
        tf.transform.translation.x = float('nan')
    else:
        tf.transform.rotation.w = 0.
    assert not n.read_map_pose()
    assert n.map_pose is None


@pytest.mark.parametrize('lost', ['tf', 'scan', 'odom', 'guard'])
def test_active_mission_stops_on_feedback_loss(node, lost):
    n, _, tf = node
    n.state, n.started = 'precision', True
    if lost == 'tf':
        tf.header.stamp.sec = 99
    else:
        setattr(n, {'scan': 'scan_at', 'odom': 'odom_at', 'guard': 'guard_at'}[lost], 0.)
    n.tick()
    assert n.state == 'failed'
    assert n.mode.messages[-1].data == 'stop'
    assert not n.sent_requests


def test_first_overspeed_callback_publishes_zero_immediately():
    guard = object.__new__(VelocityGuard)
    guard.policy, guard.output = GuardPolicy(), Publisher()
    msg = Odometry()
    msg.twist.twist.linear.x = .49
    guard.on_odom(msg)
    assert len(guard.output.messages) == 1
    assert guard.output.messages[-1].linear.x == 0.
    assert not guard.policy.emergency


def test_mode_change_callback_brakes_and_clears_commands():
    guard = object.__new__(VelocityGuard)
    guard.policy, guard.output = GuardPolicy(), Publisher()
    guard.policy.select('nav', 10.)
    guard.policy.command('nav', (.3, 0., 0.), 10.)
    guard.select(String(data='stop'))
    assert not guard.policy.inputs
    assert guard.output.messages[-1].linear.x == 0.


def test_stop_requires_continuous_strict_measurements(node):
    n, clock, _ = node
    # Below the former 3x allowance, above the strict .03 limit.
    odom_sample(n, clock, 10., speed=.04)
    assert not n.stopped()
    odom_sample(n, clock, 10.01)
    odom_sample(n, clock, 10.30)
    assert not n.stopped()
    odom_sample(n, clock, 10.32)
    assert n.stopped()


def test_recognition_wait_never_reverses(node):
    n, clock, _ = node
    n.state, n.started = 'recognize', True
    n.state_at = 7.
    for at in (10., 11., 12.):
        keep_inputs_fresh(n, clock, at)
        n.tick()
    assert n.state == 'recognize'
    assert all(m.linear.x == m.linear.y == 0. for m in n.cmd.messages)
    assert not n.sent_requests


def test_aim_timeout_only_skips_and_keeps_budget(node):
    n, clock, _ = node
    set_point_pose(n, 2)
    n.state, n.state_at = 'aim', -10.
    n.shots_by_point[2] = 1
    n.tick()
    assert n.state == 'next' and n.results[-1]['status'] == 'skipped'
    assert n.shots_by_point[2] == 1
    assert not n.sent_requests


def test_missing_backend_never_requests_execution(node):
    n, _, _ = node
    set_point_pose(n, 1)
    n.state = 'aim'
    assert not n.request_dry_action()
    assert not n.sent_requests


def test_timed_out_execution_never_refunds_or_accepts_late_callbacks(node):
    n, clock, _ = node
    set_point_pose(n, 1)
    n.state = 'aim'
    assert n.request_dry_action(verified_backend_ready=True)
    future = n.sent_requests[0]
    assert n.shots_by_point[1] == 1
    assert not n.request_dry_action(verified_backend_ready=True)
    keep_inputs_fresh(n, clock, 13.1)
    n.tick()
    assert n.state == 'failed'
    future.finish()
    assert n.state == 'failed' and n.shots_by_point[1] == 1
    assert len(n.sent_requests) == 1


def test_successful_service_response_is_not_hit_confirmation(node):
    n, _, _ = node
    set_point_pose(n, 1)
    n.state = 'aim'
    n.request_dry_action(verified_backend_ready=True)
    n.sent_requests[0].finish()
    assert n.state == 'await_settle'
    event = json.loads(n.events.messages[-2].data)
    assert event['event'] == 'execution_accepted' and event['hit_verified'] is False


def test_old_navigation_acceptance_is_cancelled(node):
    n, _, _ = node
    n.state, n.nav_goal_seq = 'navigating', 5
    handle = Handle()
    n.on_nav_accepted(4, Future(handle))
    assert handle.cancelled == 1 and n.active_goal is None


def test_old_navigation_exception_cannot_fail_the_current_goal(node):
    n, _, _ = node
    n.state, n.nav_goal_seq = 'navigating', 5
    n.on_nav_accepted(4, Future(error=RuntimeError('late failure')))
    assert n.state == 'navigating'


def test_stale_result_cannot_advance_a_new_goal(node):
    n, _, _ = node
    n.state, n.nav_goal_seq = 'navigating', 5
    n.on_nav_result(4, Future(NS(status=4)))
    assert n.state == 'navigating'


def test_return_finish_is_published_only_once(node):
    n, _, _ = node
    n.state, n.started, n.point, n.return_pending = 'home_settle', True, 4, True
    n.tick()
    n.tick()
    assert n.state == 'done'
    assert [m.data for m in n.finish.messages] == ['finish:return_start']


def test_repeated_next_tick_does_not_send_duplicate_home_goals(node):
    n, _, _ = node
    n.state, n.started, n.point = 'next', True, 4
    n.tick()
    n.tick()
    assert n.return_pending and len(n.sent_goals) == 1


def test_background_and_duplicate_frames_clear_votes(node):
    n, _, _ = node
    n.state = 'recognize'
    data = {'point': 1, 'token': 0, 'mode': 'ground', 'frame_seq': 1,
            'stamp': 100., 'stamp_valid': True, 'stamp_source': 'camera_header',
            'items': [{'category': 'landslide', 'prob': .96, 'top2_prob': .02, 'accepted': True}]}
    n.on_vision(String(data=json.dumps(data)))
    assert n.votes == ['landslide']
    n.on_vision(String(data=json.dumps(data)))
    assert n.votes == []
    data['frame_seq'], data['items'][0]['category'] = 2, 'background'
    n.on_vision(String(data=json.dumps(data)))
    assert n.votes == []


def test_old_odom_timestamp_cannot_count_as_stopped(node):
    n, _, _ = node
    msg = Odometry()
    msg.header.stamp.sec = 95
    n.on_odom(msg)
    assert not n.stopped()
    assert n.odom_at is None


@pytest.mark.parametrize('phase', ['firing', 'await_settle'])
def test_execution_wait_does_not_relax_footprint_check(node, phase):
    n, _, _ = node
    n.started, n.state = True, phase
    n.tick()
    assert n.state == 'failed'
    assert not n.sent_requests


def odom_sample(n, clock, received_at, stamp=None, speed=0.):
    clock[0] = received_at
    stamp = 90. + received_at if stamp is None else stamp
    n.ros_now = lambda: stamp
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp-int(stamp))*1e9)
    msg.twist.twist.linear.x = speed
    n.on_odom(msg)


@pytest.mark.parametrize('gap', [.4, .8, 1.])
def test_stop_evidence_restarts_after_odometry_gap(node, gap):
    n, clock, _ = node
    n.odom_at = n.odom_stamp = n.stop_since = None
    odom_sample(n, clock, 10.)
    odom_sample(n, clock, 10.1)
    resumed_at = 10.1+gap
    odom_sample(n, clock, resumed_at)
    assert not n.stopped()
    odom_sample(n, clock, resumed_at+.15)
    assert not n.stopped()
    odom_sample(n, clock, resumed_at+.31)
    assert n.stopped()


def test_one_stationary_frame_cannot_become_continuous_evidence_by_waiting(node):
    n, clock, _ = node
    n.odom_at = n.odom_stamp = n.stop_since = None
    odom_sample(n, clock, 10.)
    clock[0] = 10.31
    assert not n.stopped()


def test_receive_gap_breaks_evidence_even_if_source_clock_advanced_little(node):
    n, clock, _ = node
    n.odom_at = n.odom_stamp = n.stop_since = None
    odom_sample(n, clock, 10., stamp=100.)
    odom_sample(n, clock, 11., stamp=100.05)
    assert not n.stopped()


def test_source_timestamp_gap_breaks_evidence_even_if_delivery_is_fast(node):
    n, clock, _ = node
    n.odom_at = n.odom_stamp = n.stop_since = None
    odom_sample(n, clock, 10.)
    odom_sample(n, clock, 10.15)
    odom_sample(n, clock, 10.31)
    assert n.stopped()
    odom_sample(n, clock, 10.36, stamp=101.)
    assert not n.stopped()


@pytest.mark.parametrize('stamp', [100.30, 100.31])
def test_duplicate_or_reversed_odom_invalidates_stop_evidence(node, stamp):
    n, clock, _ = node
    n.odom_at = n.odom_stamp = n.stop_since = None
    odom_sample(n, clock, 10.)
    odom_sample(n, clock, 10.15)
    odom_sample(n, clock, 10.31)
    assert n.stopped()
    clock[0] = 10.35
    n.ros_now = lambda: 100.35
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp-int(stamp))*1e9)
    n.on_odom(msg)
    assert not n.stopped()
    odom_sample(n, clock, 10.36)
    assert not n.stopped()
