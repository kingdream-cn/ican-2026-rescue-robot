"""Stage-one real mission safety foundation, based on main eb49e47.

Map TF supplies position, with optional laser refinement of parking boxes.
This milestone has no live target backend:
dry_run=False is rejected, and no autonomous firing decision is implemented.
"""
import json
import math
import time
from statistics import median
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .configuration import load_config
from .rules import CATEGORIES, PHRASES, inside_point, limit_planar, target_id, valid_recognition, wrap


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def lookup_map_pose(buffer, now):
    transform = buffer.lookup_transform(
        'map', 'base_footprint', Time(), timeout=Duration(seconds=0.))
    age = now - seconds(transform.header.stamp)
    if (transform.header.frame_id != 'map'
            or transform.child_frame_id != 'base_footprint'
            or seconds(transform.header.stamp) <= 0 or not -.05 <= age <= .35):
        raise ValueError(f'stale or incorrect map TF: age={age:.3f}s')
    t, q = transform.transform.translation, transform.transform.rotation
    values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('nonfinite map TF')
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if norm < 1e-6:
        raise ValueError('invalid quaternion')
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return t.x, t.y, yaw


class CompetitionNode(Node):
    parking_started = None
    parking_box = None
    parking_fallback_reason = None
    pending_start = None
    stale_inputs = ('no fresh map TF', 'no fresh odometry', 'stale odometry timestamp',
                    'no fresh filtered scan', 'stale scan timestamp')
    initial_feedback_deadline = None
    last_tf_error = ''
    dry_run = True

    def __init__(self):
        super().__init__('land_clearance_real')
        self.declare_parameter('dry_run', True)
        self.declare_parameter('config_dir', str(
            Path(get_package_share_directory('land_clearance_real')) / 'config'))
        self.declare_parameter('max_points', 4)
        if self.get_parameter('use_sim_time').value:
            raise ValueError('real mission requires use_sim_time=false')
        self.dry_run = bool(self.get_parameter('dry_run').value)
        max_points = int(self.get_parameter('max_points').value)
        if not 1 <= max_points <= 4:
            raise ValueError('max_points must be between 1 and 4')
        self.max_points = max_points
        self.config, self.control = load_config(self.get_parameter('config_dir').value)
        self.cmd = self.create_publisher(Twist, '/mission/manual_cmd_vel', 10)
        self.mode = self.create_publisher(String, '/mission/control_mode', 10)
        self.vision_request = self.create_publisher(String, '/mission/vision_request', 10)
        self.events = self.create_publisher(String, '/mission/events', 50)
        self.detections = self.create_publisher(String, '/referee/detections', 10)
        self.declaration = self.create_publisher(String, '/referee/current_target', 10)
        self.finish = self.create_publisher(String, '/referee/finish', 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        # Reserved for a mock/dry-run service; never invoked by this milestone's aim state.
        self.shooter = self.create_client(Trigger, '/shooter/shoot')
        self.start_service = self.create_service(
            Trigger, '/mission/start', self.wait_for_start_inputs,
            callback_group=ReentrantCallbackGroup())
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/speed_status', self.on_guard, 10)
        self.create_subscription(String, '/mission/vision', self.on_vision, 10)
        self.state, self.point, self.token = 'wait_start', 1, 0
        self.started = self.return_pending = self.finish_published = False
        self.map_pose = self.camera = self.scan = None
        self.odom_at = self.scan_at = self.guard_at = None
        self.odom_stamp = None
        self.speed = self.rotation = float('inf')
        self.guard_state = {}
        self.stop_since = None
        self.nav_goal_seq, self.active_goal = 0, None
        self.pending_nav_future = self.pending_shoot_future = None
        self.pending_shoot_point = None
        self.shots_by_point = {i: 0 for i in range(1, 5)}
        self.results = []
        self.completed_points = set()
        self.votes, self.last_frame_seq, self.last_vote_at = [], -1, None
        self.category, self.selected_id = None, None
        self.state_at = self.last_motion_at = time.monotonic()
        self.last_request = None
        self.last_request_at = 0.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.tick, clock=self.wall_clock)
        self.stop()
        self.get_logger().info(f'Mission waiting for manual start (dry_run={self.dry_run})')

    def ros_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, **data):
        payload = {'event': kind, 'point': self.point, 'state': self.state,
                   'time': self.ros_now(), **data}
        message = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        self.events.publish(String(data=message))
        self.get_logger().info(message)

    def stop(self):
        self.mode.publish(String(data='stop'))
        self.cmd.publish(Twist())

    def transition(self, state):
        self.state, self.state_at = state, time.monotonic()
        self.event('state')

    def request(self, mode):
        key = (mode, self.point, self.token)
        now = time.monotonic()
        if key != self.last_request or now - self.last_request_at >= .1:
            self.vision_request.publish(String(data=json.dumps(
                {'mode': mode, 'point': self.point, 'token': self.token})))
            self.last_request, self.last_request_at = key, now

    def cancel_navigation(self):
        self.nav_goal_seq += 1
        self.pending_nav_future = None
        if self.active_goal is not None:
            self.active_goal.cancel_goal_async()
            self.active_goal = None

    def hard_fail(self, reason):
        if self.state in ('done', 'failed'):
            return
        self.stop()
        self.cancel_navigation()
        self.pending_shoot_future = None
        self.token += 1
        self.request('idle')
        self.transition('failed')
        self.event('failed', reason=reason)

    def skip_point(self, reason):
        if self.state in ('wait_start', 'done', 'failed') or self.point in self.completed_points:
            return
        if self.state == 'firing' or self.pending_shoot_future is not None:
            self.hard_fail('ambiguous execution result: ' + reason)
            return
        self.stop()
        self.cancel_navigation()
        self.token += 1
        self.request('idle')
        self.completed_points.add(self.point)
        self.results.append({'point': self.point, 'status': 'skipped', 'reason': reason})
        self.event('point_skipped', reason=reason)
        # No synthetic declaration, no refund of budget, no fallback execution.
        self.transition('next')

    def read_map_pose(self):
        try:
            self.map_pose = lookup_map_pose(self.tf, self.ros_now())
            self.last_tf_error = ''
        except (TransformException, ValueError) as exc:
            self.last_tf_error = f'{type(exc).__name__}: {exc}'
            self.map_pose = None
        return self.map_pose is not None

    def on_odom(self, msg):
        # Position in this message is deliberately never read.
        now = time.monotonic()
        stamp = seconds(msg.header.stamp)
        previous_at, previous_stamp = self.odom_at, self.odom_stamp
        if (stamp <= 0 or not -.05 <= self.ros_now()-stamp <= .4
                or (previous_stamp is not None and stamp <= previous_stamp)):
            self.odom_at = self.odom_stamp = self.stop_since = None
            return
        # A missing interval is not evidence that the robot remained stationary.
        # Check delivery time and source time before overwriting either timestamp.
        if (previous_at is None or previous_stamp is None
                or not 0 <= now-previous_at < .4
                or not 0 < stamp-previous_stamp < .4):
            self.stop_since = None
        self.odom_stamp = stamp
        t = msg.twist.twist
        self.speed, self.rotation = math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)
        self.odom_at = now
        low = (math.isfinite(self.speed) and math.isfinite(self.rotation)
               and self.speed < self.control['stop_speed_tol']
               and self.rotation < self.control['stop_rotation_tol'])
        if not low:
            self.stop_since = None
        elif self.stop_since is None:
            self.stop_since = now

    def stopped(self):
        now = time.monotonic()
        return (self.odom_at is not None and 0 <= now-self.odom_at < .4
                and self.stop_since is not None and self.odom_at-self.stop_since >= .3
                and now-self.last_motion_at >= .3)

    def on_scan(self, msg):
        valid = (len(msg.ranges) > 0 and math.isfinite(msg.angle_increment)
                 and msg.angle_increment != 0 and math.isfinite(msg.range_min)
                 and math.isfinite(msg.range_max) and 0 <= msg.range_min < msg.range_max
                 and any((math.isfinite(r) and msg.range_min <= r <= msg.range_max)
                         or r == float('inf') for r in msg.ranges))
        self.scan = msg if valid else None
        self.scan_at = time.monotonic() if valid else None

    def on_camera(self, msg):
        if (msg.width > 0 and msg.height > 0 and all(math.isfinite(v) for v in (*msg.k, *msg.d))
                and msg.k[0] > 0 and msg.k[4] > 0):
            self.camera = msg
        else:
            self.camera = None

    def on_guard(self, msg):
        try:
            data = json.loads(msg.data)
            if type(data['emergency']) is not bool or type(data['braking']) is not bool:
                raise ValueError('invalid guard flags')
            self.guard_state, self.guard_at = data, time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.guard_at = None

    def health_error(self):
        now = time.monotonic()
        if self.map_pose is None:
            return 'no fresh map TF'
        if self.odom_at is None or not 0 <= now-self.odom_at < .4:
            return 'no fresh odometry'
        if self.odom_stamp is None or not -.05 <= self.ros_now()-self.odom_stamp <= .4:
            return 'stale odometry timestamp'
        if not math.isfinite(self.speed) or not math.isfinite(self.rotation):
            return 'invalid odometry speed'
        if self.scan_at is None or self.scan is None or not 0 <= now-self.scan_at < .5:
            return 'no fresh filtered scan'
        if not 0 < seconds(self.scan.header.stamp) <= self.ros_now() + .05:
            return 'invalid scan timestamp'
        if self.ros_now()-seconds(self.scan.header.stamp) > .5:
            return 'stale scan timestamp'
        if self.guard_at is None or not 0 <= now-self.guard_at < 2.5:
            return 'no guard heartbeat'
        if self.guard_state.get('emergency'):
            return 'guard emergency'
        if self.camera is None:
            return 'no valid camera intrinsics'
        return ''

    def inside(self, box_pose):
        if self.parking_box is not None and self.nav_phase == 'enter' and box_pose is self.goal:
            box_pose = self.parking_box
        return inside_point(self.map_pose, box_pose, self.config['robot_footprint'], self.config['box_size'])

    async def wait_for_start_inputs(self, request, response):
        if self.pending_start is not None:
            response.success, response.message = False, 'start check already pending'
            return response
        if self.state != 'wait_start' or self.started:
            return self.on_start(request, response)
        self.stop()
        self.start_deadline = time.monotonic() + 2.
        self.pending_start = Future()
        try:
            reason = await self.pending_start
            if reason:
                response.success, response.message = False, reason
                self.get_logger().info(f'Start refused: {reason}, tf_err={self.last_tf_error}')
                return response
            return self.on_start(request, response)
        finally:
            self.pending_start = None

    def on_start(self, request, response):
        if self.state != 'wait_start' or self.started:
            response.success, response.message = False, 'mission is not waiting for start'
            return response
        self.stop()
        self.read_map_pose()
        reason = self.health_error()
        if not reason:
            if not self.config['calibrated']:
                reason = 'mission_points.yaml is not calibrated'
            elif self.guard_state.get('braking'):
                reason = 'guard is braking'
            elif not self.stopped():
                reason = 'robot must remain strictly stopped for 0.3 seconds'
            elif not self.inside(self.config['home']):
                reason = 'four body vertices are not inside the home box'
            elif not self.nav.server_is_ready():
                reason = 'Nav2 action server is unavailable'
        if reason:
            self.get_logger().info(
                f'Start refused: {reason}, map_pose={self.map_pose}, tf_err={self.last_tf_error}')
            response.success, response.message = False, reason
            return response
        self.started = True
        self.navigate(self.config['points'][1]['approach'], 'approach')
        self.initial_feedback_deadline = time.monotonic() + 1.5
        response.success = self.state != 'failed'
        response.message = 'start accepted' if response.success else 'navigation request failed; check mission events'
        return response

    def navigate(self, goal, phase):
        if not self.started or self.state in ('done', 'failed'):
            return
        self.parking_started = self.parking_box = self.parking_fallback_reason = None
        self.stop()
        self.cancel_navigation()
        self.goal, self.nav_phase = goal, phase
        self.transition('navigating')
        message = NavigateToPose.Goal()
        message.pose = PoseStamped()
        message.pose.header.frame_id = 'map'
        message.pose.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = goal['x'], goal['y']
        message.pose.pose.orientation.z = math.sin(goal['yaw_rad']/2)
        message.pose.pose.orientation.w = math.cos(goal['yaw_rad']/2)
        seq = self.nav_goal_seq
        try:
            future = self.nav.send_goal_async(message)
            self.pending_nav_future = future
            future.add_done_callback(lambda f, s=seq: self.on_nav_accepted(s, f))
        except Exception as exc:
            self.hard_fail('navigation request failed: ' + str(exc))

    def on_nav_accepted(self, seq, future):
        current = (seq == self.nav_goal_seq and future is self.pending_nav_future
                   and self.state == 'navigating')
        try:
            handle = future.result()
            if not current:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            self.pending_nav_future = None
            if not handle.accepted:
                self.hard_fail('navigation goal rejected')
                return
            self.active_goal = handle
            handle.get_result_async().add_done_callback(lambda f, s=seq: self.on_nav_result(s, f))
        except Exception as exc:
            if current:
                self.hard_fail('navigation response failed: ' + str(exc))

    def on_nav_result(self, seq, future):
        if seq != self.nav_goal_seq or self.state != 'navigating':
            return
        self.stop()
        self.active_goal = None
        try:
            status = future.result().status
        except Exception as exc:
            self.hard_fail('navigation result failed: ' + str(exc))
            return
        self.read_map_pose()
        if status != GoalStatus.STATUS_SUCCEEDED or self.health_error():
            self.hard_fail('navigation did not safely succeed')
        elif math.hypot(self.map_pose[0]-self.goal['x'], self.map_pose[1]-self.goal['y']) > .35:
            self.hard_fail('Nav2 success disagrees with map TF')
        else:
            self.transition('precision')

    def clearance(self, arc=False):
        scan = self.scan
        coverage = abs(scan.angle_increment)*len(scan.ranges)
        if coverage < 6.0:
            return False
        footprint = self.config['robot_footprint']
        radius = math.hypot(footprint['half_length'], footprint['half_width'])
        if not arc:
            valid = [reading for reading in scan.ranges
                     if math.isfinite(reading) and scan.range_min <= reading <= scan.range_max]
            return bool(valid) and min(valid) >= radius + .03
        if scan.header.frame_id != 'laser_link' or not math.isfinite(scan.angle_min):
            return False
        sectors = set()
        for index, reading in enumerate(scan.ranges):
            if not math.isfinite(reading) or not scan.range_min <= reading <= scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            forward = .06 - reading * math.cos(angle)
            left = -reading * math.sin(angle)
            inside_chassis = (abs(forward) < footprint['half_length'] - .04
                              and abs(left) < footprint['half_width'] - .05)
            if inside_chassis:
                continue
            if math.hypot(forward, left) < radius + .08:
                return False
            sectors.add(index * 8 // len(scan.ranges))
        return len(sectors) == 8

    def arc_position(self, phase):
        target = self.config['points'][4]['approach']
        start_x, start_y, _ = self.turn_start
        fraction = .5 * (1 - math.cos(phase))
        return (start_x + fraction * (target['x'] - start_x) - .23 * math.sin(phase),
                start_y + fraction * (target['y'] - start_y))

    def turn_for_four(self, age):
        target = self.config['points'][4]['approach']
        current_x, current_y, yaw = self.map_pose
        progress = wrap(self.turn_start[2] - yaw)
        if progress < -math.pi / 2:
            progress += 2 * math.pi
        remaining = self.turn_angle - progress
        phase = math.pi * max(0., min(1., progress / self.turn_angle))
        expected_x, expected_y = self.arc_position(phase)
        error = math.hypot(expected_x - current_x, expected_y - current_y)
        distance = math.hypot(target['x'] - current_x, target['y'] - current_y)
        if age > 20 or error > .085 or remaining < -.15 or progress < -.15:
            self.event('arc_limit', remaining=remaining, error=error, pose=self.map_pose)
            self.hard_fail('outside right arc after point 3')
        elif remaining <= math.radians(10) and distance < .08:
            self.stop()
            if self.stopped():
                self.event('arc_settled', remaining=remaining, distance=distance, pose=self.map_pose)
                self.goal, self.nav_phase = target, 'approach'
                self.transition('precision')
        elif age - self.turn_progress_at > 2.5:
            self.hard_fail('right arc blocked or stalled')
        elif not self.clearance(arc=True):
            self.stop()
            if self.scan_at - self.turn_blocked_at > .2:
                self.event('arc_blocked', progress=progress, pose=self.map_pose)
            self.turn_blocked_at = self.scan_at
        elif self.scan_at - self.turn_blocked_at < .2:
            self.stop()
        else:
            if progress > self.turn_progress + .08:
                self.turn_progress, self.turn_progress_at = progress, age
            ahead_x, ahead_y = self.arc_position(min(math.pi, phase + .18))
            delta_x, delta_y = ahead_x - current_x, ahead_y - current_y
            forward = math.cos(yaw) * delta_x + math.sin(yaw) * delta_y
            left = -math.sin(yaw) * delta_x + math.cos(yaw) * delta_y
            command = Twist()
            command.linear.x, command.linear.y = limit_planar(
                1.9 * forward, 1.9 * left, min(.10, self.control['fine_max_lin']))
            command.angular.z = -min(self.control['aim_max_ang'], .65 * max(0., remaining))
            self.stop_since = None
            self.last_motion_at = time.monotonic()
            self.mode.publish(String(data='manual'))
            self.cmd.publish(command)

    def finish_without_refinement(self, reason):
        self.parking_fallback_reason = reason
        self.parking_box = None
        self.stop()
        if not self.stopped():
            return False
        if not self.inside(self.goal):
            self.skip_point(reason + ' and map cannot confirm containment')
            return False
        self.event('parking_map_fallback', reason=reason)
        return True

    def parking_control(self, reference):
        now = time.monotonic()
        if self.parking_started is None:
            self.parking_started = now
            self.parking_samples = []
            self.parking_stamp = None
            self.parking_moving = False
        if self.parking_fallback_reason:
            return self.finish_without_refinement(self.parking_fallback_reason)
        if now - self.parking_started >= 3.:
            return self.finish_without_refinement('parking reference did not settle')
        stamp = seconds(self.scan.header.stamp)
        if now - self.scan_at > .18:
            self.stop()
            self.parking_moving = False
            self.parking_samples.clear()
            return False
        if self.parking_stamp is not None and stamp <= self.parking_stamp:
            return False
        self.parking_stamp = stamp
        measurement = reference.measure(self.scan)
        if measurement is None or not self.clearance():
            self.parking_samples.clear()
            self.parking_moving = False
            self.stop()
            return False
        forward, left, angle = measurement
        if not self.parking_moving:
            self.stop()
            if not self.stopped():
                self.parking_samples.clear()
                return False
            self.parking_samples.append(measurement)
            self.parking_samples = self.parking_samples[-3:]
            if len(self.parking_samples) < 3:
                return False
            axes = list(zip(*self.parking_samples))
            if any(max(axis) - min(axis) > .012 for axis in axes):
                return False
            forward, left, angle = map(median, axes)
            self.event('parking_error', forward=forward, left=left, yaw=angle)
        map_x, map_y, heading = self.map_pose
        box_yaw = wrap(heading - angle)
        box_x = map_x - math.cos(box_yaw) * forward + math.sin(box_yaw) * left
        box_y = map_y - math.sin(box_yaw) * forward - math.cos(box_yaw) * left
        if (math.hypot(map_x - self.goal['x'], map_y - self.goal['y']) > .10
                or math.hypot(box_x - self.goal['x'], box_y - self.goal['y']) > .085
                or abs(wrap(box_yaw - self.goal['yaw_rad'])) > math.radians(6)):
            return self.finish_without_refinement('laser and map parking centres disagree')
        distance = math.hypot(forward, left)
        if distance < .012 and abs(angle) < .016:
            self.stop()
            if self.parking_moving:
                self.parking_moving = False
                self.parking_samples.clear()
                return False
            self.parking_box = dict(x=box_x, y=box_y, box_yaw_rad=box_yaw, yaw_rad=box_yaw)
            return self.inside(self.goal)
        self.parking_moving = True
        command = Twist()
        if distance >= .012:
            speed = min(.05, self.control['fine_max_lin'])
            command.linear.x = -speed * (math.cos(angle)*forward + math.sin(angle)*left) / distance
            command.linear.y = -speed * (-math.sin(angle)*forward + math.cos(angle)*left) / distance
        if abs(angle) >= .016:
            command.angular.z = -math.copysign(min(.07, self.control['aim_max_ang']), angle)
        self.last_motion_at = now
        self.stop_since = None
        self.mode.publish(String(data='manual'))
        self.cmd.publish(command)
        return False

    def fine_control(self):
        x, y, yaw = self.map_pose
        dx, dy = self.goal['x']-x, self.goal['y']-y
        da = wrap(self.goal['yaw_rad']-yaw)
        distance = math.hypot(dx, dy)
        if self.nav_phase == 'enter' and self.point in self.config.get('parking_references', {}):
            if self.parking_started is not None or (distance < .015 and abs(da) < .021):
                return self.parking_control(self.config['parking_references'][self.point])
        aligning_four = (self.nav_phase == 'approach' and self.point == 4
                         and self.config.get('turn_after_three') and 3 in self.completed_points)
        if aligning_four:
            if distance > .10 or abs(da) > math.radians(18) or time.monotonic() - self.state_at > 10:
                self.hard_fail('point 4 alignment outside limits')
                return False
            position_limit, yaw_limit = .025, math.radians(2)
        elif self.nav_phase == 'approach':
            position_limit, yaw_limit = .04, math.radians(3)
        elif self.inside(self.goal) and not (self.nav_phase == 'enter' and self.point in (2, 3)):
            position_limit, yaw_limit = .015, math.radians(1.2)
        else:
            position_limit, yaw_limit = .012, .012
        if distance < position_limit and abs(da) < yaw_limit:
            self.stop()
            return self.stopped()
        # Conservative full-scan clearance for manual fine motion, including reverse.
        if not self.clearance(arc=aligning_four):
            self.stop()
            return False
        bx, by = math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy
        vx, vy = limit_planar(1.8*bx, 1.8*by, self.control['fine_max_lin'])
        magnitude = math.hypot(vx, vy)
        if distance >= position_limit and 0 < magnitude < self.control['fine_min_lin']:
            scale = self.control['fine_min_lin']/magnitude
            vx, vy = vx*scale, vy*scale
        elif distance < position_limit:
            vx, vy = 0., 0.
        rotation = (math.copysign(min(self.control['aim_max_ang'],
                    max(self.control['aim_min_ang'], 2.2*abs(da))), da) if abs(da) >= yaw_limit else 0.)
        if aligning_four:
            rotation = max(-.10, min(.10, rotation))
            vx, vy = limit_planar(vx, vy, .06)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, rotation
        self.stop_since = None
        self.last_motion_at = time.monotonic()
        self.mode.publish(String(data='manual'))
        self.cmd.publish(cmd)
        return False

    def on_vision(self, msg):
        if self.state != 'recognize':
            return
        try:
            data = json.loads(msg.data)
            if (data['point'], data['token'], data['mode']) != (self.point, self.token, 'ground'):
                return
            seq, stamp = data['frame_seq'], data['stamp']
            if (type(seq) is not int or seq <= self.last_frame_seq
                    or data['stamp_valid'] is not True or not math.isfinite(stamp)
                    or not 0 <= self.ros_now()-stamp <= 1.0):
                raise ValueError('invalid or duplicate frame')
            if data['stamp_source'] != 'camera_header' and not self.control['allow_recv_stamp_fallback']:
                raise ValueError('receive-stamp fallback is disabled')
            self.last_frame_seq = seq
            item = data['items'][0]
            if not valid_recognition(item):
                raise ValueError('rejected recognition')
            now = time.monotonic()
            if self.last_vote_at is not None and now-self.last_vote_at > 1.5:
                self.votes.clear()
            self.last_vote_at = now
            self.votes = (self.votes + [item['category']])[-3:]
        except (ValueError, TypeError, KeyError, IndexError):
            self.votes.clear()

    def request_dry_action(self, verified_backend_ready=False):
        """Future-binding seam for later integration. No aim state invokes it yet."""
        if (not verified_backend_ready or self.state != 'aim'
                or self.pending_shoot_future is not None or self.health_error()
                or not self.stopped() or not self.inside(self.config['points'][self.point]['shoot'])):
            return False
        budget = self.control['ring_shots' if self.point == 1 else 'dynamic_shots']
        if self.shots_by_point[self.point] >= budget or not self.shooter.service_is_ready():
            return False
        self.shots_by_point[self.point] += 1  # Deduct before request; never refund.
        self.transition('firing')
        point, token = self.point, self.token
        self.pending_shoot_point = point
        try:
            future = self.shooter.call_async(Trigger.Request())
            self.pending_shoot_future = future
            future.add_done_callback(lambda f, p=point, t=token: self.on_dry_action_done(p, t, f))
        except Exception as exc:
            self.hard_fail('ambiguous execution request: ' + str(exc))
        return True

    def on_dry_action_done(self, point, token, future):
        if (future is not self.pending_shoot_future or self.state != 'firing'
                or point != self.point or token != self.token):
            return
        self.pending_shoot_future = None
        try:
            response = future.result()
            if not response.success:
                raise ValueError('execution service refused')
        except Exception as exc:
            self.hard_fail('ambiguous execution response: ' + str(exc))
            return
        self.event('execution_accepted', hit_verified=False,
                   category=self.category, target_id=self.selected_id)
        self.transition('await_settle')

    def tick(self):
        if self.state in ('wait_start', 'failed', 'done'):
            self.stop()
            self.request('idle')
            if self.pending_start is not None and not self.pending_start.done():
                self.read_map_pose()
                reason = self.health_error()
                if time.monotonic() >= self.start_deadline:
                    self.pending_start.set_result(reason or 'start check timed out')
                elif reason not in self.stale_inputs or self.guard_state.get('emergency'):
                    self.pending_start.set_result(reason)
            return
        self.read_map_pose()
        reason = self.health_error()
        if self.initial_feedback_deadline is not None and self.state == 'navigating':
            if reason in self.stale_inputs and not self.guard_state.get('emergency'):
                self.stop()
                if time.monotonic() < self.initial_feedback_deadline:
                    return
            if self.active_goal is not None:
                self.initial_feedback_deadline = None
        if reason:
            if self.last_tf_error:
                self.get_logger().info(self.last_tf_error)
            self.hard_fail(reason)
            return
        if self.guard_state.get('braking'):
            self.stop()
            return
        if (self.state in ('declare', 'aim', 'firing', 'await_settle')
                and not self.inside(self.config['points'][self.point]['shoot'])):
            self.hard_fail('four body vertices left the task box')
            return
        age = time.monotonic()-self.state_at
        if age > 100:
            self.hard_fail('state timeout')
            return
        if self.state == 'navigating':
            self.request('idle')
            self.mode.publish(String(data='nav' if self.active_goal is not None else 'stop'))
        elif self.state == 'turn_for_four':
            self.request('idle')
            self.turn_for_four(age)
        elif self.state == 'precision':
            self.request('idle')
            if self.fine_control():
                self.event('settled_pose', phase=self.nav_phase, pose=self.map_pose)
                if self.nav_phase == 'approach':
                    self.token += 1
                    self.votes, self.last_frame_seq, self.last_vote_at = [], -1, None
                    self.transition('recognize')
                elif not self.inside(self.goal):
                    self.hard_fail('four body vertices are not inside the destination box')
                elif self.nav_phase == 'home':
                    self.transition('home_settle')
                else:
                    self.transition('declare')
        elif self.state == 'recognize':
            self.stop()
            self.request('ground')
            if self.last_vote_at is not None and time.monotonic()-self.last_vote_at > 1.5:
                self.votes.clear()
            if age > self.control['recognize_timeout_sec']:
                self.skip_point('recognition timeout')
            elif len(self.votes) == 3 and len(set(self.votes)) == 1:
                self.category = self.votes[0]
                self.selected_id = target_id(self.point, self.category)
                self.detections.publish(String(data=PHRASES[self.category]))
                self.transition('announce')
        elif self.state == 'announce':
            self.stop()
            if age >= self.control['announce_wait_sec']:
                self.navigate(self.config['points'][self.point]['shoot'], 'enter')
        elif self.state == 'declare':
            self.stop()
            if not self.inside(self.config['points'][self.point]['shoot']):
                self.hard_fail('left task box')
            elif self.stopped():
                self.declaration.publish(String(data=f'shoot_{self.point}'))
                self.token += 1
                self.transition('aim')
        elif self.state == 'aim':
            self.stop()
            budget = self.control['ring_shots' if self.point == 1 else 'dynamic_shots']
            if not self.inside(self.config['points'][self.point]['shoot']):
                self.hard_fail('left task box')
            elif budget == 0:
                if self.stopped():
                    self.request('idle')
                    self.completed_points.add(self.point)
                    self.results.append({'point': self.point, 'status': 'no_shoot_skipped', 'hit_verified': False})
                    self.event('point_no_shoot_complete', category=self.category, target_id=self.selected_id)
                    self.transition('next')
            elif not self.dry_run:
                self.request('idle')
                if self.shots_by_point[self.point] >= budget:
                    if self.stopped():
                        self.completed_points.add(self.point)
                        self.results.append({'point': self.point, 'status': 'execution_accepted', 'hit_verified': False})
                        self.transition('next')
                elif self.stopped() and self.shooter.service_is_ready():
                    self.request_dry_action(verified_backend_ready=True)
                elif age >= self.control['aim_timeout_sec']:
                    self.skip_point('shooter service unavailable before aim timeout')
            else:
                self.request('ring' if self.point == 1 else 'markers')
                if age >= self.control['aim_timeout_sec']:
                    self.skip_point('target backend not integrated in stage one')
        elif self.state == 'firing':
            self.stop()
            if age >= 3:
                self.hard_fail('execution service timeout; no retry')
        elif self.state == 'await_settle':
            self.stop()
            if age >= 1. and self.stopped():
                self.completed_points.add(self.point)
                self.results.append({'point': self.point, 'status': 'execution_accepted', 'hit_verified': False})
                self.transition('next')
        elif self.state == 'next':
            self.stop()
            if self.point >= getattr(self, 'max_points', 4):
                if not self.return_pending:
                    self.return_pending = True
                    if 'return_home' in self.config:
                        home = self.config['return_home'].copy()
                    else:
                        home = self.config['home'].copy()
                        if self.config.get('reverse_return'):
                            home['yaw_rad'] = wrap(home['yaw_rad'] + math.pi)
                    self.navigate(home, 'home')
            else:
                self.point += 1
                self.category, self.selected_id = None, None
                target = self.config['points'][self.point]['approach']
                if (self.point == 4 and 3 in self.completed_points
                        and self.config.get('turn_after_three')):
                    self.turn_start = self.map_pose
                    self.turn_angle = (self.turn_start[2] - target['yaw_rad']) % (2 * math.pi)
                    self.turn_progress = self.turn_progress_at = 0.
                    self.turn_blocked_at = -math.inf
                    if (abs(self.turn_angle - math.pi) > .25
                            or abs(target['x'] - self.turn_start[0]) > .05
                            or not .30 < target['y'] - self.turn_start[1] < .40):
                        self.hard_fail('unexpected geometry before right arc')
                        return
                    self.transition('turn_for_four')
                else:
                    self.navigate(target, 'approach')
        elif self.state == 'home_settle':
            self.stop()
            if not self.inside(self.config.get('return_home', self.config['home'])):
                self.hard_fail('home footprint outside box')
            elif self.stopped() and not self.finish_published:
                self.finish_published = True
                self.finish.publish(String(data='finish:return_start'))
                self.event('route_completed', points=self.results, official_score_verified=False)
                self.transition('done')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CompetitionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
                node.cancel_navigation()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
