"""Stage-one real mission safety foundation, based on main eb49e47.

Only map TF supplies position. This milestone has no live target backend:
dry_run=False is rejected, and no autonomous firing decision is implemented.
"""
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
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
from .rules import CATEGORIES, PHRASES, inside_point, limit_planar, target_id, wrap


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class CompetitionNode(Node):
    def __init__(self):
        super().__init__('land_clearance_real')
        self.declare_parameter('dry_run', True)
        self.declare_parameter('config_dir', str(
            Path(get_package_share_directory('land_clearance_real')) / 'config'))
        if self.get_parameter('use_sim_time').value:
            raise ValueError('real mission requires use_sim_time=false')
        if self.get_parameter('dry_run').value is not True:
            raise ValueError('Stage one has no validated live backend; dry_run must remain true')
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
        self.start_service = self.create_service(Trigger, '/mission/start', self.on_start)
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
        self.create_timer(.02, self.tick, clock=self.wall_clock)
        self.stop()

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
            transform = self.tf.lookup_transform(
                'map', 'base_footprint', Time(), timeout=Duration(seconds=0.))
            age = self.ros_now() - seconds(transform.header.stamp)
            if (transform.header.frame_id != 'map'
                    or transform.child_frame_id != 'base_footprint'
                    or seconds(transform.header.stamp) <= 0 or not -.05 <= age <= .35):
                raise ValueError('stale or incorrect map TF')
            t, q = transform.transform.translation, transform.transform.rotation
            values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
            if not all(math.isfinite(v) for v in values):
                raise ValueError('nonfinite map TF')
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if norm < 1e-6:
                raise ValueError('invalid quaternion')
            x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
            yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
            self.map_pose = (t.x, t.y, yaw)
        except (TransformException, ValueError):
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
        return inside_point(self.map_pose, box_pose, self.config['robot_footprint'], self.config['box_size'])

    def on_start(self, request, response):
        if self.state != 'wait_start' or self.started:
            response.success, response.message = False, 'mission is not waiting for start'
            return response
        self.stop()
        self.read_map_pose()
        reason = self.health_error()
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
            response.success, response.message = False, reason
            return response
        self.started = True
        self.navigate(self.config['points'][1]['approach'], 'approach')
        response.success = self.state != 'failed'
        response.message = 'start accepted' if response.success else 'navigation request failed; check mission events'
        return response

    def navigate(self, goal, phase):
        if not self.started or self.state in ('done', 'failed'):
            return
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

    def fine_control(self):
        x, y, yaw = self.map_pose
        dx, dy = self.goal['x']-x, self.goal['y']-y
        da = wrap(self.goal['yaw_rad']-yaw)
        if math.hypot(dx, dy) < .012 and abs(da) < .012:
            self.stop()
            return self.stopped()
        # Conservative full-scan clearance for manual fine motion, including reverse.
        scan = self.scan
        coverage = abs(scan.angle_increment)*len(scan.ranges)
        valid = [r for r in scan.ranges if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
        radius = math.hypot(self.config['robot_footprint']['half_length'],
                            self.config['robot_footprint']['half_width'])
        if coverage < 6.0 or not valid or min(valid) < radius + .03:
            self.stop()
            return False
        bx, by = math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy
        vx, vy = limit_planar(1.8*bx, 1.8*by, self.control['fine_max_lin'])
        magnitude = math.hypot(vx, vy)
        if math.hypot(dx, dy) >= .012 and 0 < magnitude < self.control['fine_min_lin']:
            scale = self.control['fine_min_lin']/magnitude
            vx, vy = vx*scale, vy*scale
        elif math.hypot(dx, dy) < .012:
            vx, vy = 0., 0.
        rotation = (math.copysign(min(self.control['aim_max_ang'],
                    max(self.control['aim_min_ang'], 2.2*abs(da))), da) if abs(da) >= .012 else 0.)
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
                    or not 0 <= self.ros_now()-stamp <= .35):
                raise ValueError('invalid or duplicate frame')
            if data['stamp_source'] != 'camera_header' and not self.control['allow_recv_stamp_fallback']:
                raise ValueError('receive-stamp fallback is disabled')
            self.last_frame_seq = seq
            item = data['items'][0]
            if (item['accepted'] is not True or item['category'] not in CATEGORIES
                    or not .75 <= item['prob'] <= 1.
                    or not 0 <= item['top2_prob'] <= 1.
                    or item['prob']-item['top2_prob'] < .25):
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
        self.event('execution_accepted', hit_verified=False)
        self.transition('await_settle')

    def tick(self):
        self.read_map_pose()
        if self.state in ('wait_start', 'failed', 'done'):
            self.stop()
            self.request('idle')
            return
        reason = self.health_error()
        if reason:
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
        elif self.state == 'precision':
            self.request('idle')
            if self.fine_control():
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
            self.request('ring' if self.point == 1 else 'markers')
            if not self.inside(self.config['points'][self.point]['shoot']):
                self.hard_fail('left task box')
            elif age >= self.control['aim_timeout_sec']:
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
            if self.point == 4:
                if not self.return_pending:
                    self.return_pending = True
                    self.navigate(self.config['home'], 'home')
            else:
                self.point += 1
                self.category, self.selected_id = None, None
                self.navigate(self.config['points'][self.point]['approach'], 'approach')
        elif self.state == 'home_settle':
            self.stop()
            if not self.inside(self.config['home']):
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
