"""Independent wall-time, single-output velocity guard."""
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .safety import GuardPolicy


class VelocityGuard(Node):
    def __init__(self):
        super().__init__('velocity_guard')
        self.declare_parameter('maximum_speed', .45)
        self.declare_parameter('nav_cmd_vel_topic', '/cmd_vel_nav')
        self.declare_parameter('check_other_publishers', True)
        if self.get_parameter('use_sim_time').value:
            raise ValueError('real guard requires use_sim_time=false')
        if self.get_parameter('check_other_publishers').value is not True:
            raise ValueError('other-publisher checking cannot be disabled on the real robot')
        self.policy = GuardPolicy(float(self.get_parameter('maximum_speed').value))
        nav_topic = str(self.get_parameter('nav_cmd_vel_topic').value)
        if nav_topic in ('/cmd_vel', '/mission/manual_cmd_vel'):
            raise ValueError('navigation input must not alias output or manual input')
        self.output = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/mission/speed_status', 10)
        self.create_subscription(Twist, nav_topic, lambda m: self.on_input('nav', m), 10)
        self.create_subscription(Twist, '/mission/manual_cmd_vel', lambda m: self.on_input('manual', m), 10)
        self.create_subscription(String, '/mission/control_mode', self.select, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02, self.tick, clock=self.wall_clock)
        self.create_timer(1., self.report, clock=self.wall_clock)
        self.output.publish(Twist())

    def select(self, msg):
        if self.policy.select(msg.data, time.monotonic()):
            self.output.publish(Twist())

    def on_input(self, source, msg):
        self.policy.command(source, (msg.linear.x, msg.linear.y, msg.angular.z), time.monotonic())

    def on_odom(self, msg):
        t = msg.twist.twist
        if self.policy.odometry(t.linear.x, t.linear.y, t.angular.z, time.monotonic()):
            # Brake in this callback, NOT after the next timer or third bad sample.
            self.output.publish(Twist())

    def tick(self):
        x, y, z = self.policy.output(time.monotonic())
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = x, y, z
        self.output.publish(msg)

    def report(self):
        if len(self.get_publishers_info_by_topic('/cmd_vel')) != 1:
            self.policy.emergency = True
            self.policy.inputs.clear()
            self.output.publish(Twist())
            self.get_logger().error('Unexpected /cmd_vel publisher; guard latched stopped')
        p = self.policy
        self.status.publish(String(data=json.dumps({
            'speed': p.speed if math.isfinite(p.speed) else None,
            'peak': p.peak, 'braking': p.braking, 'emergency': p.emergency,
            'mode': p.mode, 'maximum_speed': p.maximum_speed,
        }, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VelocityGuard()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.output.publish(Twist())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
