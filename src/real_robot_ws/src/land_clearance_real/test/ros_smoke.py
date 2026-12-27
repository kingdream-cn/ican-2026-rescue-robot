"""Real ROS graph standby check, strictly limited to isolated local validation.

No TF/odometry/Nav2 simulator or hardware executor is provided. The default,
uncalibrated mission must refuse start; no motion or shooting is requested.
"""
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from land_clearance_real.competition_node import CompetitionNode
from land_clearance_real.velocity_guard import VelocityGuard


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '197':
        raise RuntimeError('Standby check requires localhost-only ROS domain 197')
    rclpy.init()
    nodes = []
    executor = SingleThreadedExecutor()
    try:
        guard = VelocityGuard()
        nodes.append(guard)
        mission = CompetitionNode()
        nodes.append(mission)
        observer = rclpy.create_node('humble_standby_probe')
        nodes.append(observer)
        commands = []
        subscription = observer.create_subscription(
            Twist, '/cmd_vel', lambda m: commands.append(
                (m.linear.x, m.linear.y, m.angular.z)), 10)
        client = observer.create_client(Trigger, '/mission/start')
        for node in nodes:
            executor.add_node(node)
        future = None
        deadline = time.monotonic() + 6.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if future is None and client.service_is_ready():
                future = client.call_async(Trigger.Request())
            if future is not None and future.done() and len(commands) >= 20:
                break
        assert commands and all(v == (0., 0., 0.) for v in commands), commands
        assert future is not None and future.done(), 'start service did not respond'
        assert future.result().success is False
        assert future.result().message == 'no fresh map TF'
        assert mission.state == 'wait_start' and not mission.started
        publishers = observer.get_publishers_info_by_topic('/cmd_vel')
        assert len(publishers) == 1, publishers
        assert all(v == 0 for v in mission.shots_by_point.values())
        result = {'standby_zero_velocity': True, 'cmd_vel_publishers': len(publishers),
                  'start_refused': True, 'reason': future.result().message,
                  'zero_velocity_samples': len(commands), 'execution_requests': 0}
        print('PASS isolated ROS standby and manual-start refusal:', json.dumps(result))
        output = Path('/verification')
        if output.is_dir():
            (output/'ros-smoke.json').write_text(json.dumps(result, indent=2))
    finally:
        if nodes and rclpy.ok():
            nodes[0].output.publish(Twist())
        for node in reversed(nodes):
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
