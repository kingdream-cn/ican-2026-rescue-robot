"""Probe fresh TF and lifecycle state without the ROS CLI daemon."""
import math
import sys
import time
from pathlib import Path

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from land_clearance_real.competition_node import lookup_map_pose, seconds
from land_clearance_real.configuration import load_config
from land_clearance_real.geometry import inside_point


def check(node, collecting, profile):
    config = None if collecting else load_config(profile)[0]
    names = ['amcl']
    if not collecting:
        names.extend(['controller_server', 'planner_server', 'bt_navigator'])
        nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        start = node.create_client(Trigger, '/mission/start')
    clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in names}
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    image_stamp = 0.

    def on_image(message):
        nonlocal image_stamp
        image_stamp = seconds(message.header.stamp)

    node.create_subscription(Image, '/camera/image', on_image, qos_profile_sensor_data)
    deadline = time.monotonic() + 90
    next_report = 0.
    while time.monotonic() < deadline:
        temp = int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) / 1000
        if temp >= 75:
            raise RuntimeError(f'SoC temperature {temp:.1f}C')
        requests = {name: client.call_async(GetState.Request())
                    for name, client in clients.items() if client.service_is_ready()}
        until = time.monotonic() + .6
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        pending = []
        for name, client in clients.items():
            future = requests.get(name)
            if future is None or not future.done():
                if future is not None:
                    client.remove_pending_request(future)
                pending.append(name)
            elif future.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
                pending.append(f'{name}={future.result().current_state.label}')
        pubs = [info.node_name for info in node.get_publishers_info_by_topic('/cmd_vel')]
        expected = [] if collecting else ['velocity_guard']
        if pubs != expected:
            if collecting or len(pubs) > 1 or pubs and pubs != ['_NODE_NAME_UNKNOWN_']:
                raise RuntimeError(f'Unexpected /cmd_vel publishers {pubs}')
            pending.append('velocity_guard')
        topics = ['/map', '/amcl_pose', '/camera/camera_info', '/odom', '/scan_filtered']
        if not collecting:
            topics.append('/mission/speed_status')
            if not nav.server_is_ready() or not start.service_is_ready():
                pending.append('mission/Nav2')
        pending.extend(topic for topic in topics if not node.count_publishers(topic))
        now = node.get_clock().now().nanoseconds * 1e-9
        if not -.05 <= now - image_stamp <= 1.:
            pending.append('fresh camera image')
        try:
            pose = lookup_map_pose(buffer, now)
        except (TransformException, ValueError) as error:
            pending.append(str(error))
        if not pending:
            print(f'ACTIVE={names} /cmd_vel={pubs} temp={temp:.1f}C '
                  f'map_pose=({pose[0]:.4f}, {pose[1]:.4f}, {math.degrees(pose[2]):.2f}deg)')
            if config:
                inside = inside_point(pose, config['home'], config['robot_footprint'], config['box_size'])
                print(f'inside_home={inside}')
            return
        if time.monotonic() >= next_report:
            print(f'{temp:.1f}C waiting for {pending}')
            next_report = time.monotonic() + 5.
    raise RuntimeError(f'Readiness timeout: {pending}')


if __name__ == '__main__':
    rclpy.init(args=[])
    probe = Node('bringup_verify_ready')
    try:
        check(probe, sys.argv[1] == 'collect', sys.argv[2])
    finally:
        probe.destroy_node()
        rclpy.shutdown()
