"""Lightweight /camera/camera_info publisher for official camera_lowlat.py.

Official camera_lowlat.py publishes /camera/image without /camera/camera_info.
This node loads the robot's calibrated YAML and publishes CameraInfo at 2 Hz.
"""
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo


def load_camera_info_msg(yaml_path: str, frame_id: str) -> CameraInfo:
    path = Path(yaml_path)
    with path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width = int(data['image_width'])
    msg.height = int(data['image_height'])
    msg.distortion_model = str(data.get('distortion_model', 'plumb_bob'))
    msg.k = [float(x) for x in data['camera_matrix']['data']]
    msg.d = [float(x) for x in data['distortion_coefficients']['data']]
    msg.r = [float(x) for x in data['rectification_matrix']['data']]
    msg.p = [float(x) for x in data['projection_matrix']['data']]
    if len(msg.k) != 9 or msg.k[0] <= 0.0 or msg.k[4] <= 0.0:
        raise ValueError(f'invalid camera_matrix in {yaml_path}')
    return msg


class CameraInfoPublisher(Node):
    def __init__(self):
        super().__init__('camera_info_publisher')
        default_calib = str(
            Path(get_package_share_directory('land_clearance_real')) / 'config' / 'camera_info_640x480.yaml'
        )
        self.declare_parameter('calib_file', default_calib)
        self.declare_parameter('topic', '/camera/camera_info')
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('rate_hz', 2.0)

        calib_file = str(self.get_parameter('calib_file').value)
        topic = str(self.get_parameter('topic').value)
        frame_id = str(self.get_parameter('frame_id').value)
        rate_hz = max(0.5, float(self.get_parameter('rate_hz').value))

        self.template = load_camera_info_msg(calib_file, frame_id)
        # Reliable + volatile depth 5 matches both RELIABLE and BEST_EFFORT subscribers.
        self.pub = self.create_publisher(CameraInfo, topic, 5)
        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(
            f'Publishing CameraInfo from {calib_file} to {topic} ({self.template.width}x{self.template.height})'
        )

    def tick(self):
        self.template.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.template)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraInfoPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
