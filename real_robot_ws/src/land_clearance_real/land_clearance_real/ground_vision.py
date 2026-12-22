"""Single-thread ground perception; idle drops frames, unavailable modes reject."""
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .ground import DEFAULT_ROI, GroundClassifier, image_rgb


class GroundVision(Node):
    def __init__(self):
        super().__init__('ground_vision')
        self.declare_parameter('model_path', '')
        self.declare_parameter('ground_roi', list(DEFAULT_ROI))
        if self.get_parameter('use_sim_time').value:
            raise ValueError('real vision requires use_sim_time=false')
        self.roi = tuple(self.get_parameter('ground_roi').value)
        self.classifier = None
        model = Path(self.get_parameter('model_path').value)
        if model.is_file():
            try:
                self.classifier = GroundClassifier(model)
            except Exception as exc:
                self.get_logger().error('Model rejected; ground recognition disabled: ' + str(exc))
        else:
            self.get_logger().warning('No ONNX model; ground recognition will reject all frames')
        self.request_key = ('idle', 0, 0)
        self.request_at = None
        self.frame = None
        self.frame_seq = 0
        self.last_source_stamp = 0.
        self.output = self.create_publisher(String, '/mission/vision', 10)
        self.create_subscription(String, '/mission/vision_request', self.on_request, 10)
        self.create_subscription(Image, '/camera/image', self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(.08, self.tick)

    def on_request(self, msg):
        try:
            data = json.loads(msg.data)
            mode, point, token = data['mode'], data['point'], data['token']
            if (mode not in ('idle', 'ground', 'ring', 'markers')
                    or type(point) is not int or not 0 <= point <= 4
                    or type(token) is not int or token < 0):
                raise ValueError('invalid vision request')
            key = (mode, point, token)
        except (ValueError, TypeError, KeyError):
            self.request_key, self.frame, self.request_at = ('idle', 0, 0), None, None
            return
        if key != self.request_key:
            self.frame = None
        self.request_key, self.request_at = key, time.monotonic()
        if mode == 'idle':
            self.frame = None

    def on_image(self, msg):
        now = time.monotonic()
        if (self.request_key[0] == 'idle' or self.request_at is None
                or now-self.request_at > .5):
            self.frame = None
            return
        self.frame_seq += 1
        self.frame = (msg, self.frame_seq, now)

    def tick(self):
        now = time.monotonic()
        if self.request_at is None or now-self.request_at > .5:
            self.frame = None
            return
        if self.frame is None:
            return
        msg, seq, received = self.frame
        self.frame = None  # each camera frame can vote at most once
        mode, point, token = self.request_key
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        valid = (math.isfinite(stamp) and stamp > self.last_source_stamp
                 and 0 <= age <= .35 and 0 <= now-received <= .35)
        if valid:
            self.last_source_stamp = stamp
        items = []
        reason = ''
        if valid and mode == 'ground' and self.classifier is not None:
            try:
                rgb = image_rgb(msg.data, msg.width, msg.height, msg.step, msg.encoding)
                items = [self.classifier.predict(rgb, self.roi)]
            except Exception as exc:
                reason = 'ground inference rejected: ' + str(exc)
        elif not valid:
            reason = 'stale, duplicate or invalid camera header'
        else:
            reason = 'model unavailable' if mode == 'ground' else 'mode not implemented'
        # A slow inference is not allowed to refresh an old source timestamp.
        if self.get_clock().now().nanoseconds*1e-9-stamp > .35:
            valid, items, reason = False, [], 'frame expired during inference'
        self.output.publish(String(data=json.dumps({
            'mode': mode, 'point': point, 'token': token, 'frame_seq': seq,
            'stamp': stamp, 'stamp_valid': valid, 'stamp_source': 'camera_header',
            'width': msg.width, 'height': msg.height, 'undistorted': False,
            'items': items, 'reason': reason}, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GroundVision()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
