"""ROS 2 vision node (50-point MVP: 6-class ground ONNX + idle thermal saving).

Target modes ('ring', 'markers') keep the exact Interface D JSON envelope as stubs
so phase-2 ring/AR target detection plugs in without changing competition_node.
"""
import json
import math
import os
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .ground_classifier import (
    DEFAULT_ROI,
    FieldGroundClassifier,
    decode_ros_image,
)


class VisionNode(Node):
    def __init__(self):
        super().__init__('land_clearance_vision')
        default_model = str(Path(get_package_share_directory('land_clearance_real')) / 'models' / 'ground_cls.onnx')
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('roi_y0', DEFAULT_ROI[0])
        self.declare_parameter('roi_y1', DEFAULT_ROI[1])
        self.declare_parameter('roi_x0', DEFAULT_ROI[2])
        self.declare_parameter('roi_x1', DEFAULT_ROI[3])
        self.declare_parameter('min_prob', 0.75)
        self.declare_parameter('min_margin', 0.25)
        self.declare_parameter('allow_recv_stamp_fallback', False)

        self.model_path = str(self.get_parameter('model_path').value)
        self.roi = (
            float(self.get_parameter('roi_y0').value),
            float(self.get_parameter('roi_y1').value),
            float(self.get_parameter('roi_x0').value),
            float(self.get_parameter('roi_x1').value),
        )
        self.min_prob = float(self.get_parameter('min_prob').value)
        self.min_margin = float(self.get_parameter('min_margin').value)
        self.allow_recv_stamp_fallback = bool(self.get_parameter('allow_recv_stamp_fallback').value)

        self.req_mode = 'idle'
        self.req_point = 0
        self.req_token = 0
        self.latest_image = None
        self.latest_recv_stamp = 0.0
        self.latest_image_id = 0
        self.processed_image_id = 0
        self.frame_seq = 0
        self.camera_info = None
        self._last_warn_at = 0.0
        self._classifier = None
        self._load_error = None

        self._try_load_model()

        cam_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.pub = self.create_publisher(String, '/mission/vision', 10)
        self.create_subscription(String, '/mission/vision_request', self.on_request, 10)
        self.create_subscription(Image, str(self.get_parameter('image_topic').value), self.on_image, cam_qos)
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('camera_info_topic').value),
            self.on_camera_info,
            qos_profile_sensor_data,
        )
        self.create_timer(0.08, self.tick)  # 12.5 Hz
        self.get_logger().info(
            f'land_clearance_vision ready: roi={self.roi} min_prob={self.min_prob} '
            f'min_margin={self.min_margin} model={self.model_path}'
        )

    def _try_load_model(self):
        if self._classifier is not None:
            return True
        if not Path(self.model_path).is_file():
            self._load_error = f'model missing: {self.model_path}'
            return False
        try:
            self._classifier = FieldGroundClassifier(self.model_path)
            self._load_error = None
            self.get_logger().info(f'Loaded ground ONNX model: {self.model_path}')
            return True
        except Exception as exc:
            self._load_error = f'model load failed: {exc}'
            return False

    def _warn_throttled(self, text: str, interval: float = 5.0):
        now = time.monotonic()
        if now - self._last_warn_at >= interval:
            self._last_warn_at = now
            self.get_logger().warn(text)

    def on_camera_info(self, msg: CameraInfo):
        if msg.width > 0 and msg.height > 0 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.camera_info = msg

    def on_request(self, msg: String):
        try:
            data = json.loads(msg.data)
            mode = str(data['mode'])
            point = int(data['point'])
            token = int(data['token'])
        except (ValueError, TypeError, KeyError):
            return
        if mode not in ('idle', 'ground', 'ring', 'markers'):
            return
        if (mode, point, token) != (self.req_mode, self.req_point, self.req_token):
            self.req_mode = mode
            self.req_point = point
            self.req_token = token
            self.ground_frames = 0
            if self._classifier is not None:
                self._classifier.cards.prefer_recovery = False
            # Prevent cross-point/cross-request stale frames.
            self.latest_image = None
            self.latest_image_id = 0
            self.processed_image_id = 0

    def on_image(self, msg: Image):
        # Zero decoding overhead while idle (driving between points).
        if self.req_mode == 'idle':
            return
        self.latest_image = msg
        self.latest_recv_stamp = self.get_clock().now().nanoseconds * 1e-9
        self.latest_image_id += 1

    def _extract_stamp(self, msg: Image):
        raw = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if raw > 0.0 and math.isfinite(raw):
            return raw, True, 'camera_header'
        if self.allow_recv_stamp_fallback and self.latest_recv_stamp > 0.0:
            return self.latest_recv_stamp, True, 'recv_time'
        return 0.0, False, 'camera_header'

    def tick(self):
        if self.req_mode == 'idle':
            return
        if self.latest_image is None or self.latest_image_id == self.processed_image_id:
            return
        msg = self.latest_image
        self.processed_image_id = self.latest_image_id
        self.frame_seq += 1
        stamp, stamp_valid, stamp_source = self._extract_stamp(msg)
        items = []

        if self.req_mode == 'ground':
            if self._try_load_model():
                try:
                    image = decode_ros_image(
                        bytes(msg.data), int(msg.width), int(msg.height), int(msg.step), str(msg.encoding)
                    )
                    crops = (self.roi, (.45, .95, .05, .95), (.43, .93, .1, .9))
                    crop = crops[(self.ground_frames // 12) % len(crops)]
                    self.ground_frames += 1
                    res = self._classifier.predict(
                        image,
                        str(msg.encoding),
                        roi=crop,
                        min_prob=self.min_prob,
                        min_margin=self.min_margin,
                    )
                    if self.ground_frames % 12 == 1:
                        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
                        self.get_logger().info(
                            f'point={self.req_point} roi={crop} age={age:.3f}s result={res}')
                        if 'FIELD2_MATCH_ID' in os.environ:
                            import cv2
                            folder = Path('/dev/shm/ican_observations') / os.environ['FIELD2_MATCH_ID']
                            try:
                                folder.mkdir(mode=0o700, parents=True, exist_ok=True)
                                photo = folder / f'point{self.req_point}_{self.ground_frames:03d}.jpg'
                                if not cv2.imwrite(str(photo), image):
                                    self._warn_throttled('无法记录识别画面')
                            except (OSError, cv2.error) as error:
                                self._warn_throttled(f'无法记录识别画面 {error}')
                    if res['accepted']:
                        items = [res]
                except Exception as exc:
                    self._warn_throttled(f'ground inference failed: {exc}')
            else:
                self._warn_throttled(f'ground model unavailable: {self._load_error}')
        # 'ring' and 'markers' remain valid empty-item stubs in the 50-point MVP.

        payload = {
            'mode': self.req_mode,
            'point': self.req_point,
            'token': self.req_token,
            'frame_seq': self.frame_seq,
            'stamp': stamp,
            'stamp_valid': stamp_valid,
            'stamp_source': stamp_source,
            'width': int(msg.width),
            'height': int(msg.height),
            'undistorted': False,
            'items': items,
        }
        self.pub.publish(String(data=json.dumps(payload, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
