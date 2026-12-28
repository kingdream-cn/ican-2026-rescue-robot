#!/usr/bin/env python3
"""Low-bandwidth MJPG camera + CameraInfo publisher for Raspberry Pi 4B.

Replaces official YUYV camera_lowlat.py + camera_auto.py (which saturated USB2
and triggered UVC -110 timeouts) with 10x lower bandwidth MJPG capture and
single-threaded OpenCV + array.array('B') fast Image packing (~0.4 ms/frame).
"""
import array
import time
from pathlib import Path

import cv2
import numpy as np

# Prevent OpenCV worker threads from burning futex CPU on Pi 4B.
cv2.setNumThreads(1)

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


def _load_camera_info(yaml_path: str, frame_id: str) -> CameraInfo:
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


class MjpgCameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_mjpg_pub')
        self._closing = False
        self.declare_parameter('video_device', '/dev/camera')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('framerate', 10.0)
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('calib_file', '')

        self.dev = str(self.get_parameter('video_device').value)
        self.w = int(self.get_parameter('image_width').value)
        self.h = int(self.get_parameter('image_height').value)
        fps = max(1.0, float(self.get_parameter('framerate').value))
        self.frame_id = str(self.get_parameter('frame_id').value)
        calib_file = str(self.get_parameter('calib_file').value)

        self.cap = self._open(retry_sec=15.0)
        if self.cap is None:
            raise RuntimeError(f'cannot open MJPG camera {self.dev}')

        img_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.img_pub = self.create_publisher(Image, str(self.get_parameter('image_topic').value), img_qos)

        self.cam_info = _load_camera_info(calib_file, self.frame_id) if calib_file else None
        self.info_pub = None
        if self.cam_info is not None:
            # Reliable + volatile depth 5 matches both RELIABLE and BEST_EFFORT subscribers.
            self.info_pub = self.create_publisher(
                CameraInfo, str(self.get_parameter('camera_info_topic').value), 5
            )
            self.create_timer(0.5, self.publish_info)

        self.period = 1.0 / fps
        self.next_t = time.monotonic()
        self.count = 0
        self.fail = 0
        self._report_t = time.monotonic()
        self._report_n = 0
        self.create_timer(self.period * 0.4, self.tick)
        self.get_logger().info(
            f'[mjpg-cam] ready {self.dev} {self.w}x{self.h} bgr8 target {fps:.1f}fps '
            f'info={"ON" if self.cam_info is not None else "OFF"}'
        )

    def _open(self, retry_sec: float):
        deadline = time.monotonic() + retry_sec
        attempt = 0
        while time.monotonic() < deadline and rclpy.ok() and not self._closing:
            attempt += 1
            cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
                cap.set(cv2.CAP_PROP_FPS, 10)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                ok = False
                for _ in range(3):
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        break
                if ok:
                    return cap
            cap.release()
            self.get_logger().warn(f'[mjpg-cam] open attempt {attempt} failed on {self.dev}, retrying')
            time.sleep(1.0)
        return None

    def publish_info(self):
        if self._closing or self.info_pub is None or self.cam_info is None or not rclpy.ok():
            return
        self.cam_info.header.stamp = self.get_clock().now().to_msg()
        try:
            self.info_pub.publish(self.cam_info)
        except Exception:  # noqa: BLE001
            pass

    def tick(self):
        if self._closing or not rclpy.ok():
            return
        now = time.monotonic()
        if now < self.next_t:
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.fail += 1
            if self.fail % 20 == 1:
                self.get_logger().warn(f'[mjpg-cam] {self.fail} read failures, reopening {self.dev}')
                try:
                    self.cap.release()
                except Exception:  # noqa: BLE001
                    pass
                new_cap = self._open(10.0)
                if new_cap is not None:
                    self.cap = new_cap
            return
        self.next_t = max(now, self.next_t + self.period)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = int(frame.shape[0]), int(frame.shape[1])
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = int(frame.shape[1] * 3)
        msg.data = array.array('B', np.ascontiguousarray(frame).tobytes())
        if self._closing or not rclpy.ok():
            return
        try:
            self.img_pub.publish(msg)
        except Exception:  # noqa: BLE001
            return

        self.count += 1
        self._report_n += 1
        if now - self._report_t >= 20.0:
            self.get_logger().info(
                f'[mjpg-cam] {self._report_n} frames / 20s ({self._report_n / 20.0:.1f}fps), '
                f'total={self.count} fail={self.fail}'
            )
            self._report_n = 0
            self._report_t = now

    def destroy_node(self):
        self._closing = True
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MjpgCameraPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
