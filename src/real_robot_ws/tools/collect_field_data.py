#!/usr/bin/env python3
"""Field camera benchmark + burst image collector (runs on Raspberry Pi).

Usage:
  1) Benchmark /camera/image FPS, temp, throttled, loadavg:
       python3 collect_field_data.py --bench 15
  2) Interactive burst capture (5 ground classes + background + targets t1..t4):
       python3 collect_field_data.py --out ~/field_data --burst 20 --interval 0.15
"""
import argparse
import json
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

LABELS = {
    '0': 'collapsed_ruins',
    '1': 'landslide',
    '2': 'trapped_people',
    '3': 'damaged_vehicle',
    '4': 'rescue_camp',
    '5': 'background',
    't1': 'target_1_ring',
    't2': 'target_2_wheel',
    't3': 'target_3_moving',
    't4': 'target_4_moving',
}


def read_pi_stats():
    temp, throttled, load = 'n/a', 'n/a', 'n/a'
    try:
        temp = subprocess.check_output(['vcgencmd', 'measure_temp'], text=True, timeout=2).strip()
    except Exception:
        pass
    try:
        throttled = subprocess.check_output(['vcgencmd', 'get_throttled'], text=True, timeout=2).strip()
    except Exception:
        pass
    try:
        load = Path('/proc/loadavg').read_text().strip().split()[:3]
        load = ' '.join(load)
    except Exception:
        pass
    return temp, throttled, load


def decode_to_bgr(msg: Image) -> np.ndarray:
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    enc = str(msg.encoding).lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('mono8', '8uc1'):
        gray = raw[:h * step].reshape((h, step))[:, :w]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if enc == 'bgr8':
        return raw[:h * step].reshape((h, step))[:, :w * 3].reshape((h, w, 3)).copy()
    if enc == 'rgb8':
        rgb = raw[:h * step].reshape((h, step))[:, :w * 3].reshape((h, w, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    raise ValueError(f'unsupported encoding: {msg.encoding}')


class CameraGrabber(Node):
    def __init__(self, topic: str):
        super().__init__('field_data_collector')
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latest_msg = None
        self.latest_seq = 0
        self.create_subscription(Image, topic, self._cb, qos)

    def _cb(self, msg: Image):
        self.latest_msg = msg
        self.latest_seq += 1

    def wait_next_frame(self, last_seq: int, timeout_sec: float = 3.0):
        end = time.monotonic() + timeout_sec
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_msg is not None and self.latest_seq > last_seq:
                return self.latest_seq, self.latest_msg
        return last_seq, None


def run_bench(node: CameraGrabber, seconds: float):
    print(f'==> Benchmarking /camera/image for {seconds:.1f}s ...')
    start_seq = node.latest_seq
    t0 = time.monotonic()
    frames = 0
    size_str, enc_str = '?', '?'
    last_seq = start_seq
    while time.monotonic() - t0 < seconds and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest_msg is not None and node.latest_seq > last_seq:
            diff = node.latest_seq - last_seq
            frames += diff
            last_seq = node.latest_seq
            size_str = f'{node.latest_msg.width}x{node.latest_msg.height}'
            enc_str = str(node.latest_msg.encoding)
    elapsed = max(1e-6, time.monotonic() - t0)
    temp, throttled, load = read_pi_stats()
    print(f'  Frames   : {frames} in {elapsed:.2f}s ({frames / elapsed:.2f} FPS)')
    print(f'  Format   : {size_str} encoding={enc_str}')
    print(f'  Pi stats : {temp} | {throttled} | loadavg={load}')


def run_interactive(node: CameraGrabber, out_dir: Path, burst: int, interval: float):
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = out_dir / 'manifest.jsonl'
    print('================================================================')
    print('  Field Image Collector  (Enter q to quit)')
    for k, v in LABELS.items():
        print(f'    {k:>2} -> {v}')
    print(f'  Output dir: {out_dir}   default burst={burst}  interval={interval}s')
    print('================================================================')

    batch_counter = {}
    while rclpy.ok():
        temp, throttled, _ = read_pi_stats()
        print(f'\n[{temp} | {throttled}] Enter label key (0..5 / t1..t4 / q): ', end='', flush=True)
        key = sys.stdin.readline().strip().lower()
        if key in ('q', 'quit', 'exit'):
            break
        if key not in LABELS:
            print('  Unknown key. Valid:', ', '.join(LABELS.keys()))
            continue
        label = LABELS[key]
        default_b = f'b{batch_counter.get(label, 0) + 1}'
        print(f'  Batch name (default {default_b}, e.g. pos1_left / glare): ', end='', flush=True)
        batch = sys.stdin.readline().strip() or default_b
        batch_counter[label] = batch_counter.get(label, 0) + 1

        target_dir = out_dir / label
        target_dir.mkdir(parents=True, exist_ok=True)
        print(f'  Capturing {burst} frames for [{label}] batch=[{batch}] ...')

        saved = 0
        last_seq = node.latest_seq
        stamp_str = datetime.now().strftime('%m%d_%H%M%S')
        with manifest.open('a', encoding='utf-8') as mf:
            for i in range(burst):
                t_start = time.monotonic()
                new_seq, msg = node.wait_next_frame(last_seq, timeout_sec=3.0)
                if msg is None:
                    print(f'    [WARN] Timeout waiting for frame {i + 1}/{burst}')
                    continue
                last_seq = new_seq
                bgr = decode_to_bgr(msg)
                fname = f'{batch}_{stamp_str}_{i:03d}.jpg'
                fpath = target_dir / fname
                cv2.imwrite(str(fpath), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                mf.write(json.dumps({
                    'file': f'{label}/{fname}',
                    'label': label,
                    'batch': batch,
                    'encoding': str(msg.encoding),
                    'width': int(msg.width),
                    'height': int(msg.height),
                    'stamp': float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
                }, ensure_ascii=False) + '\n')
                saved += 1
                remain = interval - (time.monotonic() - t_start)
                if remain > 0 and i + 1 < burst:
                    time.sleep(remain)
        print(f'  [OK] Saved {saved}/{burst} images to {target_dir}')


def main():
    parser = argparse.ArgumentParser(description='Field camera benchmark and burst collector')
    parser.add_argument('--topic', default='/camera/image')
    parser.add_argument('--bench', type=float, default=0.0, help='Benchmark duration in seconds')
    parser.add_argument('--out', default=str(Path.home() / 'field_data'))
    parser.add_argument('--burst', type=int, default=20)
    parser.add_argument('--interval', type=float, default=0.15)
    args = parser.parse_args()

    rclpy.init()
    node = CameraGrabber(args.topic)
    try:
        if args.bench > 0:
            run_bench(node, args.bench)
        else:
            run_interactive(node, Path(args.out), args.burst, args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
