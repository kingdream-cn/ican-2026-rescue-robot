#!/usr/bin/env python3
"""Interactive 9-pose recorder for multi-arena mission_points.yaml profiles.

Run on Raspberry Pi while --collect (AMCL active) is running:
  python3 record_9points.py --profile field1
  python3 record_9points.py --profile field2 --out-dir ~/real_robot_ws/src/land_clearance_real/config/profiles/field2
"""
import argparse
import math
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener
from land_clearance_real.competition_node import lookup_map_pose, seconds

SEQUENCE = [
    ('home', '起点框中心（四轮入框，车头朝比赛方向）'),
    ((1, 'approach'), '1号【识别接近点】（地面图在画面下半部清晰可见，约前 0.5m）'),
    ((1, 'shoot'), '1号【射击框中心】（四轮入框，正对 1 号环靶）'),
    ((2, 'approach'), '2号【识别接近点】（地面图清晰可见）'),
    ((2, 'shoot'), '2号【射击框中心】（四轮入框，正对 2 号旋转靶）'),
    ((3, 'approach'), '3号【识别接近点】（地面图清晰可见）'),
    ((3, 'shoot'), '3号【射击框中心】（四轮入框，正对 3 号移动靶）'),
    ((4, 'approach'), '4号【识别接近点】（地面图清晰可见）'),
    ((4, 'shoot'), '4号【射击框中心】（四轮入框，正对 4 号移动靶）'),
]

PLACEHOLDER_POINTS = {
    1: {'approach': {'x': 0.0, 'y': -0.831, 'yaw_rad': -1.5708}, 'shoot': {'x': 0.02, 'y': -1.38, 'yaw_rad': 0.0, 'box_yaw_rad': 0.0}},
    2: {'approach': {'x': 0.0, 'y': -2.15, 'yaw_rad': -1.5708}, 'shoot': {'x': 0.02, 'y': -2.70, 'yaw_rad': 0.0, 'box_yaw_rad': 0.0}},
    3: {'approach': {'x': 1.12, 'y': -1.40, 'yaw_rad': -1.5708}, 'shoot': {'x': 1.12, 'y': -1.91, 'yaw_rad': -1.5708, 'box_yaw_rad': 1.5708}},
    4: {'approach': {'x': 1.12, 'y': -1.30, 'yaw_rad': 1.5708}, 'shoot': {'x': 1.12, 'y': -0.785, 'yaw_rad': 1.5708, 'box_yaw_rad': 1.5708}},
}


class PoseReader(Node):
    def __init__(self):
        super().__init__('record_9points')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def read_pose(self, timeout_sec: float = 3.0):
        end = time.monotonic() + timeout_sec
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                return lookup_map_pose(self.tf, self.get_clock().now().nanoseconds * 1e-9)
            except (TransformException, ValueError):
                continue
        return None


def capture_samples(point, directory):
    import cv2
    from collect_field_data import CameraGrabber, decode_to_bgr

    camera = CameraGrabber('/camera/image')
    directory.mkdir(parents=True, exist_ok=True)
    sequence = 0
    saved = 0
    try:
        deadline = time.monotonic() + 5.
        while saved < 5 and time.monotonic() < deadline:
            sequence, message = camera.wait_next_frame(sequence, timeout_sec=.5)
            if message is None:
                continue
            stamp = seconds(message.header.stamp)
            if not -.05 <= camera.get_clock().now().nanoseconds * 1e-9 - stamp <= .5:
                continue
            filename = directory / f'point{point}_{stamp:.9f}.jpg'
            if not cv2.imwrite(str(filename), decode_to_bgr(message)):
                raise OSError(f'Failed to save {filename}')
            saved += 1
    finally:
        camera.destroy_node()
    print(f'  已保存 {saved}/5 张图到 {directory}')
    return saved == 5


def main():
    parser = argparse.ArgumentParser(description='Record 9 field poses into a profile directory')
    parser.add_argument('--profile', default='field1', help='Profile name (e.g. field1, field2, match)')
    parser.add_argument('--max-points', type=int, default=4, choices=(1, 2, 3, 4),
                        help='Record home + points 1..N only (default 4 = all 9 points)')
    parser.add_argument('--out-dir', default='', help='Override output directory')
    parser.add_argument('--capture', action='store_true', help='Save five camera frames per approach')
    parser.add_argument('--resume', action='store_true', help='Resume interrupted recording')
    parser.add_argument('--half-length', type=float, default=0.22)
    parser.add_argument('--half-width', type=float, default=0.16)
    parser.add_argument('--box-length', type=float, default=0.53)
    parser.add_argument('--box-width', type=float, default=0.38)
    args = parser.parse_args()

    out_dir = Path(args.out_dir) if args.out_dir else (
        Path.home() / 'real_robot_ws' / 'src' / 'land_clearance_real' / 'config' / 'profiles' / args.profile
    )
    out_dir.mkdir(parents=True, exist_ok=True)

    data = {
        'calibrated': True,
        'robot_footprint': {
            'half_length': round(args.half_length, 4),
            'half_width': round(args.half_width, 4),
            'x_offset': 0.0,
        },
        'box_size': {
            'length': round(args.box_length, 4),
            'width': round(args.box_width, 4),
            'margin': 0.01,
        },
        'home': None,
        'points': {
            1: {'target_type': 'ring', 'approach': None, 'shoot': None},
            2: {'target_type': 'wheel', 'approach': None, 'shoot': None},
            3: {'target_type': 'moving', 'approach': None, 'shoot': None},
            4: {'target_type': 'moving', 'approach': None, 'shoot': None},
        },
    }

    active_sequence = [
        item for item in SEQUENCE
        if item[0] == 'home' or item[0][0] <= args.max_points
    ]

    progress = out_dir / f'.record_{args.max_points}.yaml'
    if args.resume and progress.exists():
        data = yaml.safe_load(progress.read_text(encoding='utf-8'))
    rclpy.init()
    node = PoseReader()
    try:
        print('================================================================')
        print(f'  9-Point Profile Recorder  profile={args.profile}  max_points={args.max_points} ({len(active_sequence)} poses)')
        print(f'  Output: {out_dir / "mission_points.yaml"}')
        print('  Make sure AMCL (--collect) is running before recording!')
        print('================================================================')
        for key, prompt in active_sequence:
            if args.resume:
                previous = data['home'] if key == 'home' else data['points'][key[0]][key[1]]
                if previous is not None:
                    print(f'  已采集 {key}: {previous}')
                    continue
            while True:
                print(f'\n>>> 把车摆到：{prompt}')
                print('    停稳后按 [Enter] 读取 map->base_footprint TF (输入 q 退出): ', end='', flush=True)
                ans = input().strip().lower()
                if ans in ('q', 'quit'):
                    print('Aborted without overwriting.')
                    return
                pose = node.read_pose(timeout_sec=3.0)
                if pose is None:
                    print('  [FAIL] 读取不到新鲜 map->base_footprint TF！确认 --collect 与 AMCL 已就绪后重试。')
                    continue
                x, y, yaw = pose
                print(f'  读取结果: x={x:.4f} m, y={y:.4f} m, yaw={yaw:.4f} rad ({math.degrees(yaw):.1f}°)')
                print('    输入 [Enter] 保存，输入 r 重测: ', end='', flush=True)
                confirm = input().strip().lower()
                if confirm in ('q', 'quit'):
                    return
                if confirm == 'r':
                    continue
                entry = {'x': round(x, 4), 'y': round(y, 4), 'yaw_rad': round(yaw, 4)}
                if key == 'home':
                    entry['box_yaw_rad'] = round(yaw, 4)
                    data['home'] = entry
                else:
                    pt, role = key
                    if args.capture and role == 'approach':
                        if not capture_samples(pt, Path.home() / 'field_data' / args.profile):
                            print('  图像不足，请保持静止并重测。')
                            continue
                    if role == 'shoot':
                        entry['box_yaw_rad'] = round(yaw, 4)
                    data['points'][pt][role] = entry
                temporary = progress.with_suffix('.tmp')
                temporary.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
                temporary.replace(progress)
                break

        for pt in range(args.max_points + 1, 5):
            data['points'][pt]['approach'] = dict(PLACEHOLDER_POINTS[pt]['approach'])
            data['points'][pt]['shoot'] = dict(PLACEHOLDER_POINTS[pt]['shoot'])

        mp_path = out_dir / 'mission_points.yaml'
        header = ''
        if args.max_points < 4:
            header = f'# NOTE: recorded up to point {args.max_points} only; re-record all 9 points before running max_points=4\n'
        temporary = mp_path.with_suffix('.tmp')
        temporary.write_text(header + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding='utf-8')
        temporary.replace(mp_path)
        print(f'\n[OK] Saved calibrated profile: {mp_path}')

        cc_path = out_dir / 'control_calib.yaml'
        if not cc_path.exists():
            cc_path.write_text(yaml.safe_dump({
                'maximum_speed': 0.45,
                'fine_max_lin': 0.12,
                'fine_min_lin': 0.05,
                'aim_max_ang': 0.30,
                'aim_min_ang': 0.06,
                'stop_speed_tol': 0.03,
                'stop_rotation_tol': 0.06,
                'announce_wait_sec': 0.5,
                'recognize_timeout_sec': 15.0,
                'aim_timeout_sec': 18.0,
                'max_aim_adjusts': 2,
                'ring_shots': 0,
                'dynamic_shots': 0,
                'allow_recv_stamp_fallback': False,
            }, sort_keys=False), encoding='utf-8')
            print(f'[OK] Created 50-pt control_calib.yaml: {cc_path}')

        sc_path = out_dir / 'shoot_calib.yaml'
        if not sc_path.exists():
            sc_path.write_text(yaml.safe_dump({
                'calibrated': False,
                'calib_width': 640,
                'calib_height': 480,
                'undistorted': True,
                'dist_150': {'u_hit': 320.0, 'v_hit': 240.0, 'delay_sec': 0.25},
                'dist_105': {'u_hit': 320.0, 'v_hit': 240.0, 'delay_sec': 0.20},
            }, sort_keys=False), encoding='utf-8')
        progress.unlink(missing_ok=True)
    except (KeyboardInterrupt, EOFError):
        print('\nInterrupted.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
