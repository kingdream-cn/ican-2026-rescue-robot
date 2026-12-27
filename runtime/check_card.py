#!/usr/bin/env python3
"""停车盲测。每次只放一张卡，保持到采集结束。"""

import argparse
from collections import Counter, deque
from datetime import datetime
import json
import os
from pathlib import Path
import sys
from tempfile import mkdtemp
from threading import Timer
from time import monotonic

ROOT = Path(__file__).resolve().parent
PACKAGE = ROOT / 'ws/src/land_clearance_real'
sys.path[:0] = [str(ROOT / 'deps'), str(PACKAGE)]
os.environ['OPENBLAS_NUM_THREADS'] = '1'

import cv2
from land_clearance_real.ground_classifier import DEFAULT_ROI, FieldGroundClassifier
from land_clearance_real.rules import valid_recognition

CROPS = (DEFAULT_ROI, (.45, .95, .05, .95), (.43, .93, .1, .9))
NAMES = {
    'collapsed_ruins': '坍塌废墟', 'landslide': '滑坡塌方', 'trapped_people': '被困人员',
    'damaged_vehicle': '受损车辆', 'rescue_camp': '救援营地', None: '背景',
}


def capture_timeout():
    print('相机采集超时，检查 USB 连接及相机占用。', file=sys.stderr, flush=True)
    os._exit(124)


def camera_frames():
    camera = cv2.VideoCapture()
    watchdog = Timer(20, capture_timeout)
    watchdog.daemon = True
    watchdog.start()
    try:
        if not camera.open('/dev/camera', cv2.CAP_V4L2):
            raise RuntimeError('无法打开 /dev/camera')
        mjpg = cv2.VideoWriter_fourcc(*'MJPG')
        camera.set(cv2.CAP_PROP_FOURCC, mjpg)
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        camera.set(cv2.CAP_PROP_FPS, 10)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if camera.get(cv2.CAP_PROP_FOURCC) != mjpg:
            raise RuntimeError('相机未启用 MJPG')
        for index in range(3 + 12 * len(CROPS)):
            ok, image = camera.read()
            if not ok or image is None or image.shape != (480, 640, 3):
                raise RuntimeError('相机未输出 640×480 彩色图像')
            if index >= 3:
                yield image, None
    finally:
        camera.release()
        watchdog.cancel()


def replay_frames(folder):
    for path in sorted(folder.iterdir()):
        if path.suffix.lower() in ('.jpg', '.jpeg', '.png'):
            image = cv2.imread(str(path))
            if image is None:
                raise ValueError(f'图片读取失败 {path}')
            yield image, path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path, help='离线回放同一张卡的一组连续照片')
    parser.add_argument('--output', type=Path, default=Path.home() / 'icar_logs/card_tests')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    classifier = FieldGroundClassifier(str(PACKAGE / 'models/ground_cls.onnx'))
    frames = replay_frames(args.images) if args.images else camera_frames()
    votes = deque(maxlen=3)
    accepted = Counter()
    records = []
    originals = []
    first_vote = None
    previous = None
    try:
        for index, (image, source) in enumerate(frames):
            captured = monotonic()
            crop = CROPS[(index // 12) % len(CROPS)]
            result = classifier.predict(image, 'bgr8', roi=crop)
            now = monotonic()
            if previous is not None and now - previous > 1.5:
                votes.clear()
            previous = now
            if now - captured > .35:
                result.update(accepted=False, reason='stale')
            if valid_recognition(result):
                category = result['category']
                accepted[category] += 1
                votes.append(category)
                if first_vote is None and len(votes) == 3 and len(set(votes)) == 1:
                    first_vote = category
            else:
                votes.clear()
            if source is None:
                source = f'frame_{index:03d}.png'
                originals.append((source, image))
            records.append(dict(result, image=str(source), roi=crop, age=now - captured))
    finally:
        frames.close()
    if not records:
        raise ValueError('未找到照片')

    output = args.output
    output.mkdir(parents=True, exist_ok=True, mode=0o700)
    folder = Path(mkdtemp(dir=output, prefix=datetime.now().strftime('%Y%m%d_%H%M%S_')))
    print(f'共 {len(records)} 帧，记录保存在 {folder}', flush=True)
    for name, image in originals:
        if not cv2.imwrite(str(folder / name), image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError(f'原图保存失败 {name}')
    report = dict(first_vote=first_vote, accepted=accepted, frames=records)
    (folder / 'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    for category, count in accepted.items():
        print(f'{NAMES[category]}  {count} 帧')
        for key, label in [('score', '模板相关系数'), ('prob', '模型概率')]:
            values = [row[key] for row in records if row['accepted'] and row['category'] == category and key in row]
            if values:
                print(f'  {label} {len(values)} 帧  {min(values):.3f}～{max(values):.3f}')
    print(f'拒识 {len(records) - sum(accepted.values())} 帧')
    if first_vote is not None:
        print(f'首次连续三帧一致  {NAMES[first_vote]}')
    else:
        print('无结果，未取得连续三帧一致判断')
    if len(accepted) > 1:
        print('识别冲突，同一张卡出现多个高置信类别')
        return 3
    return 0 if first_vote is not None else 2


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError, cv2.error) as error:
        sys.exit(f'盲测失败，{error}')
