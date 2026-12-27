#!/usr/bin/env python3
"""Train 6-class ground classifier (5 disaster classes + background) and export ONNX.

Uses the EXACT preprocessing/decision helpers from land_clearance_real.ground_classifier
so PC training, alignment verification, and Raspberry Pi runtime match bit-for-bit.

Usage (with /home/kingdream/.venv-ican-train/bin/python):
  python train_ground_onnx.py \
    --templates official_backup/ros2_ws_src/ican_vision/assets/point_targets \
    --field-data ~/field_data \
    --out-model real_robot_ws/src/land_clearance_real/models/ground_cls.onnx \
    --align-dir real_robot_ws/alignment_samples \
    --epochs 25
"""
import argparse
import json
import random
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
PKG_ROOT = REPO_ROOT / 'real_robot_ws' / 'src' / 'land_clearance_real'
sys.path.insert(0, str(PKG_ROOT))

from land_clearance_real.ground_classifier import (  # noqa: E402
    ALL_CLASS_NAMES,
    BACKGROUND_INDEX,
    DEFAULT_ROI,
    IMAGENET_MEAN,
    IMAGENET_STD,
    INPUT_NAME,
    INPUT_SIZE,
    NUM_CLASSES,
    OUTPUT_NAME,
    decide_ground,
    preprocess_ground_roi,
    softmax_logits,
)

# Verified from official_backup/ros2_ws_src/ican_vision/ican_vision/plate_localizer.py
TEMPLATE_MAP = {
    '1.png': 'collapsed_ruins', '2.png': 'collapsed_ruins',
    '3.png': 'damaged_vehicle', '4.png': 'damaged_vehicle',
    '5.png': 'landslide',       '6.png': 'landslide',
    '7.png': 'rescue_camp',     '8.png': 'rescue_camp',
    '9.png': 'trapped_people',  '10.png': 'trapped_people',
}
CLASS_TO_ID = {name: i for i, name in enumerate(ALL_CLASS_NAMES)}


def extract_batch_id(path: Path) -> str:
    # Field captures follow <batch>_<mmdd_hhmmss>_<idx>.jpg
    parts = path.stem.split('_')
    return parts[0] if len(parts) >= 3 else 'template'


def augment_bgr(img: np.ndarray, rng: random.Random, is_template: bool = False) -> np.ndarray:
    h, w = img.shape[:2]
    out = img.copy()

    # Perspective warp (stronger for flat official templates).
    strength = 0.16 if is_template else 0.08
    dx = w * strength
    dy = h * strength
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    dst = np.float32([
        [rng.uniform(0, dx), rng.uniform(0, dy)],
        [w - rng.uniform(0, dx), rng.uniform(0, dy)],
        [w - rng.uniform(0, dx), h - rng.uniform(0, dy)],
        [rng.uniform(0, dx), h - rng.uniform(0, dy)],
    ])
    mat = cv2.getPerspectiveTransform(src, dst)
    border = (rng.randint(15, 70), rng.randint(35, 110), rng.randint(60, 160))  # dark blue mat hues
    out = cv2.warpPerspective(out, mat, (w, h), borderMode=cv2.BORDER_CONSTANT, borderValue=border)

    # For ~70% of clean templates, embed inside a simulated dark-blue floor canvas
    # so the model matches real ground posters framed inside the camera's bottom-half ROI.
    if is_template and rng.random() < 0.70:
        canvas_h, canvas_w = h, w
        canvas = np.zeros((canvas_h, canvas_w, 3), dtype=np.uint8)
        canvas[:, :, 0] = rng.randint(45, 155)  # B
        canvas[:, :, 1] = rng.randint(25, 100)  # G
        canvas[:, :, 2] = rng.randint(12, 68)   # R
        noise = np.random.randint(-8, 9, size=canvas.shape, dtype=np.int16)
        canvas = np.clip(canvas.astype(np.int16) + noise, 0, 255).astype(np.uint8)
        scale = rng.uniform(0.65, 0.95)
        nw, nh = max(16, int(round(w * scale))), max(16, int(round(h * scale)))
        resized = cv2.resize(out, (nw, nh), interpolation=cv2.INTER_LINEAR)
        max_ox, max_oy = max(0, canvas_w - nw), max(0, canvas_h - nh)
        ox = rng.randint(0, max_ox) if max_ox > 0 else 0
        oy = rng.randint(0, max_oy) if max_oy > 0 else 0
        canvas[oy:oy + nh, ox:ox + nw] = resized
        out = canvas

    # Reflective transparent film glare simulation.
    if rng.random() < 0.65:
        gx = rng.uniform(0.15, 0.85) * w
        gy = rng.uniform(0.15, 0.85) * h
        rad = rng.uniform(0.18, 0.48) * max(h, w)
        yy, xx = np.ogrid[:h, :w]
        blob = np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / (2.0 * rad * rad)).astype(np.float32)
        strength_g = rng.uniform(45.0, 140.0)
        out = np.clip(out.astype(np.float32) + blob[:, :, None] * strength_g, 0, 255).astype(np.uint8)

    # Brightness / contrast / slight color jitter.
    alpha = rng.uniform(0.65, 1.35)
    beta = rng.uniform(-35, 35)
    out = np.clip(out.astype(np.float32) * alpha + beta, 0, 255).astype(np.uint8)
    if rng.random() < 0.35:
        k = rng.choice([3, 5])
        out = cv2.GaussianBlur(out, (k, k), 0)
    return out


def make_tensor(bgr: np.ndarray, roi=DEFAULT_ROI, use_roi: bool = True) -> np.ndarray:
    if use_roi:
        return preprocess_ground_roi(bgr, 'bgr8', roi=roi)[0]
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    resized = cv2.resize(rgb, (INPUT_SIZE, INPUT_SIZE), interpolation=cv2.INTER_LINEAR)
    arr = (resized.astype(np.float32) / np.float32(255.0) - IMAGENET_MEAN) / IMAGENET_STD
    return np.ascontiguousarray(np.transpose(arr, (2, 0, 1)), dtype=np.float32)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--templates', required=True, help='Path to official point_targets/ folder')
    parser.add_argument('--field-data', default='', help='Path to field_data/ folder with 0..5 class subdirs')
    parser.add_argument('--out-model', required=True, help='Destination ONNX path')
    parser.add_argument('--align-dir', default='', help='Directory to write 3 parity alignment images')
    parser.add_argument('--epochs', type=int, default=25)
    parser.add_argument('--batch-size', type=int, default=32)
    parser.add_argument('--lr', type=float, default=1e-3)
    parser.add_argument('--seed', type=int, default=42)
    args = parser.parse_args()

    import onnxruntime as ort
    import torch
    import torch.nn as nn
    from torch.utils.data import DataLoader, Dataset
    from torchvision import models

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f'==> Training device: {device}')

    templates_dir = Path(args.templates)
    template_items = []
    for fname, cls_name in sorted(TEMPLATE_MAP.items()):
        p = templates_dir / fname
        if not p.is_file():
            raise FileNotFoundError(f'Missing official template: {p}')
        template_items.append((p, CLASS_TO_ID[cls_name], 'template', True))

    field_train, field_val = [], []
    if args.field_data and Path(args.field_data).is_dir():
        fd = Path(args.field_data)
        for cls_name in ALL_CLASS_NAMES:
            cls_dir = fd / cls_name
            if not cls_dir.is_dir():
                continue
            imgs = sorted(p for p in cls_dir.iterdir() if p.suffix.lower() in ('.jpg', '.jpeg', '.png'))
            by_batch = {}
            for p in imgs:
                by_batch.setdefault(extract_batch_id(p), []).append(p)
            batches = sorted(by_batch.keys())
            if len(batches) >= 2:
                val_batch = batches[-1]
                for b in batches[:-1]:
                    for p in by_batch[b]:
                        field_train.append((p, CLASS_TO_ID[cls_name], b, False))
                for p in by_batch[val_batch]:
                    field_val.append((p, CLASS_TO_ID[cls_name], val_batch, False))
            else:
                print(f'  [WARN] Class {cls_name} has only {len(batches)} batch(es); collect >=2 batches for real split.')
                for b in batches:
                    for p in by_batch[b]:
                        field_train.append((p, CLASS_TO_ID[cls_name], b, False))

    print(f'==> Loaded templates={len(template_items)}, field_train={len(field_train)}, field_val={len(field_val)}')

    # Build synthetic negative (dark blue mat / black wall / glare) samples to supplement background class.
    synth_bg_count = 40
    class GroundDS(Dataset):
        def __init__(self, items, repeats=1, train=True):
            self.items = items
            self.repeats = repeats
            self.train = train
            self.rng = random.Random(args.seed + (0 if train else 999))

        def __len__(self):
            return len(self.items) * self.repeats + (synth_bg_count if self.train else 0)

        def __getitem__(self, idx):
            if idx >= len(self.items) * self.repeats:
                # Synthetic dark-blue / gray-black mat background with optional glare.
                h, w = 240, 320
                base = np.zeros((h, w, 3), dtype=np.uint8)
                base[:, :, 0] = self.rng.randint(40, 150)  # B
                base[:, :, 1] = self.rng.randint(20, 95)   # G
                base[:, :, 2] = self.rng.randint(10, 65)   # R
                noise = np.random.randint(-12, 13, size=base.shape, dtype=np.int16)
                img = np.clip(base.astype(np.int16) + noise, 0, 255).astype(np.uint8)
                img = augment_bgr(img, self.rng, is_template=False)
                return torch.from_numpy(make_tensor(img, use_roi=False)), BACKGROUND_INDEX

            path, label, _, is_tpl = self.items[idx % len(self.items)]
            img = cv2.imread(str(path))
            if img is None:
                raise RuntimeError(f'Failed to read image: {path}')
            if self.train:
                img = augment_bgr(img, self.rng, is_template=is_tpl)
            x = make_tensor(img, use_roi=(not is_tpl))
            return torch.from_numpy(x), label

    train_items = template_items * 8 + field_train
    train_ds = GroundDS(train_items, repeats=1, train=True)
    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, num_workers=0)

    weights = models.MobileNet_V3_Small_Weights.DEFAULT
    model = models.mobilenet_v3_small(weights=weights)
    in_features = model.classifier[3].in_features
    model.classifier[3] = nn.Linear(in_features, NUM_CLASSES)
    model = model.to(device)

    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs)
    criterion = nn.CrossEntropyLoss(label_smoothing=0.05)

    for epoch in range(1, args.epochs + 1):
        model.train()
        total_loss, correct, total = 0.0, 0, 0
        for xb, yb in train_loader:
            xb, yb = xb.to(device), yb.to(device)
            optimizer.zero_grad()
            logits = model(xb)
            loss = criterion(logits, yb)
            loss.backward()
            optimizer.step()
            total_loss += float(loss.item()) * len(yb)
            correct += int((logits.argmax(dim=1) == yb).sum().item())
            total += len(yb)
        scheduler.step()
        if epoch == 1 or epoch % 5 == 0 or epoch == args.epochs:
            print(f'  Epoch {epoch:02d}/{args.epochs}  loss={total_loss/max(1,total):.4f}  train_acc={correct/max(1,total):.4f}')

    # Batch-split validation with exact runtime thresholds.
    model.eval()
    if field_val:
        biz_ok, biz_total, bg_fp, bg_total = 0, 0, 0, 0
        with torch.no_grad():
            for path, label, _, _ in field_val:
                bgr = cv2.imread(str(path))
                tensor = torch.from_numpy(preprocess_ground_roi(bgr, 'bgr8')).to(device)
                logits = model(tensor).cpu().numpy()
                decision = decide_ground(softmax_logits(logits))
                if label == BACKGROUND_INDEX:
                    bg_total += 1
                    if decision['accepted']:
                        bg_fp += 1
                else:
                    biz_total += 1
                    if decision['accepted'] and decision['class_id'] == label:
                        biz_ok += 1
        print(f'==> Batch-split VAL: business_acc={biz_ok}/{biz_total}, bg_false_accept={bg_fp}/{bg_total}')

    # Export ONNX (opset 17, static 1x3x224x224 -> 1x6).
    out_model = Path(args.out_model)
    out_model.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.randn(1, 3, INPUT_SIZE, INPUT_SIZE, dtype=torch.float32)
    model_cpu = model.to('cpu').eval()
    torch.onnx.export(
        model_cpu,
        dummy,
        str(out_model),
        export_params=True,
        opset_version=17,
        do_constant_folding=True,
        input_names=[INPUT_NAME],
        output_names=[OUTPUT_NAME],
        dynamo=False,
    )
    print(f'==> Exported ONNX: {out_model} ({out_model.stat().st_size / 1e6:.2f} MB)')

    # Verify PyTorch vs ONNXRuntime parity on 3 alignment samples.
    align_sources = [p for p, _, _, _ in (field_val[:3] if len(field_val) >= 3 else template_items[:3])]
    sess = ort.InferenceSession(str(out_model), providers=['CPUExecutionProvider'])
    max_diff = 0.0
    align_meta = []
    if args.align_dir:
        ad = Path(args.align_dir)
        ad.mkdir(parents=True, exist_ok=True)
    for i, src in enumerate(align_sources):
        bgr = cv2.imread(str(src))
        inp = preprocess_ground_roi(bgr, 'bgr8') if src not in [p for p, _, _, _ in template_items] else make_tensor(bgr, use_roi=False)[None, ...]
        with torch.no_grad():
            pt_out = model_cpu(torch.from_numpy(inp)).numpy()
        ort_out = sess.run([OUTPUT_NAME], {INPUT_NAME: inp})[0]
        diff = float(np.max(np.abs(pt_out - ort_out)))
        max_diff = max(max_diff, diff)
        align_meta.append({'sample': src.name, 'max_abs_diff': diff, 'logits': ort_out[0].tolist()})
        if args.align_dir:
            shutil.copy2(src, Path(args.align_dir) / f'align_{i}_{src.name}')
    if args.align_dir:
        (Path(args.align_dir) / 'parity.json').write_text(json.dumps(align_meta, indent=2), encoding='utf-8')
    print(f'==> PyTorch vs ORT parity max_abs_diff = {max_diff:.6e} (require < 1e-3)')
    assert max_diff < 1e-3, f'Parity check failed: {max_diff}'

    # Quick ONNX runtime check when no field validation set is available.
    if not field_val:
        from land_clearance_real.ground_classifier import OnnxGroundClassifier

        clf = OnnxGroundClassifier(str(out_model))
        tpl_ok = 0
        for p, label, _, _ in template_items:
            bgr = cv2.imread(str(p))
            res = clf.predict(bgr, 'bgr8', roi=(0.0, 1.0, 0.0, 1.0))
            ok = bool(res['accepted'] and res['class_id'] == label)
            tpl_ok += int(ok)
            if not ok:
                print(f'  [WARN] Template mismatch {p.name}: expected={label} got={res}')
        rng_bg = random.Random(args.seed + 2026)
        bg_fp = 0
        for i in range(20):
            base = np.zeros((240, 320, 3), dtype=np.uint8)
            if i < 14:
                # Dark-blue floor mat hues
                base[:, :, 0] = rng_bg.randint(40, 155)
                base[:, :, 1] = rng_bg.randint(20, 100)
                base[:, :, 2] = rng_bg.randint(10, 65)
            else:
                # Gray-black wall hues
                v = rng_bg.randint(15, 75)
                base[:, :] = (v, v, v)
            noise = np.random.randint(-10, 11, size=base.shape, dtype=np.int16)
            bg = np.clip(base.astype(np.int16) + noise, 0, 255).astype(np.uint8)
            bg = augment_bgr(bg, rng_bg, is_template=False)
            res = clf.predict(bg, 'bgr8', roi=(0.0, 1.0, 0.0, 1.0))
            if res['accepted']:
                bg_fp += 1
        print(f'==> ONNX quick check: templates={tpl_ok}/{len(template_items)}, synth_bg_false_accept={bg_fp}/20')


if __name__ == '__main__':
    main()
