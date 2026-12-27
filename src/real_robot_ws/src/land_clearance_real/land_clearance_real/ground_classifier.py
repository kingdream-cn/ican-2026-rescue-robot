"""Zero-ROS 6-class ground image ONNX preprocessing and decision module.

Strictly follows docs/2 Interface B:
  - Input name: 'input', shape (1, 3, 224, 224), dtype float32, NCHW RGB
  - ImageNet mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225]
  - Output name: 'logits', shape (1, 6), raw un-softmaxed logits
  - Classes 0..4 map to rules.CATEGORIES; class 5 is 'background' (reject FIRST!)
"""
import os
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np

from .rules import CATEGORIES

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover - slim Humble CI image lacks OpenCV
    cv2 = None

INPUT_NAME = 'input'
OUTPUT_NAME = 'logits'
NUM_CLASSES = 6
BACKGROUND_INDEX = 5
INPUT_SIZE = 224

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
DEFAULT_ROI: Tuple[float, float, float, float] = (0.45, 0.95, 0.10, 0.90)  # y0, y1, x0, x1
ALL_CLASS_NAMES = (*CATEGORIES, 'background')


def to_rgb(image: np.ndarray, encoding: str) -> np.ndarray:
    """Convert raw image array to contiguous uint8 RGB according to ROS Image.encoding."""
    enc = encoding.lower()
    if enc in ('mono8', '8uc1'):
        if image.ndim == 3 and image.shape[2] == 1:
            gray = image[:, :, 0]
        elif image.ndim == 2:
            gray = image
        else:
            raise ValueError(f'mono8 expects 2D image, got shape {image.shape}')
        return np.ascontiguousarray(np.repeat(gray[:, :, None], 3, axis=2), dtype=np.uint8)
    if enc == 'bgr8':
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError(f'bgr8 expects (H, W, 3) image, got shape {image.shape}')
        return np.ascontiguousarray(image[:, :, ::-1], dtype=np.uint8)
    if enc == 'rgb8':
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError(f'rgb8 expects (H, W, 3) image, got shape {image.shape}')
        return np.ascontiguousarray(image, dtype=np.uint8)
    raise ValueError(f'unsupported image encoding: {encoding!r}')


def _resize_rgb(rgb: np.ndarray, size: int = INPUT_SIZE) -> np.ndarray:
    if cv2 is not None:
        return cv2.resize(rgb, (size, size), interpolation=cv2.INTER_LINEAR)
    # Pure-NumPy bilinear resize fallback (used only in minimal CI environments without OpenCV).
    h, w, c = rgb.shape
    if h == size and w == size:
        return rgb
    y = np.linspace(0, max(h - 1, 0), size, dtype=np.float32)
    x = np.linspace(0, max(w - 1, 0), size, dtype=np.float32)
    y0 = np.floor(y).astype(np.int32)
    x0 = np.floor(x).astype(np.int32)
    y1 = np.minimum(y0 + 1, h - 1)
    x1 = np.minimum(x0 + 1, w - 1)
    wy = (y - y0)[:, None, None]
    wx = (x - x0)[None, :, None]
    top = rgb[y0][:, x0] * (1.0 - wx) + rgb[y0][:, x1] * wx
    bot = rgb[y1][:, x0] * (1.0 - wx) + rgb[y1][:, x1] * wx
    out = top * (1.0 - wy) + bot * wy
    return np.clip(np.rint(out), 0, 255).astype(np.uint8).reshape(size, size, c)


def preprocess_ground_roi(
    image: np.ndarray,
    encoding: str,
    roi: Tuple[float, float, float, float] = DEFAULT_ROI,
) -> np.ndarray:
    """Convert ROS image -> ROI crop -> 224x224 -> ImageNet normalized float32 NCHW (1,3,224,224)."""
    rgb = to_rgb(image, encoding)
    h, w = rgb.shape[:2]
    y0f, y1f, x0f, x1f = roi
    if not (0.0 <= y0f < y1f <= 1.0 and 0.0 <= x0f < x1f <= 1.0):
        raise ValueError(f'invalid ROI ratios: {roi}')
    y0, y1 = int(round(h * y0f)), int(round(h * y1f))
    x0, x1 = int(round(w * x0f)), int(round(w * x1f))
    if y1 <= y0 or x1 <= x0:
        raise ValueError(f'empty ROI crop for image {w}x{h} and roi {roi}')
    crop = rgb[y0:y1, x0:x1]
    resized = _resize_rgb(crop, INPUT_SIZE)
    arr = resized.astype(np.float32) / np.float32(255.0)
    arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
    assert arr.dtype == np.float32
    chw = np.transpose(arr, (2, 0, 1))
    return np.ascontiguousarray(chw[None, :, :, :], dtype=np.float32)


def softmax_logits(logits: np.ndarray) -> np.ndarray:
    """Numerically stable softmax over 6 raw class logits."""
    arr = np.asarray(logits, dtype=np.float64)
    if arr.ndim == 2 and arr.shape[0] == 1:
        arr = arr[0]
    if arr.shape != (NUM_CLASSES,):
        raise ValueError(f'expected logits shape (1, {NUM_CLASSES}) or ({NUM_CLASSES},), got {logits.shape}')
    if not np.all(np.isfinite(arr)):
        raise ValueError('logits contain non-finite values')
    shifted = arr - np.max(arr)
    exps = np.exp(shifted)
    return exps / np.sum(exps)


def decide_ground(
    probs: np.ndarray,
    min_prob: float = 0.75,
    min_margin: float = 0.25,
) -> Dict[str, Optional[object]]:
    """Apply background rejection BEFORE indexing CATEGORIES, plus confidence and margin gates."""
    arr = np.asarray(probs, dtype=np.float64).reshape(-1)
    if arr.shape != (NUM_CLASSES,) or not np.all(np.isfinite(arr)):
        raise ValueError(f'expected {NUM_CLASSES} finite probabilities, got shape {arr.shape}')
    order = np.argsort(arr)[::-1]
    top1_id = int(order[0])
    top1_prob = float(arr[top1_id])
    top2_prob = float(arr[int(order[1])])
    if top1_id == BACKGROUND_INDEX:
        return {
            'accepted': False,
            'class_id': top1_id,
            'category': None,
            'prob': top1_prob,
            'top2_prob': top2_prob,
            'reason': 'background',
        }
    accepted = (top1_prob >= min_prob) and ((top1_prob - top2_prob) >= min_margin)
    return {
        'accepted': bool(accepted),
        'class_id': top1_id,
        'category': CATEGORIES[top1_id],
        'prob': top1_prob,
        'top2_prob': top2_prob,
        'reason': 'ok' if accepted else 'low_confidence',
    }


def decode_ros_image(data: bytes, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """Decode sensor_msgs/Image raw bytes without cv_bridge dependency."""
    enc = encoding.lower()
    if enc in ('mono8', '8uc1'):
        channels = 1
    elif enc in ('bgr8', 'rgb8'):
        channels = 3
    else:
        raise ValueError(f'unsupported image encoding: {encoding!r}')
    raw = np.frombuffer(data, dtype=np.uint8)
    expected_row = width * channels
    if step < expected_row:
        raise ValueError(f'invalid step {step} < width*channels {expected_row}')
    if raw.size < height * step:
        raise ValueError(f'image buffer too small: {raw.size} < {height * step}')
    rows = raw[:height * step].reshape((height, step))[:, :expected_row]
    if channels == 1:
        return rows.reshape((height, width))
    return rows.reshape((height, width, channels))


class OnnxGroundClassifier:
    """Single-threaded CPU ONNX Runtime session matching Raspberry Pi 4B constraints."""

    def __init__(self, model_path: str):
        import onnxruntime as ort  # type: ignore

        path = Path(model_path)
        if not path.is_file():
            raise FileNotFoundError(f'ONNX model not found: {path}')
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = ort.InferenceSession(
            str(path),
            sess_options=options,
            providers=['CPUExecutionProvider'],
        )
        input_names = [item.name for item in self.session.get_inputs()]
        output_names = [item.name for item in self.session.get_outputs()]
        if INPUT_NAME not in input_names:
            raise ValueError(f'ONNX missing required input {INPUT_NAME!r}; found {input_names}')
        if OUTPUT_NAME not in output_names:
            raise ValueError(f'ONNX missing required output {OUTPUT_NAME!r}; found {output_names}')
        self.model_path = str(path)

    def predict(
        self,
        image: np.ndarray,
        encoding: str,
        roi: Tuple[float, float, float, float] = DEFAULT_ROI,
        min_prob: float = 0.75,
        min_margin: float = 0.25,
    ) -> Dict[str, Optional[object]]:
        tensor = preprocess_ground_roi(image, encoding, roi=roi)
        logits = self.session.run([OUTPUT_NAME], {INPUT_NAME: tensor})[0]
        probs = softmax_logits(logits)
        return decide_ground(probs, min_prob=min_prob, min_margin=min_margin)


class FieldGroundClassifier(OnnxGroundClassifier):
    """Match the official cards on a rectified floor plane before trying ONNX."""

    def __init__(self, model_path: str):
        super().__init__(model_path)
        from .card_matcher import CardMatcher
        directory = os.environ.get('ICAN_CARD_DIR', Path.home() / 'ros2_ws/src/ican_vision/assets/point_targets')
        cv2.setNumThreads(1)
        self.cards = CardMatcher(directory)

    def predict(self, image, encoding, **options):
        if image.shape[:2] == (480, 640):
            match = self.cards.predict(image, encoding)
            if match['accepted']:
                return match
        return super().predict(image, encoding, **options)
