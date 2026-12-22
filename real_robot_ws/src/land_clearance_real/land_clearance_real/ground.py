"""Ground-only perception contract. No target localization or actuation."""
import math

import cv2
import numpy as np

LABELS = ('collapsed_ruins', 'landslide', 'trapped_people',
          'damaged_vehicle', 'rescue_camp', 'background')
DEFAULT_ROI = (.10, .45, .90, .95)  # x0, y0, x1, y1; normalized


def image_rgb(data, width, height, step, encoding):
    """Decode uint8 ROS rows, respecting padding and original encoding."""
    channels = {'mono8': 1, 'rgb8': 3, 'bgr8': 3}.get(encoding)
    if (channels is None or not 0 < width <= 4096 or not 0 < height <= 4096
            or step < width * channels or len(data) != height * step):
        raise ValueError('unsupported or malformed camera image')
    rows = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)
    pixels = rows[:, :width * channels].reshape(height, width, channels)
    if encoding == 'mono8':
        return np.repeat(pixels, 3, axis=2)
    return pixels[:, :, ::-1].copy() if encoding == 'bgr8' else pixels.copy()


def preprocess(rgb, roi=DEFAULT_ROI):
    if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3
            or len(roi) != 4 or not all(math.isfinite(v) for v in roi)):
        raise ValueError('invalid RGB image or ROI')
    x0, y0, x1, y1 = roi
    if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1):
        raise ValueError('ROI must be inside image')
    h, w = rgb.shape[:2]
    crop = rgb[int(h*y0):int(h*y1), int(w*x0):int(w*x1)]
    if not crop.size:
        raise ValueError('empty ground ROI')
    tensor = cv2.resize(crop, (224, 224), interpolation=cv2.INTER_LINEAR).astype(np.float32)
    tensor /= np.float32(255.)
    tensor -= np.array([.485, .456, .406], dtype=np.float32)
    tensor /= np.array([.229, .224, .225], dtype=np.float32)
    return np.ascontiguousarray(tensor.transpose(2, 0, 1)[None])


def classify_logits(logits):
    values = np.asarray(logits)
    if values.shape != (1, 6) or not np.isfinite(values).all():
        raise ValueError('expected finite logits of shape (1, 6)')
    values = values.astype(np.float64)[0]
    probs = np.exp(values - values.max())
    probs /= probs.sum()
    order = np.argsort(probs)
    best, second = int(order[-1]), int(order[-2])
    prob, runner_up = float(probs[best]), float(probs[second])
    return {'category': LABELS[best], 'prob': prob, 'top2_prob': runner_up,
            'accepted': best != 5 and prob >= .75 and prob-runner_up >= .25}


class GroundClassifier:
    def __init__(self, model_path):
        # Import lazily: standby and missing-model refusal do not require ORT.
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        options.add_session_config_entry('session.inter_op.allow_spinning', '0')
        self.session = ort.InferenceSession(str(model_path), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if (len(inputs) != 1 or inputs[0].name != 'input'
                or inputs[0].shape != [1, 3, 224, 224] or inputs[0].type != 'tensor(float)'
                or len(outputs) != 1 or outputs[0].name != 'logits'
                or outputs[0].shape != [1, 6] or outputs[0].type != 'tensor(float)'):
            raise ValueError('ONNX input/logits metadata disagrees with team contract')

    def predict(self, rgb, roi=DEFAULT_ROI):
        return classify_logits(self.session.run(['logits'],
                               {'input': preprocess(rgb, roi)})[0])
