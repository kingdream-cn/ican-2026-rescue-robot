"""Perception callback fault injection; no hardware or ROS graph needed."""
import json
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('cv2')
from sensor_msgs.msg import Image
from std_msgs.msg import String
from land_clearance_real.ground_vision import GroundVision


@pytest.fixture
def vision(monkeypatch):
    clock = [100., 10.]
    monkeypatch.setattr('land_clearance_real.ground_vision.time.monotonic', lambda: clock[1])
    node = object.__new__(GroundVision)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(clock[0]*1e9)))
    node.request_key, node.request_at, node.frame = ('idle', 0, 0), None, None
    node.frame_seq, node.last_source_stamp = 0, 0.
    node.classifier, node.roi = None, (.1, .45, .9, .95)
    messages = []
    node.output = NS(publish=lambda msg: messages.append(json.loads(msg.data)))
    return node, clock, messages


def request(node, mode='ground', token=1):
    node.on_request(String(data=json.dumps({'mode': mode, 'point': 1, 'token': token})))


def image(stamp=100):
    msg = Image(); msg.header.stamp.sec = stamp
    msg.width, msg.height, msg.step, msg.encoding = 10, 10, 30, 'rgb8'
    msg.data = bytes([255]*300)
    return msg


def test_idle_never_decodes_or_infers(vision):
    node, _, messages = vision
    node.on_image(image()); node.tick()
    assert node.frame is None and not messages


def test_same_request_preserves_frame_but_new_token_discards_it(vision):
    node, _, _ = vision
    request(node); node.on_image(image()); request(node)
    assert node.frame is not None
    request(node, token=2)
    assert node.frame is None


@pytest.mark.parametrize('payload', ['null', '[]', '{', '{"mode":"ground","point":true,"token":1}'])
def test_malformed_request_clears_pending_frame(vision, payload):
    node, _, _ = vision
    request(node); node.on_image(image()); node.on_request(String(data=payload)); node.tick()
    assert node.frame is None and node.request_key[0] == 'idle'


def test_missing_model_rejects_and_each_frame_publishes_once(vision):
    node, _, messages = vision
    request(node); node.on_image(image()); node.tick(); node.tick()
    assert len(messages) == 1 and messages[0]['items'] == []
    assert messages[0]['stamp'] == 100 and messages[0]['stamp_source'] == 'camera_header'
    assert messages[0]['reason'] == 'model unavailable'


@pytest.mark.parametrize('stamp', [0, 99, 101])
def test_bad_camera_time_is_not_refreshed(vision, stamp):
    node, _, messages = vision
    request(node); node.on_image(image(stamp)); node.tick()
    assert messages[0]['stamp'] == stamp and not messages[0]['stamp_valid']
    assert not messages[0]['items']


def test_duplicate_source_stamp_is_rejected(vision):
    node, _, messages = vision
    request(node); node.on_image(image()); node.tick(); node.on_image(image()); node.tick()
    assert messages[0]['stamp_valid'] and not messages[1]['stamp_valid']


def test_request_heartbeat_loss_discards_image(vision):
    node, clock, messages = vision
    request(node); node.on_image(image()); clock[1] += .6; node.tick()
    assert not messages and node.frame is None


def test_inference_expiry_clears_result(vision):
    node, clock, messages = vision
    def slow_predict(*args):
        clock[0] += 1.
        return {'accepted': True}
    node.classifier = NS(predict=slow_predict)
    request(node); node.on_image(image()); node.tick()
    assert not messages[0]['stamp_valid'] and not messages[0]['items']


@pytest.mark.parametrize('mode', ['ring', 'markers'])
def test_unimplemented_modes_never_fabricate_detections(vision, mode):
    node, _, messages = vision
    request(node, mode); node.on_image(image()); node.tick()
    assert messages[0]['items'] == [] and messages[0]['reason'] == 'mode not implemented'
