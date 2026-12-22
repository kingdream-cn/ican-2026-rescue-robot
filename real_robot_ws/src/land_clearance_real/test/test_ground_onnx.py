"""Tiny generated ONNX verifies interoperability, not a trained model's accuracy."""
import numpy as np
import pytest

onnx = pytest.importorskip('onnx')
pytest.importorskip('onnxruntime')
pytest.importorskip('cv2')
from land_clearance_real.ground import GroundClassifier


def make_model(path, output='logits', shape=(1, 6)):
    tensor = onnx.numpy_helper.from_array(np.array([[20, 0, 0, 0, 0, 0]], dtype=np.float32))
    graph = onnx.helper.make_graph(
        [onnx.helper.make_node('Constant', [], [output], value=tensor)], 'contract_fixture',
        [onnx.helper.make_tensor_value_info('input', onnx.TensorProto.FLOAT, [1, 3, 224, 224])],
        [onnx.helper.make_tensor_value_info(output, onnx.TensorProto.FLOAT, list(shape))])
    model = onnx.helper.make_model(graph, opset_imports=[onnx.helper.make_opsetid('', 13)])
    model.ir_version = 8
    onnx.save(model, str(path))


def test_real_cpu_runtime_load_and_inference(tmp_path):
    path = tmp_path/'fixture.onnx'
    make_model(path)
    classifier = GroundClassifier(path)
    result = classifier.predict(np.zeros((480, 640, 3), dtype=np.uint8))
    assert result['category'] == 'collapsed_ruins' and result['accepted']
    assert classifier.session.get_providers() == ['CPUExecutionProvider']


def test_wrong_output_contract_rejected(tmp_path):
    path = tmp_path/'wrong.onnx'
    make_model(path, output='probabilities')
    with pytest.raises(ValueError, match='metadata'):
        GroundClassifier(path)
