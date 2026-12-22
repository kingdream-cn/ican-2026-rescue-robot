"""Ground contract checks with synthetic pixels; not a recognition accuracy report."""
import numpy as np
import pytest

pytest.importorskip('cv2', reason='OpenCV is required for the image preprocessing tests')
from land_clearance_real.ground import classify_logits, image_rgb, preprocess


@pytest.mark.parametrize('encoding,data,step', [
    ('rgb8', bytes([255, 0, 0, 99]), 4),
    ('bgr8', bytes([0, 0, 255, 99]), 4),
])
def test_color_channels_and_row_padding(encoding, data, step):
    rgb = image_rgb(data, 1, 1, step, encoding)
    assert rgb.tolist() == [[[255, 0, 0]]]
    tensor = preprocess(np.tile(rgb, (10, 10, 1)))
    expected = (np.array([1., 0., 0.])-[.485, .456, .406])/[.229, .224, .225]
    assert tensor.shape == (1, 3, 224, 224) and tensor.dtype == np.float32
    assert tensor.flags.c_contiguous
    np.testing.assert_allclose(tensor[0, :, 42, 42], expected, atol=1e-6)


def test_mono_and_padded_rows():
    rgb = image_rgb(bytes([20, 30, 99, 40, 50, 99]), 2, 2, 3, 'mono8')
    assert rgb[:, :, 0].tolist() == [[20, 30], [40, 50]]
    assert (rgb[:, :, 0] == rgb[:, :, 2]).all()


@pytest.mark.parametrize('width,height,step,encoding,data', [
    (0, 1, 3, 'rgb8', b'123'), (1, 1, 2, 'rgb8', b'12'),
    (1, 1, 3, 'rgb8', b'12'), (1, 1, 2, 'mono16', b'12'),
])
def test_invalid_image_rejected(width, height, step, encoding, data):
    with pytest.raises(ValueError):
        image_rgb(data, width, height, step, encoding)


def test_roi_excludes_outside_pixels():
    rgb = np.zeros((100, 100, 3), dtype=np.uint8)
    rgb[45:95, 10:90] = 255
    tensor = preprocess(rgb)
    expected = (np.ones(3)-[.485, .456, .406])/[.229, .224, .225]
    np.testing.assert_allclose(tensor[0, :, 0, 0], expected, atol=1e-6)
    np.testing.assert_allclose(tensor[0, :, -1, -1], expected, atol=1e-6)


@pytest.mark.parametrize('roi', [(-.1, .4, .9, .9), (.9, .4, .1, .9),
                                 (0., 0., 1., float('nan'))])
def test_invalid_roi_rejected(roi):
    with pytest.raises(ValueError):
        preprocess(np.zeros((100, 100, 3), dtype=np.uint8), roi)


@pytest.mark.parametrize('index,category', list(enumerate((
    'collapsed_ruins', 'landslide', 'trapped_people', 'damaged_vehicle', 'rescue_camp'))))
def test_business_label_order(index, category):
    values = np.zeros((1, 6)); values[0, index] = 10000
    result = classify_logits(values)
    assert result['accepted'] and result['category'] == category and result['prob'] == 1.


@pytest.mark.parametrize('values', [[[0, 0, 0, 0, 0, 20]], [[0, 0, 0, 0, 0, 0]],
                                  [[10, 10, 0, 0, 0, 0]]])
def test_background_and_ambiguous_logits_never_accepted(values):
    assert not classify_logits(values)['accepted']


@pytest.mark.parametrize('values', [np.zeros(6), np.zeros((1, 5)),
                                  [[float('nan'), 0, 0, 0, 0, 0]],
                                  [[float('inf'), 0, 0, 0, 0, 0]]])
def test_bad_model_output_rejected(values):
    with pytest.raises(ValueError):
        classify_logits(values)
