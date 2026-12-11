"""Testes unitários da deteção de objetos vermelhos com OpenCV."""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from cipri_navigation.vision_core import (VisionParams, detect_red_objects,  # noqa: E402
                                          draw_detections, is_close)


def blank(w=640, h=480):
    img = np.full((h, w, 3), 90, dtype=np.uint8)   # cinzento
    return img


def test_no_detection_on_grey_image():
    assert detect_red_objects(blank(), VisionParams()) == []


def test_detects_red_square_on_the_left():
    img = blank()
    cv2.rectangle(img, (60, 200), (140, 300), (0, 0, 230), -1)   # BGR vermelho
    dets = detect_red_objects(img, VisionParams())
    assert len(dets) == 1
    d = dets[0]
    assert d.bearing > 0           # à esquerda => ângulo positivo
    assert 60 <= d.cx <= 140


def test_ignores_green_and_blue():
    img = blank()
    cv2.rectangle(img, (100, 100), (200, 200), (0, 200, 0), -1)
    cv2.rectangle(img, (300, 100), (400, 200), (200, 0, 0), -1)
    assert detect_red_objects(img, VisionParams()) == []


def test_close_object_flag():
    params = VisionParams(close_area_ratio=0.06)
    img = blank()
    cv2.rectangle(img, (220, 120), (420, 360), (10, 10, 220), -1)   # ~15% da imagem
    dets = detect_red_objects(img, params)
    assert dets and is_close(dets[0], params)
    assert abs(dets[0].bearing) < 0.05   # praticamente centrado


def test_small_blobs_are_filtered():
    img = blank()
    cv2.rectangle(img, (10, 10), (14, 14), (0, 0, 230), -1)
    assert detect_red_objects(img, VisionParams(min_area=300)) == []


def test_draw_does_not_modify_input():
    img = blank()
    cv2.rectangle(img, (60, 200), (140, 300), (0, 0, 230), -1)
    original = img.copy()
    dets = detect_red_objects(img, VisionParams())
    out = draw_detections(img, dets, VisionParams())
    assert np.array_equal(img, original)
    assert out.shape == img.shape


def test_scale_for_resolution():
    from cipri_navigation.vision_core import scale_for_resolution
    base = VisionParams(min_area=300.0, close_area_ratio=0.06)
    assert scale_for_resolution(base, 640, 480).min_area == pytest.approx(300.0)
    lite = scale_for_resolution(base, 320, 240)
    assert lite.min_area == pytest.approx(75.0)
    assert lite.close_area_ratio == base.close_area_ratio
    assert base.min_area == 300.0   # o original não é alterado


def test_detects_in_lite_resolution():
    from cipri_navigation.vision_core import scale_for_resolution
    small = blank(320, 240)
    cv2.rectangle(small, (30, 100), (40, 110), (0, 0, 230), -1)  # contorno com ~100 px²
    params = scale_for_resolution(VisionParams(min_area=300.0), 320, 240)
    assert detect_red_objects(small, params)               # aceite com área mínima ajustada (75)
    assert not detect_red_objects(small, VisionParams(min_area=300.0))   # rejeitado sem ajuste
