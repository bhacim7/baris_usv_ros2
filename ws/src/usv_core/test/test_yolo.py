"""Tests for the YOLO model's input and output (usv_core.yolo)."""

import numpy as np
import pytest
from usv_core.yolo import decode, Letterbox, nms


def test_hd720_into_736x1280_gets_grey_rows_and_no_scaling():
    box = Letterbox(1280, 720, 1280, 736)
    assert box.scale == 1.0 and box.border == (8, 8, 0, 0)
    picture = np.zeros((720, 1280, 3), np.uint8)
    picture[:, :, 2] = 255                                # red, BGR
    blob = box.blob(picture)
    assert blob.shape == (1, 3, 736, 1280) and blob.dtype == np.float32
    assert blob[0, :, 7, 0] == pytest.approx([114 / 255] * 3)
    assert list(blob[0, :, 8, 0]) == [1.0, 0.0, 0.0]       # RGB


def test_hd720_into_608x1056_comes_back_to_the_same_pixels():
    box = Letterbox(1280, 720, 1056, 608)
    assert box.scale == pytest.approx(0.825) and box.border == (7, 7, 0, 0)
    assert box.blob(np.zeros((720, 1280, 3), np.uint8)).shape == (1, 3, 608, 1056)
    there = np.array([[100.0, 200.0, 300.0, 400.0]])
    assert box.to_picture(there * 0.825 + [0, 7, 0, 7]) == pytest.approx(there)
    assert box.to_picture(np.array([[-5.0, 0.0, 2000.0, 700.0]])).tolist() == \
        [[0.0, 0.0, 1280.0, 720.0]]


def raw(*found, classes=3, places=50):
    """Return a model output with these (cx, cy, w, h, class, score) in it."""
    out = np.zeros((1, 4 + classes, places), np.float32)
    for i, (cx, cy, w, h, cid, score) in enumerate(found):
        out[0, :4, i * 3] = cx, cy, w, h
        out[0, 4 + cid, i * 3] = score
    return out


def test_decode_keeps_the_best_of_one_object_and_other_classes():
    box = Letterbox(1280, 720, 1280, 736)
    out = decode(raw((100, 108, 40, 60, 1, 0.8), (101, 109, 40, 60, 1, 0.9),
                     (100, 108, 40, 60, 2, 0.6), (600, 300, 20, 20, 0, 0.3)), box, 0.43)
    assert [(b[4], round(b[5], 2)) for b in out] == [(1, 0.9), (2, 0.6)]
    assert out[0][:4] == pytest.approx((81, 71, 121, 131))   # 8 rows of grey taken off


def test_decode_of_an_empty_picture():
    assert decode(raw(), Letterbox(1280, 720, 1280, 736), 0.43) == []


def test_nms_leaves_neighbours_alone():
    boxes = np.array([[0, 0, 10, 10], [9, 0, 19, 10], [0, 1, 10, 11]], float)
    assert nms(boxes, np.array([0.5, 0.9, 0.8]), 0.7) == [1, 2]
