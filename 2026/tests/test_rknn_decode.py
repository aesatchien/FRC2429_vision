"""
vision/rknn_decode.py on made-up tensors: build the raw output a model WOULD give for a box
we choose, and check decode() gives that box back.  No model, no NPU, numpy only.

    python -m pytest tests/test_rknn_decode.py -v

This proves the decoding math and the tensor layout as documented by Rockchip.  It does not
prove a real .rknn file matches that layout - docs/rknn.md phase 4 does.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from vision.rknn_decode import decode, nms, letterbox

SIZE = 640
GRIDS = (80, 40, 20)


def empty_outputs(num_classes, with_sum=True):
    out = []
    for g in GRIDS:
        out.append(np.zeros((1, 64, g, g), dtype=np.float32))
        out.append(np.zeros((1, num_classes, g, g), dtype=np.float32))
        if with_sum:
            out.append(np.zeros((1, 1, g, g), dtype=np.float32))
    return out


def put_box(outputs, branch, col, row, sides, class_id, score, per_branch=3):
    """Write one detection into grid cell (col, row): sides = cells to (left, top, right, bottom)."""
    box, cls = outputs[branch * per_branch], outputs[branch * per_branch + 1]
    for side, cells in enumerate(sides):
        box[0, side * 16 + cells, row, col] = 20.0     # a sharp peak at that bin -> expected value = cells
    cls[0, class_id, row, col] = score


def test_one_box_comes_back():
    out = empty_outputs(80)
    # stride 16 grid, cell (10, 5): centre at ((10.5)*16, (5.5)*16) = (168, 88)
    put_box(out, branch=1, col=10, row=5, sides=(2, 1, 3, 4), class_id=32, score=0.9)
    dets = decode(out, SIZE)
    assert len(dets) == 1
    d = dets[0]
    assert d['class_id'] == 32 and abs(d['score'] - 0.9) < 1e-6
    expected = (168 - 2 * 16, 88 - 1 * 16, 168 + 3 * 16, 88 + 4 * 16)
    assert np.allclose(d['box'], expected, atol=0.01), f"{d['box']} != {expected}"


def test_each_grid_uses_its_own_stride():
    for branch, grid in enumerate(GRIDS):
        out = empty_outputs(1)
        put_box(out, branch, col=3, row=2, sides=(1, 1, 1, 1), class_id=0, score=0.8)
        stride = SIZE / grid
        d = decode(out, SIZE)[0]
        assert np.allclose(d['box'], (2.5 * stride, 1.5 * stride, 4.5 * stride, 3.5 * stride), atol=0.01)


def test_threshold_and_ordering():
    out = empty_outputs(2)
    put_box(out, 0, 10, 10, (1, 1, 1, 1), 0, 0.30)
    put_box(out, 0, 40, 40, (1, 1, 1, 1), 1, 0.95)
    put_box(out, 0, 60, 60, (1, 1, 1, 1), 0, 0.10)     # below the threshold
    dets = decode(out, SIZE, conf_threshold=0.25)
    assert [d['class_id'] for d in dets] == [1, 0]
    assert dets[0]['score'] > dets[1]['score']


def test_overlapping_boxes_are_merged_by_nms():
    out = empty_outputs(1)
    # neighbouring cells describing nearly the same big box
    put_box(out, 1, 10, 10, (4, 4, 4, 4), 0, 0.9)
    put_box(out, 1, 11, 10, (5, 4, 3, 4), 0, 0.6)
    put_box(out, 1, 30, 30, (2, 2, 2, 2), 0, 0.7)      # a separate object
    dets = decode(out, SIZE)
    assert len(dets) == 2
    assert abs(dets[0]['score'] - 0.9) < 1e-6 and abs(dets[1]['score'] - 0.7) < 1e-6


def test_six_output_layout_and_bad_layouts():
    out = empty_outputs(1, with_sum=False)
    put_box(out, 2, 5, 5, (1, 1, 1, 1), 0, 0.8, per_branch=2)
    assert len(decode(out, SIZE)) == 1
    try:
        decode(out[:5], SIZE)
        raise AssertionError("5 outputs should have been refused")
    except ValueError:
        pass
    assert decode(empty_outputs(80), SIZE) == []


def test_nms_keeps_the_best_of_each_cluster():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], dtype=np.float32)
    scores = np.array([0.5, 0.9, 0.4], dtype=np.float32)
    assert nms(boxes, scores, 0.45) == [1, 2]


def test_letterbox_maps_back_to_the_camera_image():
    image = np.zeros((360, 640, 3), dtype=np.uint8)       # a 16:9 camera frame
    square, scale, pad_x, pad_y = letterbox(image, SIZE)
    assert square.shape == (SIZE, SIZE, 3)
    assert scale == 1.0 and pad_x == 0 and pad_y == 140   # 640 wide already; bars top and bottom
    # the camera's centre pixel lands in the centre of the square, and maps back
    box_x, box_y = 320 * scale + pad_x, 180 * scale + pad_y
    assert (box_x, box_y) == (320, 320)
    assert ((box_x - pad_x) / scale, (box_y - pad_y) / scale) == (320, 180)
