"""
Turn the raw output of a Rockchip-style YOLOv8 / YOLO11 model into boxes.

STATUS: the math is unit-tested on made-up tensors (tests/test_rknn_decode.py).  It has NOT
been run against a real .rknn model on a real NPU yet - docs/rknn.md, phase 4, is where that
happens.  If the boxes there are wrong, this file is the first suspect.

WHY THIS EXISTS
---------------
The NPU cannot run the last few layers of YOLO well, so Rockchip's export
(github.com/airockchip/ultralytics_yolov8, used by rknn_model_zoo and by PhotonVision) cuts
them off.  The model then returns raw tensors and the CPU finishes the job - this file.

For a 640x640 input the model returns 9 arrays, 3 for each of 3 grid sizes, in this order:

    index  shape               what
    0      (1, 64, 80, 80)     box distances   - grid 80x80, stride 8  (small objects)
    1      (1, NC, 80, 80)     class scores, already 0..1 (sigmoid is inside the model)
    2      (1,  1, 80, 80)     sum of the class scores (a speed-up; not needed, ignored here)
    3-5    same for 40x40      stride 16
    6-8    same for 20x20      stride 32 (large objects)

NC is the number of classes: 80 for the stock COCO model, 1 for a one-class model of ours.

Box distances: 64 = 4 sides x 16 bins.  For each side (left, top, right, bottom) the 16
numbers are a probability distribution over "0, 1, ... 15 grid cells away"; the expected
value of that distribution is the distance from the cell centre to that side of the box.

No OpenCV and no RKNN import: numpy only, so it runs and tests anywhere.
"""

import numpy as np


def _softmax(x, axis):
    x = x - np.max(x, axis=axis, keepdims=True)
    e = np.exp(x)
    return e / np.sum(e, axis=axis, keepdims=True)


def _decode_branch(box, cls, input_size):
    """One grid size.  Returns (boxes N x 4 as x1,y1,x2,y2 in input pixels, scores N x NC)."""
    _, channels, h, w = box.shape
    bins = channels // 4
    stride = input_size / h
    # expected distance (in grid cells) to each of the four sides
    dist = _softmax(box.reshape(4, bins, h, w), axis=1)
    dist = np.sum(dist * np.arange(bins, dtype=np.float32).reshape(1, bins, 1, 1), axis=1)   # (4, h, w)
    col, row = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    x1 = (col + 0.5 - dist[0]) * stride
    y1 = (row + 0.5 - dist[1]) * stride
    x2 = (col + 0.5 + dist[2]) * stride
    y2 = (row + 0.5 + dist[3]) * stride
    boxes = np.stack([x1, y1, x2, y2], axis=-1).reshape(-1, 4)
    scores = cls[0].transpose(1, 2, 0).reshape(-1, cls.shape[1])
    return boxes, scores


def nms(boxes, scores, iou_threshold):
    """Indices of the boxes to keep: highest score first, dropping any that overlap a kept one."""
    order = np.argsort(scores)[::-1]
    areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    keep = []
    while order.size:
        i = order[0]
        keep.append(int(i))
        rest = order[1:]
        w = np.maximum(0.0, np.minimum(boxes[i, 2], boxes[rest, 2]) - np.maximum(boxes[i, 0], boxes[rest, 0]))
        h = np.maximum(0.0, np.minimum(boxes[i, 3], boxes[rest, 3]) - np.maximum(boxes[i, 1], boxes[rest, 1]))
        overlap = w * h
        iou = overlap / (areas[i] + areas[rest] - overlap + 1e-9)
        order = rest[iou <= iou_threshold]
    return keep


def decode(outputs, input_size=640, conf_threshold=0.25, iou_threshold=0.45):
    """Raw model outputs -> list of detections, best first.

    outputs         the list rknn.inference() returns (9 arrays, see the table above;
                    6 also works, for an export without the score-sum arrays)
    input_size      the square size the model was exported for (640)
    returns         [{'box': (x1, y1, x2, y2), 'score': float, 'class_id': int}, ...]
                    box is in pixels of the input_size x input_size image the model saw -
                    scale it back to the camera image yourself (see letterbox()).
    """
    outputs = [np.asarray(o, dtype=np.float32) for o in outputs]
    if len(outputs) not in (6, 9):
        raise ValueError(f"expected 6 or 9 output arrays, got {len(outputs)}: {[o.shape for o in outputs]}")
    per_branch = len(outputs) // 3
    all_boxes, all_scores = [], []
    for branch in range(3):
        box, cls = outputs[branch * per_branch], outputs[branch * per_branch + 1]
        if box.ndim != 4 or box.shape[1] % 4 or box.shape[2:] != cls.shape[2:]:
            raise ValueError(f"branch {branch}: box {box.shape} / class {cls.shape} are not the "
                             f"Rockchip YOLOv8 layout - see the table at the top of vision/rknn_decode.py")
        boxes, scores = _decode_branch(box, cls, input_size)
        all_boxes.append(boxes)
        all_scores.append(scores)
    boxes, scores = np.concatenate(all_boxes), np.concatenate(all_scores)

    class_ids = np.argmax(scores, axis=1)
    best = scores[np.arange(len(scores)), class_ids]
    mask = best >= conf_threshold
    boxes, best, class_ids = boxes[mask], best[mask], class_ids[mask]

    detections = []
    for class_id in np.unique(class_ids):          # NMS per class
        idx = np.where(class_ids == class_id)[0]
        for k in nms(boxes[idx], best[idx], iou_threshold):
            i = idx[k]
            detections.append({'box': tuple(float(v) for v in boxes[i]), 'score': float(best[i]),
                               'class_id': int(class_id)})
    detections.sort(key=lambda d: d['score'], reverse=True)
    return detections


def letterbox(image, input_size=640, fill=114):
    """Fit a camera image into the square the model wants, keeping its shape (grey bars added).

    Returns (square image, scale, pad_x, pad_y).  A box from decode() maps back to the camera
    image with:   camera_x = (box_x - pad_x) / scale     camera_y = (box_y - pad_y) / scale
    Needs OpenCV, imported here so the rest of this file does not.
    """
    import cv2
    h, w = image.shape[:2]
    scale = min(input_size / w, input_size / h)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    pad_x, pad_y = (input_size - new_w) // 2, (input_size - new_h) // 2
    square = np.full((input_size, input_size, 3), fill, dtype=np.uint8)
    square[pad_y:pad_y + new_h, pad_x:pad_x + new_w] = cv2.resize(image, (new_w, new_h))
    return square, scale, pad_x, pad_y
