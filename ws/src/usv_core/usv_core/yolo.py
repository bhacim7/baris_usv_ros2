"""
A camera picture into a YOLO model and its raw output back into boxes. ROS-free, no GPU.

  Letterbox  the picture scaled to fit the model's input, grey bars on the sides left over
             (HD720 into the 736 x 1280 input: 8 rows above and below, not scaled), and box
             coordinates back to the picture
  decode     the exported model's raw output (1, 4 + classes, places): centre x, y, width,
             height in input pixels, one score per class -> the boxes above the confidence,
             the overlapping ones of the same class removed (NMS), as Ultralytics does it
             (checked against its non_max_suppression, 2026-12-23)

The model's input size and class count are the .engine's own (usv_nodes.trt_model); its class
list is not in the .engine: perception.yaml has it.
"""

import cv2
import numpy as np

GREY = 114                    # Ultralytics' letterbox colour
MAX_CANDIDATES = 3000         # before NMS, the best ones (nothing sensible has more)


class Letterbox:

    def __init__(self, width, height, input_width, input_height):
        self.scale = min(input_width / width, input_height / height)
        w, h = round(width * self.scale), round(height * self.scale)
        self.size = (w, h)
        dx, dy = (input_width - w) / 2, (input_height - h) / 2
        self.left, self.top = round(dx - 0.1), round(dy - 0.1)
        self.border = (self.top, input_height - h - self.top,
                       self.left, input_width - w - self.left)
        self.width, self.height = width, height

    def blob(self, bgr):
        """Return the picture as the model wants it: (1, 3, H, W) float32 RGB, 0 to 1."""
        if self.size != (self.width, self.height):
            bgr = cv2.resize(bgr, self.size, interpolation=cv2.INTER_LINEAR)
        if any(self.border):
            bgr = cv2.copyMakeBorder(bgr, *self.border, cv2.BORDER_CONSTANT,
                                     value=(GREY, GREY, GREY))
        return cv2.dnn.blobFromImage(bgr, 1.0 / 255.0, swapRB=True)

    def to_picture(self, xyxy):
        """Return boxes (N, 4) of the input in the picture's pixels, inside the picture."""
        out = (xyxy - (self.left, self.top, self.left, self.top)) / self.scale
        return np.clip(out, 0, (self.width, self.height, self.width, self.height))


def nms(xyxy, scores, iou_limit):
    """Return the indices of the boxes to keep, best first."""
    order = np.argsort(-scores, kind='stable')
    areas = np.prod(xyxy[:, 2:] - xyxy[:, :2], axis=1)
    keep = []
    while order.size:
        best, rest = order[0], order[1:]
        keep.append(int(best))
        top_left = np.maximum(xyxy[best, :2], xyxy[rest, :2])
        bottom_right = np.minimum(xyxy[best, 2:], xyxy[rest, 2:])
        shared = np.prod(np.clip(bottom_right - top_left, 0, None), axis=1)
        iou = shared / np.maximum(areas[best] + areas[rest] - shared, 1e-9)
        order = rest[iou <= iou_limit]
    return keep


def decode(output, letterbox, confidence, iou_limit=0.7):
    """Return [(x1, y1, x2, y2, class id, score), ...] in the picture's pixels, best first."""
    rows = output[0] if output.ndim == 3 else output          # (4 + classes, places)
    scores = rows[4:]
    best = scores.max(axis=0)
    found = np.flatnonzero(best > confidence)
    if not found.size:
        return []
    if found.size > MAX_CANDIDATES:
        found = found[np.argsort(-best[found], kind='stable')[:MAX_CANDIDATES]]
    ids = scores[:, found].argmax(axis=0)
    best = best[found].astype(np.float64)
    centre, half = rows[:2, found].T.astype(np.float64), rows[2:4, found].T / 2.0
    xyxy = np.hstack([centre - half, centre + half])
    # Each class far away from the others: only boxes of one class remove each other
    keep = nms(xyxy + (ids * 7680.0)[:, None], best, iou_limit)
    boxes = letterbox.to_picture(xyxy[keep])
    return [(*map(float, box), int(ids[k]), float(best[k])) for box, k in zip(boxes, keep)]
