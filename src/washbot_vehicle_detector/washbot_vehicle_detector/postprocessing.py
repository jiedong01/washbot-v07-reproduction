"""Decode raw YOLOv5 NHWC heads, class filtering and class-agnostic NMS."""
import numpy as np

ANCHORS = (
    ((10, 13), (16, 30), (33, 23)),
    ((30, 61), (62, 45), (59, 119)),
    ((116, 90), (156, 198), (373, 326)),
)
STRIDES = (8, 16, 32)


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -80, 80)))


def nms(boxes, scores, threshold, limit=100):
    order = np.argsort(-scores, kind="stable")[:1000]
    keep = []
    while order.size and len(keep) < limit:
        index = order[0]
        keep.append(index)
        rest = order[1:]
        if rest.size == 0:
            break
        upper = np.maximum(boxes[index, :2], boxes[rest, :2])
        lower = np.minimum(boxes[index, 2:], boxes[rest, 2:])
        intersection = np.maximum(lower - upper, 0).prod(axis=1)
        area0 = np.maximum(boxes[index, 2:] - boxes[index, :2], 0).prod()
        area1 = np.maximum(boxes[rest, 2:] - boxes[rest, :2], 0).prod(axis=1)
        iou = intersection / np.maximum(area0 + area1 - intersection, 1e-9)
        order = rest[iou <= threshold]
    return np.asarray(keep, dtype=np.int64)


def decode_heads(heads, size, geometry, confidence, nms_threshold,
                 anchors=ANCHORS, strides=STRIDES, num_classes=1,
                 vehicle_classes=(0,)):
    """Raw logits, 3 anchors per head; score = sigmoid(obj) * sigmoid(class)."""
    if len(heads) != 3:
        raise RuntimeError("Expected exactly three YOLOv5 detection heads")
    all_boxes, all_scores = [], []
    for head, stride, head_anchors in zip(heads, strides, anchors):
        if stride not in (8, 16, 32):
            raise RuntimeError("Unexpected detector stride")
        stride = int(stride)
        cells = size // stride
        raw = np.asarray(head)
        expected = (1, cells, cells, 3 * (num_classes + 5))
        if raw.shape != expected:
            raise RuntimeError("Unexpected output shape %s; expected %s" % (raw.shape, expected))
        if not np.isfinite(raw).all():
            raise RuntimeError("Model output contains NaN or infinity")
        values = raw.reshape(cells, cells, 3, num_classes + 5)
        # Reject candidates on objectness before decoding boxes.
        objectness = sigmoid(values[..., 4])
        ys, xs, ai = np.nonzero(objectness >= confidence)
        if not ys.size:
            continue
        selected = values[ys, xs, ai]
        scores = objectness[ys, xs, ai] * sigmoid(selected[:, 5:])[:, vehicle_classes].max(axis=1)
        valid = scores >= confidence
        if not valid.any():
            continue
        xy = (sigmoid(selected[valid, :2]) * 2 - 0.5 + np.stack((xs[valid], ys[valid]), axis=1)) * stride
        wh = (sigmoid(selected[valid, 2:4]) * 2) ** 2 * np.asarray(head_anchors)[ai[valid]]
        all_boxes.append(np.concatenate((xy - wh / 2, xy + wh / 2), axis=1))
        all_scores.append(scores[valid])
    if not all_boxes:
        return {"present": False, "detections": []}
    boxes = geometry.restore(np.concatenate(all_boxes))
    scores = np.concatenate(all_scores)
    valid = (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
    boxes, scores = boxes[valid], scores[valid]
    indices = nms(boxes, scores, nms_threshold)
    detections = [
        {"bbox": [float(v) for v in boxes[i]], "score": float(scores[i]),
         "class_name": "vehicle"}
        for i in indices
    ]
    return {"present": bool(detections), "detections": detections}
