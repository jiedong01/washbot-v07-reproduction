"""Shared metrics: image presence confusion and greedy bbox matching at IoU=.50.

This is fixed-threshold precision/recall, not COCO mAP. Each prediction and
ground-truth box can match at most once, in descending confidence order.
"""
import numpy as np


def evaluate_records(records):
    image_tp = image_fp = image_tn = image_fn = 0
    box_tp = box_fp = box_fn = 0
    for row in records:
        gt = np.asarray(row["ground_truth"], dtype=np.float32).reshape(-1, 4)
        detections = sorted(row["result"]["detections"], key=lambda d: -d["score"])
        positive, predicted = bool(len(gt)), bool(detections)
        image_tp += positive and predicted
        image_fp += not positive and predicted
        image_tn += not positive and not predicted
        image_fn += positive and not predicted
        used = set()
        for det in detections:
            box = np.asarray(det["bbox"], dtype=np.float32)
            if not len(gt):
                box_fp += 1
                continue
            intersection = np.maximum(np.minimum(box[2:], gt[:, 2:]) - np.maximum(box[:2], gt[:, :2]), 0).prod(axis=1)
            union = np.maximum(box[2:] - box[:2], 0).prod() + np.maximum(gt[:, 2:] - gt[:, :2], 0).prod(axis=1) - intersection
            overlaps = intersection / np.maximum(union, 1e-9)
            if used:
                overlaps[list(used)] = -1
            index = int(overlaps.argmax())
            if overlaps[index] >= 0.5:
                used.add(index)
                box_tp += 1
            else:
                box_fp += 1
        box_fn += len(gt) - len(used)
    precision = box_tp / max(box_tp + box_fp, 1)
    recall = box_tp / max(box_tp + box_fn, 1)
    return {"images": len(records), "positive_images": image_tp + image_fn,
            "negative_images": image_tn + image_fp,
            "image_tp": image_tp, "image_fp": image_fp, "image_tn": image_tn, "image_fn": image_fn,
            "image_precision": image_tp / max(image_tp + image_fp, 1),
            "image_recall": image_tp / max(image_tp + image_fn, 1),
            "negative_false_positive_rate": image_fp / max(image_tn + image_fp, 1),
            "box_tp_iou50": box_tp, "box_fp_iou50": box_fp, "box_fn_iou50": box_fn,
            "box_precision_iou50": precision, "box_recall_iou50": recall,
            "box_f1_iou50": 2 * precision * recall / max(precision + recall, 1e-9),
            "metric_note": "Fixed confidence threshold; IoU=.50; not COCO mAP; public subset only"}
