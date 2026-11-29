"""Image geometry and NV12 packing; independent of ROS and training frameworks."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Letterbox:
    original_height: int
    original_width: int
    resized_height: int
    resized_width: int
    top: int
    left: int

    def restore(self, boxes):
        boxes = np.asarray(boxes, dtype=np.float32).copy()
        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - self.left) * (
            self.original_width / self.resized_width)
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - self.top) * (
            self.original_height / self.resized_height)
        boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, self.original_width)
        boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, self.original_height)
        return boxes


def letterbox_bgr(image, size):
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8:
        raise ValueError("image must be an OpenCV uint8 BGR numpy array")
    if image.ndim != 3 or image.shape[2] != 3 or min(image.shape[:2]) == 0:
        raise ValueError("image must have nonempty shape (height, width, 3)")
    if isinstance(size, bool) or not isinstance(size, (int, np.integer)) or size <= 0 or size % 32:
        raise ValueError("input_size must be a positive multiple of 32")
    height, width = image.shape[:2]
    ratio = min(size / height, size / width)
    new_w, new_h = max(1, round(width * ratio)), max(1, round(height * ratio))
    resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    left = (size - new_w) // 2
    top = (size - new_h) // 2
    padded = cv2.copyMakeBorder(
        resized, top, size - new_h - top, left, size - new_w - left,
        cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return padded, Letterbox(height, width, new_h, new_w, top, left)


def bgr_to_nv12(image, full_range=False):
    height, width = image.shape[:2]
    if height % 2 or width % 2:
        raise ValueError("NV12 requires even image dimensions")
    planar = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    area = height * width
    packed = np.empty_like(planar)
    packed[:area] = planar[:area]
    packed[area:] = planar[area:].reshape(2, -1).T.reshape(-1)
    if full_range:
        # OpenCV I420 is BT.601 video range. X5's `regular` input instead
        # expects full-range YCbCr; expand only for that compiled contract.
        packed[:area] = _FULL_Y[packed[:area]]
        packed[area:] = _FULL_UV[packed[area:]]
    return packed


_FULL_Y = np.clip(np.rint((np.arange(256, dtype=np.float32)-16)*255/219), 0, 255).astype(np.uint8)
_FULL_UV = np.clip(np.rint((np.arange(256, dtype=np.float32)-128)*255/224+128), 0, 255).astype(np.uint8)
