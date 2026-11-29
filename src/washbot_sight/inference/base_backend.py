"""Shared interface and segmentation logits → mask handling (SegFormer / CNN)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

import cv2
import numpy as np


class InferenceBackend(ABC):
    def __init__(self, cfg: dict[str, Any]) -> None:
        self.width, self.height = (int(v) for v in cfg["input_size"])
        self.num_classes = len(cfg["labels"])
        self.last_inference_seconds = 0.0

    @property
    @abstractmethod
    def name(self) -> str:
        raise NotImplementedError

    @abstractmethod
    def infer(self, bgr: np.ndarray) -> np.ndarray:
        """Return a uint8 HxW class mask for one BGR image."""
        raise NotImplementedError

    def _logits_to_mask(self, output: np.ndarray, layout: str | None = None) -> np.ndarray:
        logits = np.asarray(output)
        if logits.ndim == 4:
            if logits.shape[0] != 1:
                raise ValueError(f"Expected batch 1 output, got {logits.shape}")
            logits = logits[0]

        normalized_layout = (layout or "").upper()
        if logits.ndim != 3:
            raise ValueError(f"Expected 3D logits after batch removal, got {logits.shape}")

        if normalized_layout == "NHWC" or (
            not normalized_layout and logits.shape[-1] == self.num_classes
        ):
            class_axis = 2
        elif normalized_layout == "NCHW" or logits.shape[0] == self.num_classes:
            class_axis = 0
        else:
            raise ValueError(
                f"Cannot identify class axis for output {logits.shape}, layout={layout!r}"
            )

        if logits.shape[class_axis] != self.num_classes:
            raise ValueError(
                f"Logits class dim {logits.shape[class_axis]} != num_classes {self.num_classes}"
            )

        mask = np.argmax(logits, axis=class_axis).astype(np.uint8)
        # Full-res SegFormer logits already match input; low-res CNN logits get nearest upsample.
        if mask.shape != (self.height, self.width):
            mask = cv2.resize(
                mask,
                (self.width, self.height),
                interpolation=cv2.INTER_NEAREST,
            )
        return mask
