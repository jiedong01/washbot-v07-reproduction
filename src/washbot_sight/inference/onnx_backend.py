"""ONNX Runtime CPU reference backend."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import onnxruntime as ort

from .base_backend import InferenceBackend


class OnnxBackend(InferenceBackend):
    def __init__(self, model_path: Path, cfg: dict[str, Any]) -> None:
        super().__init__(cfg)
        if not model_path.is_file():
            raise FileNotFoundError(f"ONNX model not found: {model_path}")

        normalize = cfg["normalize"]
        self.mean = np.asarray(normalize["mean"], dtype=np.float32)
        self.std = np.asarray(normalize["std"], dtype=np.float32)
        options = ort.SessionOptions()
        # SegFormer-B2 otherwise grows the ORT arena until the 2.5 GiB X5 is OOM-killed.
        options.enable_cpu_mem_arena = False
        options.enable_mem_pattern = False
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        options.intra_op_num_threads = 4
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(model_path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.input = self.session.get_inputs()[0]
        self.output = self.session.get_outputs()[0]

        print("[INFO] Inference backend: ONNX Runtime CPU")
        print(f"[INFO] ONNX model: {model_path}")
        print(f"[INFO] Input: {self.input.name} {self.input.shape} {self.input.type}")
        print(f"[INFO] Output: {self.output.name} {self.output.shape} {self.output.type}")

    @property
    def name(self) -> str:
        return "CPU"

    def infer(self, bgr: np.ndarray) -> np.ndarray:
        image = cv2.resize(
            bgr, (self.width, self.height), interpolation=cv2.INTER_LINEAR
        )
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        rgb = (rgb - self.mean) / self.std
        tensor = np.ascontiguousarray(np.transpose(rgb, (2, 0, 1))[None])

        started = time.perf_counter()
        output = self.session.run([self.output.name], {self.input.name: tensor})[0]
        self.last_inference_seconds = time.perf_counter() - started
        return self._logits_to_mask(output, "NCHW")
