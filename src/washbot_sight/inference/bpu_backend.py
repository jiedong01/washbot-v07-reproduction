"""RDK X5 BPU backend using the board-provided hobot_dnn runtime."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from .base_backend import InferenceBackend


def _property_text(properties: Any, name: str) -> str:
    value = getattr(properties, name, "unknown")
    return str(value)


class BpuBackend(InferenceBackend):
    def __init__(self, model_path: Path, cfg: dict[str, Any]) -> None:
        super().__init__(cfg)
        if not model_path.is_file():
            raise FileNotFoundError(
                f"BPU model not found: {model_path}. Run tools/bpu_convert/convert_model.sh first."
            )

        try:
            from hobot_dnn import pyeasy_dnn as dnn
        except ImportError as exc:
            raise RuntimeError(
                "RDK X5 BPU runtime hobot_dnn.pyeasy_dnn is unavailable"
            ) from exc

        models = dnn.load(str(model_path))
        if len(models) != 1:
            raise RuntimeError(f"Expected one BPU model, found {len(models)}")
        self.model = models[0]
        if len(self.model.inputs) != 1 or len(self.model.outputs) != 1:
            raise RuntimeError(
                f"Expected one input/output, got {len(self.model.inputs)}/{len(self.model.outputs)}"
            )

        self.input_tensor = self.model.inputs[0]
        self.output_tensor = self.model.outputs[0]
        self.input_properties = self.input_tensor.properties
        self.output_properties = self.output_tensor.properties
        self.input_shape = tuple(int(v) for v in self.input_properties.shape)
        self.output_shape = tuple(int(v) for v in self.output_properties.shape)
        self.input_layout = _property_text(self.input_properties, "layout").upper()
        self.output_layout = _property_text(self.output_properties, "layout").upper()

        expected_input = (
            (1, self.height, self.width, 3)
            if self.input_layout == "NHWC"
            else (1, 3, self.height, self.width)
        )
        if self.input_shape != expected_input:
            raise ValueError(
                f"BPU input shape/layout mismatch: {self.input_shape} {self.input_layout}, "
                f"expected {expected_input}"
            )

        print("[INFO] Inference backend: RDK X5 BPU")
        print(f"[INFO] BPU runtime: {dnn.__file__}")
        print(f"[INFO] BPU model: {model_path}")
        print(f"[INFO] BPU graph: {self.model.name}")
        print(
            f"[INFO] Input shape: {self.input_shape} layout={self.input_layout} "
            f"dtype={_property_text(self.input_properties, 'dtype')} "
            f"type={_property_text(self.input_properties, 'tensor_type')}"
        )
        print(
            f"[INFO] Output shape: {self.output_shape} layout={self.output_layout} "
            f"dtype={_property_text(self.output_properties, 'dtype')} "
            f"type={_property_text(self.output_properties, 'tensor_type')}"
        )

    @property
    def name(self) -> str:
        return "BPU"

    def _prepare_rgb(self, bgr: np.ndarray) -> np.ndarray:
        image = cv2.resize(
            bgr, (self.width, self.height), interpolation=cv2.INTER_LINEAR
        )
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        if self.input_layout == "NCHW":
            rgb = np.transpose(rgb, (2, 0, 1))
        return np.ascontiguousarray(rgb[None], dtype=np.uint8)

    def _dequantize_output(self, output: np.ndarray) -> np.ndarray:
        if not np.issubdtype(output.dtype, np.integer):
            return output

        scales = np.asarray(
            getattr(self.output_properties, "scale_data", []), dtype=np.float32
        )
        if scales.size == 0:
            raise RuntimeError(
                f"Integer BPU output {output.dtype} has no quantization scale"
            )
        if scales.size == 1:
            return output.astype(np.float32) * scales.item()

        class_axis = 3 if self.output_layout == "NHWC" else 1
        scale_shape = [1] * output.ndim
        scale_shape[class_axis] = scales.size
        return output.astype(np.float32) * scales.reshape(scale_shape)

    def infer(self, bgr: np.ndarray) -> np.ndarray:
        tensor = self._prepare_rgb(bgr)
        started = time.perf_counter()
        outputs = self.model.forward(tensor)
        self.last_inference_seconds = time.perf_counter() - started
        if len(outputs) != 1:
            raise RuntimeError(f"BPU returned {len(outputs)} outputs, expected one")
        logits = np.array(outputs[0].buffer, copy=True)
        logits = self._dequantize_output(logits)
        return self._logits_to_mask(logits, self.output_layout)
