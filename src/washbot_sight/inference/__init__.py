"""Inference backend factory for washbot_sight."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any

from .base_backend import InferenceBackend


def bpu_runtime_available() -> bool:
    return importlib.util.find_spec("hobot_dnn.pyeasy_dnn") is not None


def create_backend(name: str, cfg: dict[str, Any], package_dir: Path) -> InferenceBackend:
    if name == "cpu":
        from .onnx_backend import OnnxBackend

        model_path = (package_dir / cfg["onnx"]).resolve()
        return OnnxBackend(model_path, cfg)

    if name == "bpu":
        from .bpu_backend import BpuBackend

        model_path = (package_dir / cfg["bpu"]).resolve()
        return BpuBackend(model_path, cfg)

    raise ValueError(f"Unsupported inference backend: {name}")


__all__ = ["InferenceBackend", "bpu_runtime_available", "create_backend"]
