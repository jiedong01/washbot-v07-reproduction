"""Public Python API: construct once, call detect(BGR uint8 image) on demand."""
import hashlib
import json
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from .inference import BpuInference
from .postprocessing import decode_heads
from .preprocessing import bgr_to_nv12, letterbox_bgr


def default_model_directory():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("washbot_vehicle_detector"))
        return share / "models"
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[1] / "models"


class VehicleDetector:
    """A single loaded BPU model, serialized across concurrent callers.

    detect() returns only {present: bool, detections: list}. Runtime errors
    raise exceptions, and never become a successful negative detection.
    Timings for the most recent successful call are in last_timings_ms.
    """
    def __init__(self, confidence_threshold=0.40, nms_threshold=0.45,
                 input_size=None, model_path=None):
        for name, value in (("confidence_threshold", confidence_threshold), ("nms_threshold", nms_threshold)):
            if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or not 0 < value < 1:
                raise ValueError(name + " must be a finite number strictly between 0 and 1")
        directory = default_model_directory() if model_path is None else Path(model_path).expanduser().resolve().parent
        metadata_path = directory / "model_info.json"
        self.model_info = json.loads(metadata_path.read_text())
        filename = self.model_info.get("model_file", "vehicle_pruned_int8.bin")
        if not isinstance(filename, str) or Path(filename).name != filename:
            raise ValueError("model_file must be a filename inside the models directory")
        path = directory / filename if model_path is None else Path(model_path).expanduser().resolve()
        if self.model_info["num_classes"] != 1 or self.model_info["class_names"] != ["vehicle"]:
            raise ValueError("Metadata must describe one actual vehicle class")
        if list(self.model_info["strides"]) != [8, 16, 32]:
            raise ValueError("Metadata must describe stride-8/16/32 detection heads")
        anchors = np.asarray(self.model_info["anchors"], dtype=np.float32)
        if anchors.shape != (3, 3, 2) or not np.isfinite(anchors).all() or not (anchors > 0).all():
            raise ValueError("Metadata anchors must have finite positive shape (3, 3, 2)")
        size = self.model_info["input_size"] if input_size is None else input_size
        if isinstance(size, bool) or not isinstance(size, int) or size <= 0 or size % 32:
            raise ValueError("input_size must be a positive integer multiple of 32")
        if size != self.model_info["input_size"]:
            raise ValueError("input_size must match the compiled BIN; use a separately compiled model for another size")
        actual_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        if actual_hash != self.model_info["sha256"]:
            raise ValueError("BPU model SHA256 does not match model_info.json")
        self.confidence_threshold = float(confidence_threshold)
        self.nms_threshold = float(nms_threshold)
        space = self.model_info.get("input_contract", {}).get("space_and_range", "regular")
        if space not in ("regular", "bt601_video"):
            raise ValueError("Unsupported NV12 input range in model_info.json")
        self._full_range = space == "regular"
        self.input_size = size
        self.model_path = str(path)
        self._lock = threading.Lock()
        self.last_timings_ms = {}
        # Avoid an OpenCV worker pool competing with other ROS nodes.
        # This setting is process-wide, so document it for embedded callers.
        cv2.setNumThreads(1)
        self._backend = BpuInference(path, size)

    @property
    def runtime(self):
        return self._backend.runtime

    def detect(self, image):
        with self._lock:
            start = time.perf_counter()
            padded, geometry = letterbox_bgr(image, self.input_size)
            nv12 = bgr_to_nv12(padded, full_range=self._full_range)
            preprocessed = time.perf_counter()
            heads = self._backend.run(nv12)
            inferred = time.perf_counter()
            result = decode_heads(
                heads, self.input_size, geometry, self.confidence_threshold,
                self.nms_threshold, anchors=self.model_info["anchors"],
                strides=self.model_info["strides"])
            completed = time.perf_counter()
            self.last_timings_ms = {
                "preprocess": (preprocessed - start) * 1000,
                "bpu_runtime_call": (inferred - preprocessed) * 1000,
                "postprocess": (completed - inferred) * 1000,
                "end_to_end": (completed - start) * 1000,
            }
            return result
