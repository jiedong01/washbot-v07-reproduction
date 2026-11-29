"""Strict RDK OS 3.4.x BPU backend. No CPU fallback and no training dependency."""
from pathlib import Path

import numpy as np


class BpuInference:
    def __init__(self, model_path, input_size):
        path = Path(model_path)
        if not path.is_file():
            raise FileNotFoundError("BPU model not found: " + str(path))
        try:
            from hobot_dnn import pyeasy_dnn as dnn
        except ImportError:
            try:
                from hobot_dnn_rdkx5 import pyeasy_dnn as dnn
            except ImportError as error:
                raise RuntimeError(
                    "X5 pyeasy_dnn is unavailable. Use the BSP-provided Python3 "
                    "environment on RDK OS 3.4.x. This package does not install "
                    "or replace board runtime libraries.") from error
        models = dnn.load(str(path))
        if len(models) != 1:
            raise RuntimeError("Expected one BPU model in the BIN")
        self.model = models[0]
        self.runtime = "hobot_dnn.pyeasy_dnn / X5 BPU"
        if len(self.model.inputs) != 1:
            raise RuntimeError("Expected exactly one NV12 input")
        properties = self.model.inputs[0].properties
        if str(properties.tensor_type).upper() != "NV12" or str(properties.dtype) != "uint8":
            raise RuntimeError("Model must accept packed NV12 uint8")
        if str(properties.layout) != "NCHW" or tuple(properties.shape) != (1, 3, input_size, input_size):
            raise RuntimeError("Model input shape/layout disagrees with input_size")
        expected = {(1, input_size // stride, input_size // stride, 18) for stride in (8, 16, 32)}
        observed = {tuple(t.properties.shape) for t in self.model.outputs}
        if len(self.model.outputs) != 3 or observed != expected:
            raise RuntimeError("Model must have three actual single-class (18-channel) heads")
        for output in self.model.outputs:
            # OE 1.24.3's INT16 path labels these dequantized tensors NCHW
            # although their declared dimensions and contiguous strides are
            # [1,H,W,18]. The exported ONNX contract and SHA-checked artifact
            # determine the axes; never transpose based on this label alone.
            if str(output.properties.layout) not in ("NHWC", "NCHW") or str(output.properties.dtype) != "float32":
                raise RuntimeError("Expected float32 raw-logit outputs with [1,H,W,18] dimensions")

    def run(self, nv12):
        outputs = self.model.forward(nv12)
        if len(outputs) != 3:
            raise RuntimeError("BPU returned an unexpected output count")
        heads = [np.asarray(tensor.buffer) for tensor in outputs]
        if any(head.dtype != np.float32 for head in heads):
            raise RuntimeError("BPU output dtype disagrees with compiled model contract")
        if any(not head.flags.c_contiguous for head in heads):
            raise RuntimeError("BPU output strides disagree with the contiguous raw-head contract")
        heads.sort(key=lambda h: -h.shape[1])
        return heads
