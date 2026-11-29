#!/usr/bin/env python3
"""Compare original and compatibility ONNX outputs on deterministic inputs."""

from __future__ import annotations

import argparse
import gc
from pathlib import Path

import numpy as np
import onnxruntime as ort


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("original", type=Path)
    parser.add_argument("compatible", type=Path)
    args = parser.parse_args()

    rng = np.random.default_rng(20260804)
    tensor = rng.normal(size=(1, 3, 640, 640)).astype(np.float32)
    outputs = []
    for path in (args.original, args.compatible):
        options = ort.SessionOptions()
        options.enable_cpu_mem_arena = False
        session = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        result = session.run(None, {session.get_inputs()[0].name: tensor})[0]
        outputs.append(result)
        print(
            path, result.shape, result.dtype, bool(np.isfinite(result).all()), flush=True
        )
        del session
        gc.collect()
    delta = np.abs(outputs[0] - outputs[1])
    print("max_abs_diff:", float(delta.max()))
    print("mean_abs_diff:", float(delta.mean()))
    if not np.allclose(outputs[0], outputs[1], rtol=1e-4, atol=1e-5):
        raise RuntimeError("compatible ONNX output differs from original")


if __name__ == "__main__":
    main()
