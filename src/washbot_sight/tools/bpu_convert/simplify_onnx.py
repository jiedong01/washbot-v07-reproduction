#!/usr/bin/env python3
"""Optionally simplify a static ONNX model while preserving its contract."""

from __future__ import annotations

import argparse
from pathlib import Path

import onnx
from onnxsim import simplify


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    model = onnx.load(args.input)
    simplified, ok = simplify(model, overwrite_input_shapes={"pixel_values": [1, 3, 640, 640]})
    if not ok:
        raise RuntimeError("onnxsim validation failed")
    simplified.ir_version = min(simplified.ir_version, 7)
    onnx.checker.check_model(simplified)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(simplified, args.output)
    print(f"saved: {args.output}")


if __name__ == "__main__":
    main()
