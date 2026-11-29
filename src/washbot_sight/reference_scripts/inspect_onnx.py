#!/usr/bin/env python3
"""Print the ONNX contract and operator inventory used by the X5 conversion."""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path

import onnx


def dimensions(value_info) -> list[int | str]:
    result: list[int | str] = []
    for dim in value_info.type.tensor_type.shape.dim:
        result.append(dim.dim_value if dim.dim_value else dim.dim_param)
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    args = parser.parse_args()

    model = onnx.load(args.model)
    onnx.checker.check_model(model)
    print(f"model: {args.model.resolve()}")
    print(f"ir_version: {model.ir_version}")
    print("opset:", [(item.domain, item.version) for item in model.opset_import])
    for value in model.graph.input:
        print("input:", value.name, dimensions(value), value.type.tensor_type.elem_type)
    for value in model.graph.output:
        print("output:", value.name, dimensions(value), value.type.tensor_type.elem_type)
    print(f"nodes: {len(model.graph.node)}")
    counts = Counter((node.domain or "ai.onnx", node.op_type) for node in model.graph.node)
    for (domain, op_type), count in sorted(counts.items()):
        print(f"operator: {domain}::{op_type} {count}")


if __name__ == "__main__":
    main()
