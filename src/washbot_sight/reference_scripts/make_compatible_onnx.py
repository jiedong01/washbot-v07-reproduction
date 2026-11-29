#!/usr/bin/env python3
"""Expand unsupported normalization ops and convert SegFormer to opset 11/IR 7."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import helper, numpy_helper, shape_inference


def attribute(node, name: str, default):
    for item in node.attribute:
        if item.name == name:
            return helper.get_attribute_value(item)
    return default


def tensor_ranks(model: onnx.ModelProto) -> dict[str, int]:
    inferred = shape_inference.infer_shapes(model)
    ranks: dict[str, int] = {}
    values = list(inferred.graph.input) + list(inferred.graph.output) + list(
        inferred.graph.value_info
    )
    for value in values:
        ranks[value.name] = len(value.type.tensor_type.shape.dim)
    for initializer in inferred.graph.initializer:
        ranks[initializer.name] = len(initializer.dims)
    return ranks


def expand_layer_normalization(model: onnx.ModelProto) -> int:
    ranks = tensor_ranks(model)
    replacement_nodes = []
    added_initializers = []
    replaced = 0

    for node_index, node in enumerate(model.graph.node):
        if node.op_type != "LayerNormalization" or node.domain not in ("", "ai.onnx"):
            replacement_nodes.append(node)
            continue
        if len(node.output) != 1 or len(node.input) not in (2, 3):
            raise ValueError(
                f"Unsupported LayerNormalization signature at {node.name or node_index}"
            )

        rank = ranks.get(node.input[0])
        if rank is None:
            raise ValueError(f"Missing inferred rank for {node.input[0]}")
        axis = int(attribute(node, "axis", -1))
        if axis < 0:
            axis += rank
        if not 0 <= axis < rank:
            raise ValueError(f"Invalid LayerNormalization axis {axis} for rank {rank}")

        epsilon = float(attribute(node, "epsilon", 1e-5))
        prefix = node.name or f"layer_norm_{node_index}"
        mean = f"{prefix}__mean"
        centered = f"{prefix}__centered"
        squared = f"{prefix}__squared"
        variance = f"{prefix}__variance"
        variance_eps = f"{prefix}__variance_eps"
        stddev = f"{prefix}__stddev"
        normalized = f"{prefix}__normalized"
        scaled = f"{prefix}__scaled"
        epsilon_name = f"{prefix}__epsilon"
        axes = list(range(axis, rank))

        added_initializers.append(
            numpy_helper.from_array(np.asarray(epsilon, dtype=np.float32), epsilon_name)
        )
        replacement_nodes.extend(
            [
                helper.make_node("ReduceMean", [node.input[0]], [mean], axes=axes, keepdims=1, name=f"{prefix}__mean_node"),
                helper.make_node("Sub", [node.input[0], mean], [centered], name=f"{prefix}__sub_node"),
                helper.make_node("Mul", [centered, centered], [squared], name=f"{prefix}__square_node"),
                helper.make_node("ReduceMean", [squared], [variance], axes=axes, keepdims=1, name=f"{prefix}__variance_node"),
                helper.make_node("Add", [variance, epsilon_name], [variance_eps], name=f"{prefix}__epsilon_node"),
                helper.make_node("Sqrt", [variance_eps], [stddev], name=f"{prefix}__sqrt_node"),
                helper.make_node("Div", [centered, stddev], [normalized], name=f"{prefix}__divide_node"),
                helper.make_node("Mul", [normalized, node.input[1]], [scaled], name=f"{prefix}__scale_node"),
            ]
        )
        if len(node.input) == 3 and node.input[2]:
            replacement_nodes.append(
                helper.make_node("Add", [scaled, node.input[2]], list(node.output), name=f"{prefix}__bias_node")
            )
        else:
            replacement_nodes.append(
                helper.make_node("Identity", [scaled], list(node.output), name=f"{prefix}__output_node")
            )
        replaced += 1

    del model.graph.node[:]
    model.graph.node.extend(replacement_nodes)
    model.graph.initializer.extend(added_initializers)
    return replaced


def expand_softmax(model: onnx.ModelProto) -> int:
    """Replace Softmax with a stable equivalent that the Bayes-E mapper can fuse."""
    ranks = tensor_ranks(model)
    replacement_nodes = []
    replaced = 0

    for node_index, node in enumerate(model.graph.node):
        if node.op_type != "Softmax" or node.domain not in ("", "ai.onnx"):
            replacement_nodes.append(node)
            continue
        if len(node.input) != 1 or len(node.output) != 1:
            raise ValueError(f"Unsupported Softmax signature at {node.name or node_index}")

        rank = ranks.get(node.input[0])
        if rank is None:
            raise ValueError(f"Missing inferred rank for {node.input[0]}")
        axis = int(attribute(node, "axis", -1))
        if axis < 0:
            axis += rank
        if not 0 <= axis < rank:
            raise ValueError(f"Invalid Softmax axis {axis} for rank {rank}")

        prefix = node.name or f"softmax_{node_index}"
        maximum = f"{prefix}__maximum"
        shifted = f"{prefix}__shifted"
        exponent = f"{prefix}__exponent"
        denominator = f"{prefix}__denominator"
        replacement_nodes.extend(
            [
                helper.make_node(
                    "ReduceMax",
                    [node.input[0]],
                    [maximum],
                    axes=[axis],
                    keepdims=1,
                    name=f"{prefix}__maximum_node",
                ),
                helper.make_node(
                    "Sub",
                    [node.input[0], maximum],
                    [shifted],
                    name=f"{prefix}__shift_node",
                ),
                helper.make_node(
                    "Exp", [shifted], [exponent], name=f"{prefix}__exponent_node"
                ),
                helper.make_node(
                    "ReduceSum",
                    [exponent],
                    [denominator],
                    axes=[axis],
                    keepdims=1,
                    name=f"{prefix}__sum_node",
                ),
                helper.make_node(
                    "Div",
                    [exponent, denominator],
                    list(node.output),
                    name=f"{prefix}__divide_node",
                ),
            ]
        )
        replaced += 1

    del model.graph.node[:]
    model.graph.node.extend(replacement_nodes)
    return replaced


def adapt_opset11_nodes(model: onnx.ModelProto) -> tuple[int, int]:
    """Apply schema-only adaptations that preserve the model's numeric behavior."""
    removed = 0
    resized = 0
    for node in model.graph.node:
        if node.op_type == "Reshape":
            for item in list(node.attribute):
                if item.name != "allowzero":
                    continue
                if helper.get_attribute_value(item) != 0:
                    raise ValueError(
                        "Reshape allowzero=1 cannot be represented in opset 11"
                    )
                node.attribute.remove(item)
                removed += 1
        elif node.op_type == "Resize":
            if len(node.input) != 4 or node.input[1] or node.input[2]:
                raise ValueError(
                    f"Unexpected Resize signature at {node.name}: {list(node.input)}"
                )
            node.input[1] = "__opset11_empty_roi"
            node.input[2] = "__opset11_empty_scales"
            resized += 1

    if resized:
        model.graph.initializer.extend(
            [
                numpy_helper.from_array(
                    np.empty((0,), dtype=np.float32), "__opset11_empty_roi"
                ),
                numpy_helper.from_array(
                    np.empty((0,), dtype=np.float32), "__opset11_empty_scales"
                ),
            ]
        )
    return removed, resized


def set_default_domain_opset(model: onnx.ModelProto, version: int) -> None:
    for item in model.opset_import:
        if item.domain in ("", "ai.onnx"):
            item.version = version
            return
    raise ValueError("Model has no default ai.onnx opset import")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    model = onnx.load(args.input)
    onnx.checker.check_model(model)
    replaced = expand_layer_normalization(model)
    print(f"expanded LayerNormalization nodes: {replaced}")
    expanded_softmax = expand_softmax(model)
    print(f"expanded Softmax nodes: {expanded_softmax}")

    removed, resized = adapt_opset11_nodes(model)
    print(f"removed Reshape allowzero=0 attributes: {removed}")
    print(f"adapted Resize nodes for opset 11: {resized}")
    set_default_domain_opset(model, 11)
    model.ir_version = 7
    model = shape_inference.infer_shapes(model)
    onnx.checker.check_model(model)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, args.output)
    print(f"saved: {args.output}")
    print(f"ir_version: {model.ir_version}")
    print("opset:", [(item.domain, item.version) for item in model.opset_import])


if __name__ == "__main__":
    main()
