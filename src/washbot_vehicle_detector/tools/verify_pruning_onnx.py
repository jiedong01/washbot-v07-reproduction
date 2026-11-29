#!/usr/bin/env python3
"""Compare actual Conv initializer dimensions in baseline/pruned ONNX files.

Runs on the development host with ONNX installed. No training framework or
mask statistics are used; changed physical tensors must really be smaller.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import onnx


def dimensions(path):
    model = onnx.load(str(path))
    onnx.checker.check_model(model)
    initializers = {tensor.name: tensor for tensor in model.graph.initializer}
    return {node.name: list(initializers[node.input[1]].dims)
            for node in model.graph.node if node.op_type == 'Conv'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--baseline-onnx', type=Path, required=True)
    parser.add_argument('--pruned-onnx', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    before, after = dimensions(args.baseline_onnx), dimensions(args.pruned_onnx)
    if not before or before.keys() != after.keys():
        raise ValueError('Expected matching convolution graph topology')
    changed = []
    for name, shape in before.items():
        new = after[name]
        if len(shape) != 4 or len(new) != 4 or new[2:] != shape[2:] or any(a > b for a, b in zip(new, shape)):
            raise ValueError('Unexpected kernel/topology change: ' + name)
        if new != shape:
            changed.append({'node': name, 'before': shape, 'after': new})
    if not changed:
        raise ValueError('No physical channel reduction found')
    result = {'status': 'PASS', 'convolutions': len(before), 'changed_convolutions': changed,
        'conv_weight_elements_before': sum(math.prod(shape) for shape in before.values()),
        'conv_weight_elements_after': sum(math.prod(shape) for shape in after.values()),
        'baseline_onnx_sha256': hashlib.sha256(args.baseline_onnx.read_bytes()).hexdigest(),
        'pruned_onnx_sha256': hashlib.sha256(args.pruned_onnx.read_bytes()).hexdigest(),
        'note': 'Physical Conv weights only; excludes BN/bias, so these are not full network parameter counts'}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
