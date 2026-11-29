#!/usr/bin/env python3
"""Create training-only calibration tensors and a bayes-e INT8 compiler YAML.

Run on host. Mount --workspace as /work in the pinned OpenExplorer Docker.
Calibration uses the exact runtime letterbox geometry, RGB float32 NCHW
in the 0..255 range. The compiler applies the declared /255 normalization.
"""
import argparse
import hashlib
import json
import random
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from washbot_vehicle_detector.preprocessing import letterbox_bgr


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--onnx", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--size", type=int, required=True)
    parser.add_argument("--count", type=int, default=96)
    parser.add_argument("--site-count", type=int, default=0)
    parser.add_argument("--calibration-type", choices=("default","max","kl"), default="default")
    parser.add_argument("--int16-activations", action="store_true")
    args = parser.parse_args()
    workspace = args.workspace.resolve()
    output = args.output.resolve()
    onnx = args.onnx.resolve()
    calibration = workspace / ("experiments/calibration_%d_n%d_site%d" % (args.size, args.count, args.site_count))
    calibration.mkdir(parents=True, exist_ok=True)
    records = json.loads((args.data / "manifest.json").read_text())["samples"]
    rng = random.Random(20261030)
    selected = []
    for positive in (True, False):
        candidates = [r for r in records if r["split"] == "train" and r["positive"] == positive]
        rng.shuffle(candidates)
        selected.extend(candidates[:args.count // 2])
    if len(selected) != args.count:
        raise ValueError("Insufficient training-only calibration data")
    for row in selected:
        row["calibration_image"] = row["id"] + ".jpg"
    if args.site_count:
        site_manifest = json.loads((args.data / "site_training_manifest.json").read_text())
        site_rows = site_manifest["samples"][:]
        rng.shuffle(site_rows)
        if len(site_rows) < args.site_count:
            raise ValueError("Insufficient training-only site derivatives")
        for site in site_rows[:args.site_count]:
            selected.append({**site, "id": Path(site["file"]).stem, "calibration_image": site["file"],
                             "source_split": "site_train", "positive": True})
    for row in selected:
        image = cv2.imread(str(args.data / "images/train" / row["calibration_image"]))
        padded, _ = letterbox_bgr(image, args.size)
        tensor = np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32)
        target = calibration / (row["id"] + ".rgbchw")
        data = tensor.tobytes()
        if not target.exists() or hashlib.sha256(target.read_bytes()).digest() != hashlib.sha256(data).digest():
            temporary = target.with_suffix(".writing")
            temporary.write_bytes(data)
            temporary.replace(target)
        row["calibration_tensor_sha256"] = hashlib.sha256(target.read_bytes()).hexdigest()
    expected = {row["id"]+".rgbchw" for row in selected}
    if {p.name for p in calibration.iterdir()} != expected:
        raise ValueError("Calibration directory has unexpected files; choose a fresh workspace")
    output.mkdir(parents=True, exist_ok=True)
    config = {
        "model_parameters": {
            "onnx_model": "/work/" + str(onnx.relative_to(workspace)),
            "march": "bayes-e", "layer_out_dump": False,
            "working_dir": "/work/" + str(output.relative_to(workspace)) + "/output",
            "output_model_file_prefix": onnx.stem,
        },
        "input_parameters": {
            "input_type_rt": "nv12", "input_type_train": "rgb",
            "input_space_and_range": "bt601_video",
            "input_layout_train": "NCHW", "norm_type": "data_scale",
            "scale_value": 1.0 / 255.0,
        },
        "calibration_parameters": {
            "cal_data_dir": "/work/" + str(calibration.relative_to(workspace)),
            "cal_data_type": "float32", "calibration_type": args.calibration_type,
        },
        "compiler_parameters": {
            "compile_mode": "latency", "debug": False,
            "optimize_level": "O3", "jobs": 6,
        },
    }
    if args.calibration_type == "max":
        config["calibration_parameters"]["max_percentile"] = 1.0
    if args.int16_activations:
        config["calibration_parameters"]["optimization"] = "set_all_nodes_int16"
    (output / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    (output / "calibration_manifest.json").write_text(json.dumps({
        "count": len(selected), "size": args.size, "seed": 20261030,
        "layout": "NCHW float32 RGB 0..255, letterbox114; compiler scale=1/255",
        "training_only": True, "samples": selected}, indent=2) + "\n")
    print(str(output / "config.yaml"), flush=True)


if __name__ == "__main__":
    main()
