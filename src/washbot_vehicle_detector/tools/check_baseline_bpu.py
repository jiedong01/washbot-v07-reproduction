#!/usr/bin/env python3
"""Hardware-only smoke test of the original 80-class baseline on X5.

This intentionally filters COCO classes only for the baseline comparison;
the delivered VehicleDetector requires a real one-class model.
"""
import argparse
import json
import resource
import time
from pathlib import Path

import cv2
import numpy as np
from hobot_dnn import pyeasy_dnn as dnn
from washbot_vehicle_detector.preprocessing import letterbox_bgr, bgr_to_nv12
from washbot_vehicle_detector.postprocessing import decode_heads


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--images", nargs="+", required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    start = time.perf_counter()
    model = dnn.load(args.model)[0]
    print("LOAD " + json.dumps({"ms": (time.perf_counter() - start) * 1000,
          "input": str(model.inputs[0].properties),
          "outputs": [str(x.properties) for x in model.outputs]}), flush=True)
    shape = model.inputs[0].properties.shape
    size = shape[2]
    for path in args.images:
        image = cv2.imread(path)
        if image is None:
            raise ValueError("Cannot read " + path)
        start = time.perf_counter()
        padded, geometry = letterbox_bgr(image, size)
        nv12 = bgr_to_nv12(padded)
        t1 = time.perf_counter()
        outputs = model.forward(nv12)
        t2 = time.perf_counter()
        heads = [np.asarray(o.buffer) for o in outputs]
        # Compiled heads are float logits, in stride ascending order.
        heads.sort(key=lambda h: -h.shape[1])
        result = decode_heads(heads, size, geometry, 0.35, 0.45,
                              num_classes=80, vehicle_classes=(2, 5, 7))
        t3 = time.perf_counter()
        print("RESULT " + json.dumps({"image": str(Path(path).name), "result": result,
          "preprocess_ms": (t1 - start) * 1000, "bpu_ms": (t2 - t1) * 1000,
          "postprocess_ms": (t3 - t2) * 1000, "total_ms": (t3 - start) * 1000,
          "maxrss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss}), flush=True)


if __name__ == "__main__":
    main()
