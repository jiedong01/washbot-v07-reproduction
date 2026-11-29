#!/usr/bin/env python3
"""Run actual FP32 ONNX vehicle detection on labeled images on the x86 host."""
import argparse
import json
import platform
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from washbot_vehicle_detector.preprocessing import letterbox_bgr, bgr_to_nv12
from washbot_vehicle_detector.postprocessing import decode_heads
from evaluation import evaluate_records


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--split", default="test")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--site", type=Path)
    parser.add_argument("--nv12-roundtrip", action="store_true")
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    options = ort.SessionOptions()
    options.intra_op_num_threads = args.threads
    session = ort.InferenceSession(str(args.model), options, providers=["CPUExecutionProvider"])
    size = session.get_inputs()[0].shape[2]
    channels = session.get_outputs()[0].shape[-1]
    nc = channels // 3 - 5

    def detect(image):
        padded, geometry = letterbox_bgr(image, size)
        if args.nv12_roundtrip:
            packed = bgr_to_nv12(padded).reshape(size*3//2,size)
            padded = cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_NV12)
        tensor = np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1), dtype=np.float32)[None] / 255.0
        start = time.perf_counter()
        heads = session.run(None, {session.get_inputs()[0].name: tensor})
        elapsed = (time.perf_counter()-start)*1000
        result = decode_heads(heads,size,geometry,args.confidence,0.45,num_classes=nc,
            vehicle_classes=(0,) if nc==1 else (2,5,7))
        return result, elapsed

    rows = []
    for path in sorted((args.data/"images"/args.split).glob("*.jpg")):
        image = cv2.imread(str(path))
        height,width = image.shape[:2]
        boxes=[]
        for line in (args.data/"labels"/args.split/(path.stem+".txt")).read_text().splitlines():
            _,x,y,w,h=map(float,line.split())
            boxes.append([(x-w/2)*width,(y-h/2)*height,(x+w/2)*width,(y+h/2)*height])
        result,elapsed=detect(image)
        rows.append({"image":path.name,"ground_truth":boxes,"result":result,"inference_ms":elapsed})
    site=[]
    if args.site:
        for path in sorted(args.site.glob("*.png")):
            result,elapsed=detect(cv2.imread(str(path)))
            site.append({"image":path.name,"result":result,"inference_ms":elapsed})
    report={"platform":"x86 ONNX Runtime CPU "+platform.machine(),"threads":args.threads,
        "model":str(args.model),"input_size":size,"confidence":args.confidence,
        "nv12_roundtrip":args.nv12_roundtrip,"metrics":evaluate_records(rows),
        "records":rows,"site":site,
        "timing_note":"Per-image forward timings during accuracy evaluation; use dedicated benchmark for resource comparisons."}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report["metrics"],indent=2),flush=True)


if __name__=="__main__":
    main()
