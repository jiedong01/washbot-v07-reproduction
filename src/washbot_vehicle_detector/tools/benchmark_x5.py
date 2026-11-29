#!/usr/bin/env python3
"""Real board acceptance: labeled images, latency/CPU/RSS and repeated BPU calls.

--original-baseline is explicitly the 80-class comparison model; the final
runtime API only accepts the actual 1-class compiled model and its metadata.
"""
import argparse
import json
import os
import platform
import resource
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import evaluate_records
from washbot_vehicle_detector.detector import VehicleDetector
from washbot_vehicle_detector.postprocessing import decode_heads
from washbot_vehicle_detector.preprocessing import letterbox_bgr, bgr_to_nv12


def rss_kib():
    return int(Path("/proc/self/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") // 1024


class OriginalBaseline:
    def __init__(self, path, confidence):
        from hobot_dnn import pyeasy_dnn as dnn
        self.model = dnn.load(path)[0]
        self.size = self.model.inputs[0].properties.shape[2]
        self.confidence = confidence
        self.last_timings_ms = {}
        self.runtime = "X5 BPU, original 80-class COCO baseline, vehicle class filter"

    def detect(self, image):
        start = time.perf_counter()
        padded, transform = letterbox_bgr(image, self.size)
        nv12 = bgr_to_nv12(padded, full_range=True)
        t1 = time.perf_counter()
        heads = [np.asarray(t.buffer) for t in self.model.forward(nv12)]
        heads.sort(key=lambda t: -t.shape[1])
        t2 = time.perf_counter()
        result = decode_heads(heads, self.size, transform, self.confidence, 0.45,
                              num_classes=80, vehicle_classes=(2, 5, 7))
        t3 = time.perf_counter()
        self.last_timings_ms = {"preprocess": (t1-start)*1000,
            "bpu_runtime_call": (t2-t1)*1000, "postprocess": (t3-t2)*1000,
            "end_to_end": (t3-start)*1000}
        return result


def summarize(values):
    array = np.asarray(values, dtype=np.float64)
    return {"mean": float(array.mean()), "p50": float(np.percentile(array, 50)),
            "p95": float(np.percentile(array, 95)), "min": float(array.min()),
            "max": float(array.max())}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--split", default="test")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--model")
    parser.add_argument("--original-baseline")
    parser.add_argument("--confidence", type=float, default=0.40)
    parser.add_argument("--repeat", type=int, default=1000)
    parser.add_argument("--site", type=Path)
    args = parser.parse_args()
    if args.repeat < 1:
        raise ValueError("repeat must be positive")
    if platform.machine() != "aarch64":
        raise RuntimeError("This acceptance benchmark must run on the actual ARM64 board")
    cv2.setNumThreads(1)
    initial_rss = rss_kib()
    start = time.perf_counter()
    detector = OriginalBaseline(args.original_baseline, args.confidence) if args.original_baseline else VehicleDetector(
        confidence_threshold=args.confidence, model_path=args.model)
    load_ms = (time.perf_counter()-start)*1000
    loaded_rss = rss_kib()
    records = []
    for path in sorted((args.data / "images" / args.split).glob("*.jpg")):
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError("Unreadable benchmark image: " + str(path))
        result = detector.detect(image)
        height, width = image.shape[:2]
        labels = []
        for line in (args.data / "labels" / args.split / (path.stem+".txt")).read_text().splitlines():
            _, x, y, w, h = map(float, line.split())
            labels.append([(x-w/2)*width, (y-h/2)*height, (x+w/2)*width, (y+h/2)*height])
        records.append({"image": path.name, "ground_truth": labels, "result": result,
                        "timings_ms": detector.last_timings_ms.copy()})
    if not records:
        raise ValueError("No benchmark samples")
    site = []
    site_sources = set()
    site_manifest = args.data / "site_training_manifest.json"
    if site_manifest.is_file():
        site_sources = {row["source"] for row in json.loads(site_manifest.read_text())["samples"]}
    if args.site:
        for path in sorted(args.site.glob("*.png")):
            image = cv2.imread(str(path))
            result = detector.detect(image)
            site.append({"image": path.name, "expected_present": True, "result": result,
                         "split": "training_source_diagnostic" if path.name in site_sources else "heldout_capture_functional",
                         "note": "Archived OAK-D photo, functional presence check; not independent vehicle identities"})
        # Brightness/crop derivatives are checks, never counted as extra test images.
        if site:
            image = cv2.imread(str(sorted(args.site.glob("*.png"))[-1]))
            variants = {"dark_0.4": (image.astype(np.float32)*0.4).astype(np.uint8),
                        "bright_1.4": np.clip(image.astype(np.float32)*1.4,0,255).astype(np.uint8),
                        "partial_right_half": image[:, image.shape[1]//2:]}
            for name, variant in variants.items():
                site.append({"image": name, "expected_present": True,
                             "result": detector.detect(variant), "note": "Derived functional check only"})
    image = cv2.imread(str(args.data / "images" / args.split / records[0]["image"]))
    for _ in range(30):
        detector.detect(image)
    timing_keys = list(detector.last_timings_ms)
    timings = np.zeros((args.repeat, len(timing_keys)), dtype=np.float64)
    before_repeat = rss_kib()
    try:
        before_tasks = Path("/sys/devices/system/bpu/bpu0/fc_time").read_text()
    except OSError as error:
        before_tasks = str(error)
    ratios = []
    stop = threading.Event()

    def monitor():
        while not stop.is_set():
            try:
                ratios.append(float(Path("/sys/devices/system/bpu/bpu0/ratio").read_text().strip()))
            except (OSError, ValueError):
                pass
            stop.wait(0.1)

    monitor_thread = threading.Thread(target=monitor, daemon=True)
    monitor_thread.start()
    rss_samples = [{"iteration": 0, "rss_kib": before_repeat}]
    wall_start, cpu_start = time.perf_counter(), time.process_time()
    try:
        for i in range(args.repeat):
            detector.detect(image)
            timings[i] = [detector.last_timings_ms[key] for key in timing_keys]
            if (i+1) % 100 == 0:
                rss_samples.append({"iteration": i+1, "rss_kib": rss_kib()})
    finally:
        stop.set()
        monitor_thread.join(1)
    wall, cpu = time.perf_counter()-wall_start, time.process_time()-cpu_start
    after_repeat = rss_kib()
    try:
        after_tasks = Path("/sys/devices/system/bpu/bpu0/fc_time").read_text()
    except OSError as error:
        after_tasks = str(error)
    result = {"platform": platform.uname()._asdict(), "runtime": detector.runtime,
              "threshold": args.confidence, "load_ms": load_ms,
              "metrics": evaluate_records(records), "records": records, "site_checks": site,
              "repeat_count": args.repeat, "repeat_wall_seconds": wall,
              "process_cpu_seconds": cpu, "cpu_percent_one_core": cpu/max(wall,1e-9)*100,
              "cpu_percent_entire_8_core_board": cpu/max(wall,1e-9)*100/(os.cpu_count() or 1),
              "timing_ms": {key: summarize(timings[:, index]) for index, key in enumerate(timing_keys)},
              "rss_kib": {"before_loading": initial_rss, "after_loading": loaded_rss,
                 "after_warmup": before_repeat, "after_repeat": after_repeat,
                 "repeat_growth": after_repeat-before_repeat,
                 "peak": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss},
              "rss_samples": rss_samples,
              "bpu_ratio_percent_samples": ratios,
              "bpu_ratio_summary": summarize(ratios) if ratios else None,
              "bpu_tasks_before": before_tasks, "bpu_tasks_after": after_tasks,
              "measurement_note": "CPU occupancy during back-to-back stress calls; default ROS operation is on-demand. RSS includes Python/OpenCV/runtime, not only weights. bpu_runtime_call includes binding/DDR transfers, distinct from pure hardware task time."}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("records","site_checks","rss_samples","bpu_ratio_percent_samples","bpu_tasks_before","bpu_tasks_after")}, indent=2), flush=True)


if __name__ == "__main__":
    main()
