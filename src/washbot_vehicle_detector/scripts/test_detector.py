#!/usr/bin/env python3
"""Actual BPU Python API test; never substitutes a simulated backend."""
import argparse
import json

import cv2

from washbot_vehicle_detector.detector import VehicleDetector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("--confidence", type=float, default=0.40)
    parser.add_argument("--model")
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None:
        raise ValueError("Cannot read image: " + args.image)
    detector = VehicleDetector(confidence_threshold=args.confidence, model_path=args.model)
    print(json.dumps({"runtime": detector.runtime, "result": detector.detect(image),
                      "timings_ms": detector.last_timings_ms}, indent=2))


if __name__ == "__main__":
    main()
