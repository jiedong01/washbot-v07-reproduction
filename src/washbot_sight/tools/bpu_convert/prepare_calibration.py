#!/usr/bin/env python3
"""Convert calibration JPEGs to unnormalized RGB/NCHW float32 tensors."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("images", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--limit", type=int, default=None)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    image_paths = sorted(
        path for path in args.images.iterdir() if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    if len(image_paths) < 20:
        raise RuntimeError(f"Need at least 20 distinct calibration images, found {len(image_paths)}")
    if args.limit is not None:
        if args.limit < 20:
            raise ValueError("--limit must be at least 20")
        image_paths = image_paths[: args.limit]
    for index, path in enumerate(image_paths):
        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError(f"Failed to read {path}")
        bgr = cv2.resize(bgr, (640, 640), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        tensor = np.ascontiguousarray(np.transpose(rgb, (2, 0, 1)), dtype=np.float32)
        tensor.tofile(args.output / f"calibration_{index:04d}.rgb")
    print(f"prepared {len(image_paths)} calibration tensors in {args.output}")


if __name__ == "__main__":
    main()
