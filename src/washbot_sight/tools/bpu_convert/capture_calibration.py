#!/usr/bin/env python3
"""Capture distinct RGB calibration frames from the connected OAK-D."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import depthai as dai


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--interval", type=float, default=0.15)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    pipeline = dai.Pipeline()
    camera = pipeline.create(dai.node.Camera).build()
    preview = camera.requestOutput((640, 640), type=dai.ImgFrame.Type.BGR888p, fps=15.0)
    with pipeline:
        queue = preview.createOutputQueue(maxSize=1, blocking=False)
        pipeline.start()
        last_saved = 0.0
        saved = 0
        while pipeline.isRunning() and saved < args.frames:
            packet = queue.tryGet()
            if packet is None:
                time.sleep(0.005)
                continue
            now = time.monotonic()
            if now - last_saved < args.interval:
                continue
            path = args.output / f"calibration_{saved:04d}.jpg"
            if not cv2.imwrite(str(path), packet.getCvFrame(), [cv2.IMWRITE_JPEG_QUALITY, 95]):
                raise RuntimeError(f"Failed to write {path}")
            saved += 1
            last_saved = now
            print(f"captured {saved}/{args.frames}: {path}")
    if saved != args.frames:
        raise RuntimeError(f"Captured {saved} of {args.frames} requested frames")


if __name__ == "__main__":
    main()
