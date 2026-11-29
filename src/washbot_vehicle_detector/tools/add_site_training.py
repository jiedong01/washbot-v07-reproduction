#!/usr/bin/env python3
"""Add two manually reviewed capture sessions and derived training-only variants.

Never changes public validation/test data. Other four archive photos remain
held-out functional checks, but depict the same car and are not an independent
accuracy benchmark. Domain derivatives are not counted as new independent data.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

SOURCE_BOXES = {
    "rgb_0001_20260927_153751_936491.png": [5, 5, 635, 397],
    "rgb_0001_20260927_155743_275206.png": [153, 0, 579, 270],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--site", type=Path, required=True)
    args = parser.parse_args()
    records = []
    for index, (name, original_box) in enumerate(SOURCE_BOXES.items()):
        source = args.site / name
        image = cv2.imread(str(source))
        if image is None or image.shape[:2] != (400, 640):
            raise ValueError("Unexpected raw capture image: " + str(source))
        for variant, crop in (("full", (0, 0, 640, 400)),
                              ("left", (0, 0, 400, 400)),
                              ("right", (240, 0, 640, 400))):
            cx1, cy1, cx2, cy2 = crop
            x1, y1, x2, y2 = original_box
            x1, x2 = max(x1, cx1)-cx1, min(x2, cx2)-cx1
            y1, y2 = max(y1, cy1)-cy1, min(y2, cy2)-cy1
            width, height = cx2-cx1, cy2-cy1
            if x2-x1 < 10 or y2-y1 < 10:
                continue
            cropped = image[cy1:cy2, cx1:cx2]
            for factor in (0.4, 0.7, 1.0, 1.3):
                key = "site_train_%d_%s_%d" % (index, variant, round(factor*100))
                target = args.data / "images/train" / (key+".jpg")
                variant_image = np.clip(cropped.astype(np.float32)*factor, 0, 255).astype(np.uint8)
                cv2.imwrite(str(target), variant_image, [cv2.IMWRITE_JPEG_QUALITY, 96])
                label = [0, (x1+x2)/(2*width), (y1+y2)/(2*height), (x2-x1)/width, (y2-y1)/height]
                (args.data / "labels/train" / (key+".txt")).write_text(" ".join(map(str,label))+"\n")
                records.append({"file": target.name, "source": name,
                    "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                    "manual_original_bbox": original_box, "crop": crop, "brightness_factor": factor,
                    "sha256": hashlib.sha256(target.read_bytes()).hexdigest(), "split": "train"})
    (args.data / "site_training_manifest.json").write_text(json.dumps({
        "original_capture_sessions": 2, "training_derivatives": len(records),
        "heldout_site_files": [p.name for p in sorted(args.site.glob("*.png")) if p.name not in SOURCE_BOXES],
        "limitation": "All six captures show the same vehicle/environment. Held-out photos are functional checks, not independent vehicle generalization evidence.",
        "samples": records}, indent=2)+"\n")
    print("Added %d training derivatives from two capture sessions; public val/test unchanged." % len(records))


if __name__ == "__main__":
    main()
