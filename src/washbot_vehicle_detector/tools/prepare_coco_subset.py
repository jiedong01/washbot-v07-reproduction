#!/usr/bin/env python3
"""Download only a deterministic, balanced COCO vehicle subset, never full images zips.

Input labels: official Ultralytics COCO 2017 YOLO label archive (46 MB).
Train: official train2017; validation/test: disjoint official val2017 images.
COCO YOLO ids 2/5/7 (car/bus/truck) become the actual single class 0.
"""
import argparse
import concurrent.futures
import hashlib
import json
import random
import time
import urllib.request
import zipfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--labels-zip", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=20261030)
    parser.add_argument("--train-positive", type=int, default=256)
    parser.add_argument("--train-negative", type=int, default=96)
    parser.add_argument("--val-each", type=int, default=40)
    parser.add_argument("--test-each", type=int, default=50)
    args = parser.parse_args()
    rng = random.Random(args.seed)
    groups = {"train2017": [[], []], "val2017": [[], []]}
    with zipfile.ZipFile(args.labels_zip) as archive:
        for name in sorted(archive.namelist()):
            if not name.endswith(".txt") or "/labels/" not in name:
                continue
            source = name.split("/labels/")[1].split("/")[0]
            if source not in groups:
                continue
            lines = []
            for line in archive.read(name).decode().splitlines():
                values = line.split()
                if values and int(values[0]) in (2, 5, 7):
                    lines.append("0 " + " ".join(values[1:5]))
            record = {"id": Path(name).stem, "source_split": source,
                      "labels": lines, "positive": bool(lines)}
            groups[source][int(bool(lines))].append(record)
    records = []
    for source, by_presence in groups.items():
        for positive, items in enumerate(by_presence):
            rng.shuffle(items)
            if source == "train2017":
                count = args.train_positive if positive else args.train_negative
                chosen = [("train", row) for row in items[:count]]
            else:
                chosen = [("val", row) for row in items[:args.val_each]]
                chosen += [("test", row) for row in items[args.val_each:args.val_each + args.test_each]]
            for split, row in chosen:
                row["split"] = split
                row["coco_url"] = "http://images.cocodataset.org/%s/%s.jpg" % (source, row["id"])
                # COCO's images domain currently has a TLS hostname mismatch;
                # use its official S3 bucket with valid TLS, without disabling verification.
                row["url"] = "https://s3.amazonaws.com/images.cocodataset.org/%s/%s.jpg" % (source, row["id"])
                records.append(row)
    args.output.mkdir(parents=True, exist_ok=True)
    for split in ("train", "val", "test"):
        (args.output / "images" / split).mkdir(parents=True, exist_ok=True)
        (args.output / "labels" / split).mkdir(parents=True, exist_ok=True)

    def fetch(row):
        target = args.output / "images" / row["split"] / (row["id"] + ".jpg")
        if not target.exists():
            for attempt in range(4):
                try:
                    with urllib.request.urlopen(row["url"], timeout=40) as response:
                        data = response.read()
                    if not data.startswith(b"\xff\xd8"):
                        raise ValueError("Not a JPEG: " + row["url"])
                    target.write_bytes(data)
                    break
                except Exception:
                    if attempt == 3:
                        raise
                    time.sleep(1 + attempt)
        data = target.read_bytes()
        row["sha256"] = hashlib.sha256(data).hexdigest()
        row["bytes"] = len(data)
        label = args.output / "labels" / row["split"] / (row["id"] + ".txt")
        label.write_text("\n".join(row["labels"]) + ("\n" if row["labels"] else ""))
        return row

    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        for i, _ in enumerate(pool.map(fetch, records), 1):
            if i % 25 == 0:
                print("Downloaded %d/%d images" % (i, len(records)), flush=True)
    seen = set()
    for row in records:
        if row["sha256"] in seen:
            raise ValueError("Duplicate image bytes across selected data")
        seen.add(row["sha256"])
    manifest = {
        "seed": args.seed, "source": "COCO 2017 + Ultralytics official YOLO labels",
        "labels_url": "https://github.com/ultralytics/yolov5/releases/download/v1.0/coco2017labels.zip",
        "labels_sha256": hashlib.sha256(args.labels_zip.read_bytes()).hexdigest(),
        "class_mapping": {"car_2": 0, "bus_5": 0, "truck_7": 0},
        "caveat": "Public COCO subset; not a wash-bay acceptance dataset. Ultralytics labels may omit crowd regions.",
        "samples": records,
    }
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (args.output / "vehicle.yaml").write_text(
        "path: " + str(args.output.resolve()) + "\ntrain: images/train\nval: images/val\ntest: images/test\nnc: 1\nnames: [vehicle]\n")
    counts = {split: {str(p): sum(r["split"] == split and r["positive"] == p for r in records)
                      for p in (True, False)} for split in ("train", "val", "test")}
    print(json.dumps(counts, indent=2), flush=True)


if __name__ == "__main__":
    main()
