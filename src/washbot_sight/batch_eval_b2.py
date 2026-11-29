#!/usr/bin/env python3
"""Batch BPU eval for washbot_sight SegFormer-B2 on a folder of images."""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from inference import create_backend

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}


def list_images(root: Path) -> list[Path]:
    if root.is_file():
        return [root]
    return sorted(
        p for p in root.rglob("*") if p.is_file() and p.suffix.lower() in IMAGE_EXTS
    )


def colorize(mask: np.ndarray, n: int) -> np.ndarray:
    rng = np.random.default_rng(0)
    pal = np.zeros((max(n, 1), 3), dtype=np.uint8)
    for i in range(1, n):
        pal[i] = rng.integers(40, 255, size=3)
    out = pal[np.clip(mask, 0, n - 1)]
    out[mask == 0] = 0
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", type=Path, default=HERE / "config.json")
    ap.add_argument("--input", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--backend", choices=("bpu", "cpu"), default="bpu")
    ap.add_argument("--alpha", type=float, default=0.45)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--save-overlays", action="store_true", default=True)
    ap.add_argument("--no-overlays", action="store_false", dest="save_overlays")
    args = ap.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    labels = list(cfg["labels"])
    backend = create_backend(args.backend, cfg, HERE)
    images = list_images(args.input)
    if args.limit > 0:
        images = images[: args.limit]
    if not images:
        raise SystemExit(f"no images under {args.input}")

    args.out.mkdir(parents=True, exist_ok=True)
    overlay_dir = args.out / "overlays"
    if args.save_overlays:
        overlay_dir.mkdir(exist_ok=True)

    num_classes = len(labels)
    pixel_counts = np.zeros(num_classes, dtype=np.int64)
    image_hits = np.zeros(num_classes, dtype=np.int64)
    times: list[float] = []
    rows = []

    print(
        f"[EVAL] backend={backend.name} model_in={backend.width}x{backend.height} "
        f"C={num_classes} bpu={cfg.get('bpu')}"
    )
    print(f"[EVAL] images={len(images)} input={args.input}")
    t0 = time.perf_counter()
    for i, path in enumerate(images, 1):
        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if bgr is None:
            print(f"  skip {path}")
            continue
        if bgr.shape[1] != backend.width or bgr.shape[0] != backend.height:
            bgr = cv2.resize(
                bgr, (backend.width, backend.height), interpolation=cv2.INTER_LINEAR
            )
        mask = backend.infer(bgr)
        times.append(backend.last_inference_seconds * 1000.0)

        vals, counts = np.unique(mask, return_counts=True)
        present = set()
        for v, c in zip(vals, counts):
            vi = int(v)
            if 0 <= vi < num_classes:
                pixel_counts[vi] += int(c)
                present.add(vi)
        for vi in present:
            image_hits[vi] += 1

        if args.save_overlays:
            color = colorize(mask, num_classes)
            view = cv2.addWeighted(bgr, 1.0 - args.alpha, color, args.alpha, 0)
            rel = path.relative_to(args.input) if path.is_relative_to(args.input) else Path(path.name)
            out_path = overlay_dir / rel.parent / f"{rel.stem}_pred.jpg"
            out_path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out_path), view)

        top = [
            f"{labels[int(v)]}:{100.0 * int(c) / mask.size:.1f}%"
            for v, c in zip(vals, counts)
            if int(v) != 0
        ][:4]
        rows.append(
            {
                "image": str(path),
                "nn_ms": f"{times[-1]:.2f}",
                "classes": ",".join(str(int(v)) for v in vals),
                "top": ";".join(top),
            }
        )
        if i == 1 or i % 25 == 0 or i == len(images):
            print(
                f"  [{i}/{len(images)}] {path.name} nn_ms={times[-1]:.1f} "
                + (", ".join(top) or "bg only")
            )

    elapsed = time.perf_counter() - t0
    arr = np.asarray(times, dtype=np.float64)
    total_px = int(pixel_counts.sum())
    class_pixel_pct = {
        labels[i]: (100.0 * float(pixel_counts[i]) / total_px) if total_px else 0.0
        for i in range(num_classes)
    }
    summary = {
        "model": cfg.get("bpu"),
        "backend": backend.name,
        "input_size": [backend.width, backend.height],
        "num_images": len(times),
        "nn_ms_mean": float(arr.mean()) if len(arr) else None,
        "nn_ms_p50": float(np.median(arr)) if len(arr) else None,
        "nn_ms_p95": float(np.percentile(arr, 95)) if len(arr) else None,
        "bpu_fps": float(1000.0 / arr.mean()) if len(arr) and arr.mean() > 0 else None,
        "wall_s": elapsed,
        "e2e_fps": float(len(times) / elapsed) if elapsed > 0 else None,
        "class_pixel_pct": class_pixel_pct,
        "class_image_hits": {
            labels[i]: int(image_hits[i]) for i in range(num_classes)
        },
    }
    (args.out / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    with (args.out / "per_image.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["image", "nn_ms", "classes", "top"])
        w.writeheader()
        w.writerows(rows)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f"[EVAL] wrote {args.out}/summary.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
