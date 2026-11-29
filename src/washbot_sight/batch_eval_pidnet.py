#!/usr/bin/env python3
"""Batch BPU eval for washbot_sight PIDNet on a folder of images (optional GT masks).

Prefer external paths (keep ros2_ws lean):
  --input /home/sunrise/washbot_sight_external/test_images
  --out   /home/sunrise/washbot_sight_external/results/<run_id>
"""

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
from inference.bpu_backend import letterbox_bgr

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}
LABELS8 = [
    "background",
    "foreground",
    "plate",
    "wheel",
    "front_window",
    "back_window",
    "side_window",
    "door",
]


def list_images(root: Path) -> list[Path]:
    files: list[Path] = []
    if root.is_file():
        return [root]
    for p in sorted(root.rglob("*")):
        if p.is_file() and p.suffix.lower() in IMAGE_EXTS:
            files.append(p)
    return files


def find_gt(img: Path, gt_root: Path | None) -> Path | None:
    if gt_root is None:
        return None
    stem = img.stem
    for cand in (
        gt_root / f"{stem}.png",
        gt_root / img.parent.name / f"{stem}.png",
    ):
        if cand.is_file():
            return cand
    # rglob once fallback
    hits = list(gt_root.rglob(f"{stem}.png"))
    return hits[0] if hits else None


def colorize(mask: np.ndarray, n: int) -> np.ndarray:
    # simple distinct BGR palette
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
    ap.add_argument("--gt", type=Path, default=None, help="optional GT mask root (png)")
    ap.add_argument("--backend", choices=("bpu", "cpu"), default="bpu")
    ap.add_argument("--alpha", type=float, default=0.45)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--save-overlays", action="store_true", default=True)
    ap.add_argument("--no-overlays", action="store_false", dest="save_overlays")
    args = ap.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    labels = list(cfg.get("labels") or LABELS8)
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
    inter = np.zeros(num_classes, dtype=np.float64)
    union = np.zeros(num_classes, dtype=np.float64)
    class_hist = np.zeros(num_classes, dtype=np.int64)
    times: list[float] = []
    rows = []
    gt_used = 0

    print(f"[EVAL] backend={backend.name} model_in={backend.width}x{backend.height} C={num_classes}")
    print(f"[EVAL] images={len(images)} input={args.input}")
    t0 = time.perf_counter()
    for i, path in enumerate(images, 1):
        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if bgr is None:
            print(f"  skip {path}")
            continue
        bgr = letterbox_bgr(bgr, backend.width, backend.height)
        mask = backend.infer(bgr)
        times.append(backend.last_inference_seconds * 1000.0)
        for c in range(num_classes):
            class_hist[c] += int((mask == c).sum())

        miou_img = None
        gt_path = find_gt(path, args.gt)
        if gt_path is not None:
            gt = np.array(cv2.imread(str(gt_path), cv2.IMREAD_UNCHANGED))
            if gt.ndim == 3:
                gt = gt[:, :, 0]
            if gt.shape != mask.shape:
                gt = cv2.resize(gt, (mask.shape[1], mask.shape[0]), interpolation=cv2.INTER_NEAREST)
            valid = gt != 255
            gt_used += 1
            ious = []
            for c in range(num_classes):
                pc = (mask == c) & valid
                gc = (gt == c) & valid
                ii = np.logical_and(pc, gc).sum()
                uu = np.logical_or(pc, gc).sum()
                inter[c] += ii
                union[c] += uu
                if uu > 0:
                    ious.append(ii / uu)
            miou_img = float(sum(ious) / len(ious)) if ious else float("nan")

        if args.save_overlays:
            color = colorize(mask, num_classes)
            view = cv2.addWeighted(bgr, 1.0 - args.alpha, color, args.alpha, 0)
            rel = path.relative_to(args.input) if path.is_relative_to(args.input) else Path(path.name)
            out_path = overlay_dir / rel.parent / f"{rel.stem}_pred.jpg"
            out_path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out_path), view)

        rows.append(
            {
                "image": str(path),
                "nn_ms": f"{times[-1]:.2f}",
                "miou": "" if miou_img is None else f"{miou_img:.4f}",
            }
        )
        if i == 1 or i % 50 == 0 or i == len(images):
            print(f"  [{i}/{len(images)}] {path.name} nn_ms={times[-1]:.1f}")

    elapsed = time.perf_counter() - t0
    arr = np.asarray(times, dtype=np.float64)
    summary = {
        "num_images": len(times),
        "gt_images": gt_used,
        "nn_ms_mean": float(arr.mean()) if len(arr) else None,
        "nn_ms_p50": float(np.median(arr)) if len(arr) else None,
        "bpu_fps": float(1000.0 / arr.mean()) if len(arr) and arr.mean() > 0 else None,
        "wall_s": elapsed,
        "e2e_fps": float(len(times) / elapsed) if elapsed > 0 else None,
        "per_class_iou": {},
        "miou": None,
        "class_pixel_pct": {},
    }
    total_px = int(class_hist.sum())
    if total_px > 0:
        for c, name in enumerate(labels):
            summary["class_pixel_pct"][name] = float(100.0 * class_hist[c] / total_px)
    if gt_used > 0:
        ious = []
        for c, name in enumerate(labels):
            if union[c] > 0:
                iou = float(inter[c] / union[c])
                ious.append(iou)
                summary["per_class_iou"][name] = iou
            else:
                summary["per_class_iou"][name] = None
        summary["miou"] = float(sum(ious) / len(ious)) if ious else None

    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    with (args.out / "per_image.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["image", "nn_ms", "miou"])
        w.writeheader()
        w.writerows(rows)

    print(json.dumps(summary, indent=2))
    print(f"[EVAL] wrote {args.out}/summary.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
