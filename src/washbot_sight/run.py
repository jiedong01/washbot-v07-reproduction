#!/usr/bin/env python3
"""OAK-D Lite RGB capture with CPU or RDK X5 BPU SegFormer inference."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import cv2
import depthai as dai
import numpy as np

from inference import bpu_runtime_available, create_backend

SOURCE_DIR = Path(__file__).resolve().parent


def package_data_dir() -> Path:
    """Resolve resources from either the source tree or an installed ROS package."""
    if (SOURCE_DIR / "config.json").is_file():
        return SOURCE_DIR

    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("washbot_sight"))
    except (ImportError, LookupError):
        return SOURCE_DIR


HERE = package_data_dir()
WIN = "OAK-D Lite | SegFormer-B2"

# BGR colors: index 0 = background (no color overlay). Sized for placeholder C=19.
PALETTE = np.array(
    [
        (0, 0, 0),
        (60, 20, 220),
        (175, 116, 175),
        (230, 0, 0),
        (30, 0, 250),
        (32, 11, 119),
        (0, 220, 220),
        (30, 170, 250),
        (30, 170, 100),
        (70, 0, 0),
        (100, 80, 0),
        (100, 60, 0),
        (228, 0, 106),
        (142, 0, 0),
        (80, 180, 40),
        (180, 80, 40),
        (40, 180, 180),
        (180, 40, 180),
        (120, 120, 220),
    ],
    dtype=np.uint8,
)


def load_config(path: Path) -> dict:
    with path.open(encoding="utf-8") as f:
        return json.load(f)


def has_display() -> bool:
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        return False
    try:
        cv2.namedWindow("__sight_probe__", cv2.WINDOW_NORMAL)
        cv2.destroyWindow("__sight_probe__")
        return True
    except cv2.error:
        return False


def colorize_mask(mask: np.ndarray, n_classes: int) -> np.ndarray:
    h, w = mask.shape
    out = np.zeros((h, w, 3), dtype=np.uint8)
    for cls in range(1, n_classes):
        out[mask == cls] = PALETTE[cls % len(PALETTE)]
    return out


def class_ratios(mask: np.ndarray, labels: list[str]) -> list[tuple[int, str, float]]:
    total = float(mask.size)
    vals, counts = np.unique(mask, return_counts=True)
    rows = []
    for v, c in zip(vals, counts):
        name = labels[int(v)] if 0 <= int(v) < len(labels) else str(int(v))
        rows.append((int(v), name, 100.0 * float(c) / total))
    rows.sort(key=lambda x: x[2], reverse=True)
    return rows


def compose_view(
    frame: np.ndarray,
    mask: np.ndarray,
    labels: list[str],
    fps_cam: float,
    fps_nn: float,
    alpha: float,
    title: str,
) -> np.ndarray:
    if mask.shape[:2] != frame.shape[:2]:
        mask = cv2.resize(mask, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST)
    color = colorize_mask(mask, len(labels))
    overlay = cv2.addWeighted(frame, 1.0 - alpha, color, alpha, 0)

    panel_w = 300
    h, w = overlay.shape[:2]
    canvas = np.zeros((h, w + panel_w, 3), dtype=np.uint8)
    canvas[:, :w] = overlay
    canvas[:, w:] = (28, 28, 28)

    cv2.putText(canvas, title, (w + 14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 1, cv2.LINE_AA)
    cv2.putText(canvas, f"cam {fps_cam:.1f}  nn {fps_nn:.1f}", (w + 14, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 255, 180), 1, cv2.LINE_AA)
    cv2.putText(canvas, "q=quit  s=save", (w + 14, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1, cv2.LINE_AA)

    y = 112
    for cls, name, pct in class_ratios(mask, labels):
        if cls == 0 or pct < 0.05:
            continue
        swatch = PALETTE[cls % len(PALETTE)].tolist()
        cv2.rectangle(canvas, (w + 14, y - 12), (w + 34, y + 4), swatch, -1)
        cv2.putText(canvas, f"{name} {pct:.1f}%", (w + 42, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
        y += 24
        if y > h - 20:
            break
    return canvas


def build_camera_pipeline(width: int, height: int, fps: float):
    pipeline = dai.Pipeline()
    cam = pipeline.create(dai.node.Camera).build()
    preview = cam.requestOutput(
        (int(width), int(height)),
        type=dai.ImgFrame.Type.BGR888p,
        fps=float(fps),
    )
    return pipeline, preview


def resolve_inference_backend(requested: str | None, cfg: dict) -> str:
    if requested in {"cpu", "bpu"}:
        return requested

    preferred = str(cfg.get("inference_backend") or "").strip().lower()
    if preferred == "cpu":
        print("[INFO] Config inference_backend=cpu (FP32 ONNX, original weights)")
        return "cpu"
    if preferred == "bpu":
        bpu_path = (HERE / cfg["bpu"]).resolve()
        if bpu_path.is_file() and bpu_runtime_available():
            print(f"[INFO] Config inference_backend=bpu: {bpu_path}")
            return "bpu"
        print("[WARNING] Config asked BPU but model/runtime unavailable; falling back to CPU")
        return "cpu"

    bpu_path = (HERE / cfg["bpu"]).resolve()
    if bpu_path.is_file() and bpu_runtime_available():
        print(f"[INFO] Auto-selected BPU backend: {bpu_path}")
        return "bpu"

    print("[WARNING] BPU model/runtime unavailable; auto-selected CPU backend")
    return "cpu"


def latest_packet(queue, pipeline):
    while pipeline.isRunning():
        packet = queue.tryGet()
        if packet is None:
            time.sleep(0.001)
            continue
        while True:
            newer = queue.tryGet()
            if newer is None:
                return packet
            packet = newer
    raise RuntimeError("OAK-D pipeline stopped before a frame was received")


def run_benchmark(pipeline, preview_out, backend, warmup_frames: int, frames: int) -> None:
    queue = preview_out.createOutputQueue(maxSize=1, blocking=False)
    inference_seconds = 0.0
    measurement_started = 0.0

    pipeline.start()
    for index in range(warmup_frames + frames):
        if index == warmup_frames:
            measurement_started = time.perf_counter()
        frame = latest_packet(queue, pipeline).getCvFrame()
        backend.infer(frame)
        if index >= warmup_frames:
            inference_seconds += backend.last_inference_seconds

    elapsed = time.perf_counter() - measurement_started
    print(f"[BENCHMARK] Backend: {backend.name}")
    print(f"[BENCHMARK] Warmup frames: {warmup_frames}")
    print(f"[BENCHMARK] Measured frames: {frames}")
    print(f"[BENCHMARK] Total time: {elapsed:.3f} s")
    print(f"[BENCHMARK] BPU inference FPS: {frames / inference_seconds:.2f}" if backend.name == "BPU" else f"[BENCHMARK] CPU inference FPS: {frames / inference_seconds:.2f}")
    print(f"[BENCHMARK] End-to-end FPS: {frames / elapsed:.2f}")


def run_image_mode(
    backend,
    image_path: Path,
    labels: list[str],
    alpha: float,
    title: str,
    save_path: Path | None,
    want_gui: bool,
) -> None:
    frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if frame is None:
        raise FileNotFoundError(f"failed to read image: {image_path}")
    width, height = backend.width, backend.height
    if frame.shape[1] != width or frame.shape[0] != height:
        frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_LINEAR)

    t0 = time.perf_counter()
    mask = backend.infer(frame)
    nn_ms = (time.perf_counter() - t0) * 1000.0
    unique = np.unique(mask)
    print(
        f"[IMAGE] {image_path} -> mask={mask.shape} nn_ms={nn_ms:.1f} "
        f"classes={unique.tolist()} max_id={int(unique.max())}"
    )
    if int(unique.max()) >= len(labels):
        raise RuntimeError(f"mask class id {int(unique.max())} out of labels range {len(labels)}")

    view = compose_view(frame, mask, labels, 0.0, 1000.0 / max(nn_ms, 1e-3), alpha, title)
    if save_path is not None:
        save_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(save_path), view)
        print(f"saved {save_path}")

    if want_gui:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.imshow(WIN, view)
        print("press any key in the window to exit")
        cv2.waitKey(0)
        cv2.destroyAllWindows()


def main() -> None:
    ap = argparse.ArgumentParser(description="OAK-D / static-image SegFormer-B2 (CPU or RDK X5 BPU)")
    ap.add_argument("--config", type=Path, default=HERE / "config.json")
    ap.add_argument("--model", type=Path, default=None, help="Override CPU ONNX path")
    ap.add_argument("--bpu-model", type=Path, default=None, help="Override BPU .bin path")
    ap.add_argument("--backend", choices=("cpu", "bpu"), default=None)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--alpha", type=float, default=0.45)
    ap.add_argument("--cpu", action="store_true", help="Compatibility alias for --backend cpu")
    ap.add_argument("--save", type=Path, default=None)
    ap.add_argument("--image", type=Path, default=None, help="Static BGR image; skip OAK camera")
    ap.add_argument("--benchmark", action="store_true")
    ap.add_argument("--warmup-frames", type=int, default=10)
    ap.add_argument("--benchmark-frames", type=int, default=100)
    ap.add_argument("--max-frames", type=int, default=0, help="Stop after N camera frames (0=forever)")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.cpu and args.backend == "bpu":
        ap.error("--cpu conflicts with --backend bpu")
    if args.warmup_frames < 0 or args.benchmark_frames <= 0:
        ap.error("benchmark frame counts must be positive")
    if args.image is not None and args.benchmark:
        ap.error("--image cannot be combined with --benchmark")
    if args.model is not None:
        cfg["onnx"] = str(args.model.resolve())
    if args.bpu_model is not None:
        cfg["bpu"] = str(args.bpu_model.resolve())

    requested_backend = "cpu" if args.cpu else args.backend
    backend_name = resolve_inference_backend(requested_backend, cfg)
    backend = create_backend(backend_name, cfg, HERE)

    labels = list(cfg["labels"])
    preview = cfg.get("preview_size") or cfg["input_size"]
    prev_w, prev_h = int(preview[0]), int(preview[1])
    cam_fps = float(cfg.get("fps", 20))
    want_gui = not args.headless and not args.benchmark
    if want_gui and not has_display():
        raise RuntimeError("No GUI display. Use --headless or run on a desktop session.")

    title = f"{backend.name.lower()} segformer_b2"
    print(f"input: model={cfg['input_size']} preview={preview}, classes ({len(labels)})")
    print(f"mode: {'image' if args.image else ('benchmark' if args.benchmark else ('gui' if want_gui else 'headless'))}")

    if args.image is not None:
        run_image_mode(backend, args.image, labels, args.alpha, title, args.save, want_gui)
        return

    print("Connecting to OAK-D Lite (RGB only) ...")
    pipeline, preview_out = build_camera_pipeline(prev_w, prev_h, cam_fps)

    if want_gui:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN, 960, 480)

    with pipeline:
        if args.benchmark:
            run_benchmark(
                pipeline,
                preview_out,
                backend,
                args.warmup_frames,
                args.benchmark_frames,
            )
            return

        q_rgb = preview_out.createOutputQueue(maxSize=1, blocking=False)
        pipeline.start()

        t0 = time.monotonic()
        n = 0
        nn_ms_ema = 0.0

        while pipeline.isRunning():
            pkt = latest_packet(q_rgb, pipeline)
            frame = pkt.getCvFrame()
            mask = backend.infer(frame)
            nn_ms = backend.last_inference_seconds * 1000.0
            nn_ms_ema = nn_ms if n == 0 else (0.9 * nn_ms_ema + 0.1 * nn_ms)

            n += 1
            elapsed = max(time.monotonic() - t0, 1e-6)
            fps_cam = n / elapsed
            fps_nn = 1000.0 / max(nn_ms_ema, 1e-3)
            if args.save is not None:
                view = compose_view(frame, mask, labels, fps_cam, fps_nn, args.alpha, title)
                args.save.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.save), view)
                print(f"saved {args.save}")
                break

            if not want_gui:
                if n == 1 or n % 30 == 0:
                    top = [f"{name}:{pct:.1f}%" for cls, name, pct in class_ratios(mask, labels) if cls != 0][:3]
                    print(f"fps_cam={fps_cam:.1f} nn_ms={nn_ms_ema:.1f} | " + (", ".join(top) or "background only"))
                if args.max_frames > 0 and n >= args.max_frames:
                    break
                continue

            view = compose_view(frame, mask, labels, fps_cam, fps_nn, args.alpha, title)
            cv2.imshow(WIN, view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("s"):
                out = HERE / f"snapshot_{int(time.time())}.jpg"
                cv2.imwrite(str(out), view)
                print(f"saved {out}")
            if args.max_frames > 0 and n >= args.max_frames:
                break

    if want_gui:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
