"""Run the delivered WashBot vehicle detector on the server and associate aligned RGB-D.

Pixels use (column, row), depth is optical Z. Rigid transforms map optical
coordinates into the named target frame. Geometric support refers to a visible
surface in a detection box and does not define the centre of a vehicle.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
DETECTOR = ROOT / "src/washbot_vehicle_detector"
DEBUG = ROOT / "src/washbot_debug_control"
for source in (DETECTOR, DEBUG, ROOT / "src/washbot_mapping"):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

# The delivered CPU runtime loads these production packages directly from this checkout.
from washbot_debug_control.dual_bay_core import VehicleConfirmation  # noqa: E402
from washbot_mapping.online_coverage import inside  # noqa: E402
from washbot_vehicle_detector.preprocessing import letterbox_bgr  # noqa: E402
from washbot_vehicle_detector.postprocessing import decode_heads, sigmoid  # noqa: E402


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for data in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(data)
    return h.hexdigest()


def write_json(path, data):
    from tempfile import NamedTemporaryFile

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", encoding="utf8", dir=path.parent, delete=False) as stream:
        tmp = Path(stream.name)
        try:
            json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.replace(tmp, path)
        finally:
            if tmp.exists():
                tmp.unlink()


def make_confirmation():
    """Use the menu 6 stationary-vehicle confirmation policy, including its gap default."""
    policy = yaml.safe_load((DEBUG / "config/dual_bay.yaml").read_text())
    return VehicleConfirmation(
        duration=policy["confirm_stationary_s"], confidence=policy["confidence"]
    )


class OnnxVehicleDetector:
    """CPU FP32 using the repository model, thresholds, letterbox and YOLO decoder."""

    def __init__(self, threads=2):
        import onnxruntime as ort

        model_dir = DETECTOR / "models"
        metadata = json.loads((model_dir / "model_info.json").read_text())
        self.path = model_dir / metadata["onnx_file"]
        self.checksum = sha256(self.path)
        if self.checksum != metadata["onnx_sha256"] or metadata["class_names"] != ["vehicle"]:
            raise ValueError("Unrecognized vehicle detector checkpoint or class mapping")
        if threads < 1:
            raise ValueError("CPU threads must be positive")
        params = yaml.safe_load((DETECTOR / "config/detector.yaml").read_text())[
            "vehicle_detector"
        ]["ros__parameters"]
        self.score_cutoff = float(params["confidence_threshold"])
        self.nms = float(params["nms_threshold"])
        self.size = metadata["input_size"]
        self.anchors = metadata["anchors"]
        self.strides = metadata["strides"]
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(self.path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.input_name = self.session.get_inputs()[0].name
        self.info = {
            "path": str(self.path.relative_to(ROOT)),
            "sha256": self.checksum,
            "labels": metadata["class_names"],
            "proposal_threshold": self.score_cutoff,
            "nms_iou": self.nms,
            "input_size": self.size,
            "precision": "FP32",
            "engine": "onnxruntime " + ort.__version__,
            "opencv": cv2.__version__,
            "providers": self.session.get_providers(),
            "intra_op_threads": threads,
        }

    def detect(self, bgr):
        """Return image-space detections, unthresholded head maximum and two timings in ms."""
        start = time.perf_counter()
        resized, geometry = letterbox_bgr(bgr, self.size)
        tensor = np.ascontiguousarray(resized[..., ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        tensor /= 255.0
        pre_end = time.perf_counter()
        heads = self.session.run(None, {self.input_name: tensor})
        forward_end = time.perf_counter()
        result = decode_heads(
            heads,
            self.size,
            geometry,
            self.score_cutoff,
            self.nms,
            anchors=self.anchors,
            strides=self.strides,
        )
        # A low-scoring anchor (including padding) is not a localized detection.
        peaks = []
        for head in heads:
            anchors = head.reshape(-1, 6)
            peaks.append(float((sigmoid(anchors[:, 4]) * sigmoid(anchors[:, 5])).max()))
        result.update(
            raw_peak_score=max(peaks),
            forward_ms=(forward_end - pre_end) * 1000,
            total_ms=(time.perf_counter() - start) * 1000,
        )
        return result


def _transform(value):
    mat = np.asarray(value, dtype=np.float64)
    if (
        mat.shape != (4, 4)
        or not np.isfinite(mat).all()
        or not np.allclose(mat[3], [0, 0, 0, 1], atol=1e-5)
        or not np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-4)
        or not np.isclose(np.linalg.det(mat[:3, :3]), 1.0, atol=1e-4)
    ):
        raise ValueError("Expected a finite rigid 4x4 transform for the acquisition timestamp")
    return mat


def associate_bays(
    detections,
    *,
    image_shape,
    depth,
    intrinsics,
    base_from_optical,
    map_from_optical,
    bays,
    stamp_ns,
):
    """Associate vehicle boxes with a unique confirmed bay by registered depth.

    bays is the mapping from load_confirmed_bays(). Calibrations, depth and
    pose must belong to the same RGB acquisition. Depth dtypes are uint16 mm
    and float32 m. Each detection gets a result, including unresolved cases.
    A missing detection contributes no positive or geometric absence proof.
    This stage provides no lidar track, stationary claim or workpoint geometry.
    """
    z = np.asarray(depth)
    if z.ndim != 2 or z.shape != tuple(image_shape[:2]):
        raise ValueError("Registered depth must have the same pixel dimensions as RGB")
    if z.dtype == np.uint16:
        z = z.astype(np.float32) * 0.001
    elif z.dtype != np.float32:
        raise ValueError("Registered depth must be uint16 mm or float32 m")
    k = np.asarray(intrinsics, dtype=np.float64)
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.allclose(k[2], [0, 0, 1])
        or not np.allclose([k[0, 1], k[1, 0]], 0)
    ):
        raise ValueError("Expected rectified pinhole intrinsics with positive focal lengths")
    base = _transform(base_from_optical)
    world = _transform(map_from_optical) if map_from_optical is not None else None
    associated = []
    for det in detections:
        row = {
            "bbox": det["bbox"],
            "confidence": det["score"],
            "stamp_ns": int(stamp_ns),
            "bay_id": None,
            "association": "insufficient_depth",
            "support_median_map_m": None,
            "support_point_count": 0,
        }
        associated.append(row)
        if world is None:
            row["association"] = "missing_map_pose"
            continue
        x1, y1, x2, y2 = map(int, det["bbox"])
        yy, xx = np.mgrid[
            max(y1, 0) : min(y2, z.shape[0]) : 3, max(x1, 0) : min(x2, z.shape[1]) : 3
        ]
        zz = z[yy, xx]
        good = (zz > 0.3) & (zz < 7.0)
        points = np.column_stack(
            (
                (xx[good] - k[0, 2]) * zz[good] / k[0, 0],
                (yy[good] - k[1, 2]) * zz[good] / k[1, 1],
                zz[good],
            )
        )
        height = points @ base[2, :3] + base[2, 3]
        points = points[(height > 0.15) & (height < 2.5)]
        row["support_point_count"] = len(points)
        if len(points) < 30:
            continue
        median = np.median(points @ world[:2, :3].T + world[:2, 3], axis=0).tolist()
        row["support_median_map_m"] = median
        matched = [key for key, bay in bays.items() if inside(median, list(bay["polygon"]))]
        if len(matched) == 1:
            row.update(association="unique_bay", bay_id=matched[0])
        else:
            row["association"] = "overlapping_bays" if matched else "outside_bays"
    return associated


def main():
    from . import vision_evidence

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--image", type=Path, help="Run one image independently of any test dataset")
    p.add_argument("--threads", type=int, default=2, help="ONNX intra-op CPU threads")
    delivery = ROOT.parent / "washbot_vehicle_detector_delivery"
    p.add_argument(
        "--public-images", type=Path, default=delivery / "datasets/coco_vehicle/images/test"
    )
    p.add_argument("--site-images", type=Path, default=delivery / "datasets/site")
    p.add_argument(
        "--video-dir", type=Path, help="Folder containing the two hash-pinned original MP4s"
    )
    p.add_argument(
        "--archive-vision", type=Path, default=ROOT / "site_runs/20261124_site_v1/vision"
    )
    p.add_argument(
        "--download-public", action="store_true", help="Retrieve missing pinned COCO test images"
    )
    args = p.parse_args()
    capture = delivery / "video_test_current.json"
    if args.video_dir is None and capture.is_file():
        args.video_dir = Path(json.loads(capture.read_text())["output_directory"])
    cv2.setNumThreads(1)
    detector = OnnxVehicleDetector(args.threads)
    if args.image is not None:
        vision_evidence.single_image(detector, args.image, args.out)
    else:
        vision_evidence.run(detector, args)


if __name__ == "__main__":
    main()
