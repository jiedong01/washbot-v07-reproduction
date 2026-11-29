#!/usr/bin/env python3
"""RGB intrinsics calibration for the verified Washbot legacy ChArUco board.

The ROS image is always consumed at its published resolution.  Detection uses
ArUco IDs to validate board orientation before any checker intersection is
accepted, so the hybrid target is never treated as an anonymous chessboard.
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import select
import sys
import termios
import time
import tty
from typing import Any

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


BOARD_SQUARES = (11, 8)
INNER_CORNERS = (10, 7)
SQUARE_SIZE_M = 0.030
SUPPLIED_MARKER_SIZE_M = 0.022
DICTIONARY_NAME = "DICT_4X4_50"
MIN_POINTS = 20


def now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def json_write(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temp.replace(path)


def angle_difference_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def numpy_list(array: np.ndarray) -> list:
    return np.asarray(array).tolist()


def load_camera_info_yaml(path: Path | None) -> tuple[np.ndarray | None, np.ndarray | None]:
    if path is None or not path.is_file():
        return None, None
    # The ros2 topic echo format is deliberately simple enough to parse without
    # depending on a particular PyYAML package in the deployment environment.
    text = path.read_text(encoding="utf-8")
    try:
        import yaml

        doc = yaml.safe_load(text)
        k = np.asarray(doc.get("k", []), dtype=np.float64)
        d = np.asarray(doc.get("d", []), dtype=np.float64)
        if k.size == 9 and d.size >= 4:
            return k.reshape(3, 3), d.reshape(-1, 1)
    except Exception:
        pass
    return None, None


@dataclass
class Detection:
    valid: bool
    marker_ids: list[int]
    marker_corners: list[np.ndarray]
    point_ids: np.ndarray
    image_points: np.ndarray
    object_points: np.ndarray
    method: str
    orientation_validation_rms_px: float | None
    metrics: dict[str, Any]
    reject_reason: str = ""

    def serializable(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "marker_ids": self.marker_ids,
            "marker_corners": [numpy_list(x.reshape(4, 2)) for x in self.marker_corners],
            "point_ids": [int(x) for x in self.point_ids.reshape(-1)],
            "image_points": numpy_list(self.image_points.reshape(-1, 2)),
            "object_points_m": numpy_list(self.object_points.reshape(-1, 3)),
            "method": self.method,
            "orientation_validation_rms_px": self.orientation_validation_rms_px,
            "metrics": self.metrics,
            "reject_reason": self.reject_reason,
        }


class HybridBoardDetector:
    def __init__(self) -> None:
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, DICTIONARY_NAME)
        )
        self.board = cv2.aruco.CharucoBoard(
            BOARD_SQUARES,
            SQUARE_SIZE_M,
            SUPPLIED_MARKER_SIZE_M,
            self.dictionary,
        )
        # This printed board follows the pre-OpenCV-4.6 layout.  With 8 rows,
        # omitting this produces markers but zero consistent ChArUco corners.
        self.board.setLegacyPattern(True)
        charuco_params = cv2.aruco.CharucoParameters()
        charuco_params.tryRefineMarkers = False
        detector_params = cv2.aruco.DetectorParameters()
        detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector_params.minMarkerPerimeterRate = 0.015
        self.charuco = cv2.aruco.CharucoDetector(
            self.board, charuco_params, detector_params
        )
        self.object_corners = np.asarray(
            self.board.getChessboardCorners(), dtype=np.float32
        ).reshape(-1, 3)

    def board_definition(self) -> dict[str, Any]:
        mapping = []
        for marker_id, obj in zip(self.board.getIds().reshape(-1), self.board.getObjPoints()):
            points = np.asarray(obj, dtype=np.float32).reshape(4, 3)
            center = points.mean(axis=0)
            mapping.append(
                {
                    "id": int(marker_id),
                    "cell_column": int(center[0] // SQUARE_SIZE_M),
                    "cell_row": int(center[1] // SQUARE_SIZE_M),
                    "center_mm": numpy_list(center[:2] * 1000.0),
                    "corners_mm": numpy_list(points[:, :2] * 1000.0),
                }
            )
        return {
            "board_type": "legacy OpenCV ChArUco hybrid board",
            "columns": BOARD_SQUARES[0],
            "rows": BOARD_SQUARES[1],
            "11x8_meaning": "11 x 8 checkerboard squares / board cells",
            "inner_checker_intersections": [INNER_CORNERS[0], INNER_CORNERS[1]],
            "inner_checker_intersection_count": int(np.prod(INNER_CORNERS)),
            "marker_count": len(mapping),
            "marker_ids_expected": list(range(len(mapping))),
            "marker_code": "ArUco 4x4, compatible with DICT_4X4_50",
            "april_tag_family": None,
            "not_apriltag": True,
            "dictionary_note": (
                "The observed codewords are ArUco 4x4, not AprilTag. IDs 0..43 "
                "are shared prefixes of larger OpenCV 4x4 dictionaries; "
                "DICT_4X4_50 is the minimal and standard board dictionary."
            ),
            "legacy_pattern": True,
            "square_pitch_m": SQUARE_SIZE_M,
            "supplied_marker_size_m": SUPPLIED_MARKER_SIZE_M,
            "supplied_center_margin_m": (
                SQUARE_SIZE_M - SUPPLIED_MARKER_SIZE_M
            ) / 2.0,
            "formal_calibration_points": (
                "ArUco-ID-validated checker intersections; marker size does not "
                "define the formal 3D intersection coordinates"
            ),
            "board_width_m": BOARD_SQUARES[0] * SQUARE_SIZE_M,
            "board_height_m": BOARD_SQUARES[1] * SQUARE_SIZE_M,
            "marker_mapping": mapping,
        }

    def detect(
        self,
        frame: np.ndarray,
        camera_matrix: np.ndarray | None = None,
        distortion: np.ndarray | None = None,
    ) -> Detection:
        height, width = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        charuco_corners, charuco_ids, marker_corners, marker_ids = (
            self.charuco.detectBoard(gray)
        )
        markers = [] if marker_corners is None else list(marker_corners)
        ids = [] if marker_ids is None else [int(x) for x in marker_ids.reshape(-1)]
        unexpected = sorted(x for x in ids if not 0 <= x <= 43)
        cc = np.empty((0, 2), dtype=np.float32)
        ci = np.empty((0,), dtype=np.int32)
        if charuco_corners is not None and charuco_ids is not None:
            cc = np.asarray(charuco_corners, dtype=np.float32).reshape(-1, 2)
            ci = np.asarray(charuco_ids, dtype=np.int32).reshape(-1)

        checker_flags = (
            cv2.CALIB_CB_ADAPTIVE_THRESH
            | cv2.CALIB_CB_NORMALIZE_IMAGE
            | cv2.CALIB_CB_FILTER_QUADS
        )
        checker_ok, checker = cv2.findChessboardCorners(
            gray, INNER_CORNERS, checker_flags
        )
        point_ids = ci.copy()
        image_points = cc.copy()
        method = "charuco_partial"
        orientation_rms = None

        # A full checker detection is accepted only after ArUco-derived ChArUco
        # IDs identify its orientation.  This supplies all 70 accurate corners
        # while retaining the hybrid board's unambiguous coordinate frame.
        if checker_ok and checker is not None and len(ci) >= 6:
            checker = cv2.cornerSubPix(
                gray,
                checker,
                (5, 5),
                (-1, -1),
                (
                    cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,
                    50,
                    0.001,
                ),
            ).reshape(INNER_CORNERS[1], INNER_CORNERS[0], 2)
            base = np.arange(np.prod(INNER_CORNERS), dtype=np.int32).reshape(
                INNER_CORNERS[1], INNER_CORNERS[0]
            )
            candidates = {
                "identity": base,
                "flip_x": base[:, ::-1],
                "flip_y": base[::-1, :],
                "rot180": base[::-1, ::-1],
            }
            observed = {int(i): p for i, p in zip(ci, cc)}
            scores: list[tuple[float, str, np.ndarray]] = []
            for name, grid in candidates.items():
                errors = []
                for row in range(grid.shape[0]):
                    for col in range(grid.shape[1]):
                        point_id = int(grid[row, col])
                        if point_id in observed:
                            errors.append(
                                float(np.linalg.norm(checker[row, col] - observed[point_id]))
                            )
                if errors:
                    scores.append(
                        (float(np.sqrt(np.mean(np.square(errors)))), name, grid)
                    )
            if scores:
                orientation_rms, orientation_name, id_grid = min(scores, key=lambda x: x[0])
                if orientation_rms <= 2.5:
                    point_ids = id_grid.reshape(-1).copy()
                    image_points = checker.reshape(-1, 2).copy()
                    order = np.argsort(point_ids)
                    point_ids = point_ids[order]
                    image_points = image_points[order]
                    method = f"aruco_validated_full_checker_{orientation_name}"

        object_points = self.object_corners[point_ids] if len(point_ids) else np.empty((0, 3), np.float32)
        if len(image_points) >= 3:
            hull = cv2.convexHull(image_points.astype(np.float32))
            area_ratio = float(cv2.contourArea(hull) / (width * height))
            center = image_points.mean(axis=0)
            rect = cv2.minAreaRect(image_points.astype(np.float32))
            roll_deg = float(rect[2])
            if rect[1][0] < rect[1][1]:
                roll_deg += 90.0
            roll_deg = (roll_deg + 180.0) % 180.0
        else:
            area_ratio = 0.0
            center = np.array([0.0, 0.0], dtype=np.float32)
            roll_deg = 0.0
        blur = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        metrics: dict[str, Any] = {
            "image_width": width,
            "image_height": height,
            "marker_count": len(ids),
            "point_count": int(len(point_ids)),
            "board_center_normalized": [
                float(center[0] / width),
                float(center[1] / height),
            ],
            "board_area_ratio": area_ratio,
            "roll_deg_mod_180": roll_deg,
            "global_laplacian_variance": blur,
            "unexpected_marker_ids": unexpected,
        }
        if (
            camera_matrix is not None
            and distortion is not None
            and len(object_points) >= 6
        ):
            ok, rvec, tvec = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                distortion,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
            if ok:
                rotation, _ = cv2.Rodrigues(rvec)
                normal = rotation[:, 2]
                metrics.update(
                    {
                        "pose_tvec_m": numpy_list(tvec.reshape(3)),
                        "board_normal_camera": numpy_list(normal.reshape(3)),
                        "normal_tilt_x_deg": float(
                            math.degrees(math.atan2(normal[0], normal[2]))
                        ),
                        "normal_tilt_y_deg": float(
                            math.degrees(math.atan2(normal[1], normal[2]))
                        ),
                    }
                )

        reason = ""
        valid = True
        if unexpected:
            valid = False
            reason = f"unexpected marker IDs: {unexpected}"
        elif len(ids) < 6:
            valid = False
            reason = f"only {len(ids)} ArUco markers"
        elif len(point_ids) < MIN_POINTS:
            valid = False
            reason = f"only {len(point_ids)} board points"
        elif area_ratio < 0.008:
            valid = False
            reason = f"board too small: area ratio {area_ratio:.4f}"
        elif area_ratio > 0.75:
            valid = False
            reason = f"board too large/clipped: area ratio {area_ratio:.4f}"
        elif method.startswith("aruco_validated") and orientation_rms is not None and orientation_rms > 2.5:
            valid = False
            reason = f"checker/ArUco orientation mismatch {orientation_rms:.3f}px"
        return Detection(
            valid,
            ids,
            markers,
            point_ids,
            image_points,
            object_points,
            method,
            orientation_rms,
            metrics,
            reason,
        )

    def annotate(self, frame: np.ndarray, detection: Detection, status: str = "") -> np.ndarray:
        view = frame.copy()
        if detection.marker_corners:
            ids = np.asarray(detection.marker_ids, dtype=np.int32).reshape(-1, 1)
            cv2.aruco.drawDetectedMarkers(view, detection.marker_corners, ids)
        for point_id, point in zip(detection.point_ids, detection.image_points):
            x, y = int(round(float(point[0]))), int(round(float(point[1])))
            cv2.circle(view, (x, y), 3, (0, 0, 255), -1, cv2.LINE_AA)
            obj = self.object_corners[int(point_id)] * 1000.0
            if int(point_id) % 5 == 0:
                cv2.putText(
                    view,
                    f"C{int(point_id)}({obj[0]:.0f},{obj[1]:.0f})mm",
                    (x + 4, y - 4),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.30,
                    (20, 20, 255),
                    1,
                    cv2.LINE_AA,
                )
        lines = [
            f"TARGET: legacy ChArUco 11x8 squares, ArUco 4x4 IDs 0..43",
            f"pitch=30mm supplied_marker=22mm formal_points=10x7 intersections",
            f"markers={len(detection.marker_ids)} points={len(detection.point_ids)} method={detection.method}",
            f"detection={'PASS' if detection.valid else 'FAIL'} {detection.reject_reason}",
        ]
        if status:
            lines.append(status)
        y = 24
        for line in lines:
            cv2.putText(
                view,
                line,
                (12, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (0, 0, 0),
                3,
                cv2.LINE_AA,
            )
            cv2.putText(
                view,
                line,
                (12, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (0, 255, 255) if detection.valid else (0, 0, 255),
                1,
                cv2.LINE_AA,
            )
            y += 22
        return view


def dictionary_scan(frame: np.ndarray) -> dict[str, Any]:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    names = [
        "DICT_4X4_50",
        "DICT_5X5_50",
        "DICT_6X6_50",
        "DICT_7X7_50",
        "DICT_APRILTAG_16h5",
        "DICT_APRILTAG_25h9",
        "DICT_APRILTAG_36h10",
        "DICT_APRILTAG_36h11",
    ]
    results = {}
    for name in names:
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)), params
        )
        _, ids, rejected = detector.detectMarkers(gray)
        results[name] = {
            "count": 0 if ids is None else int(len(ids)),
            "ids": [] if ids is None else sorted(int(x) for x in ids.reshape(-1)),
            "rejected_candidates": len(rejected),
        }
    return results


def visual_marker_size_fit(
    detection: Detection,
    camera_matrix: np.ndarray | None,
    distortion: np.ndarray | None,
) -> dict[str, Any] | None:
    if len(detection.marker_ids) < 8:
        return None
    image = np.concatenate(
        [np.asarray(x, np.float32).reshape(4, 2) for x in detection.marker_corners]
    )
    if camera_matrix is not None and distortion is not None:
        image = cv2.undistortPoints(
            image.reshape(-1, 1, 2), camera_matrix, distortion, P=camera_matrix
        ).reshape(-1, 2)
        source = "factory-CameraInfo-undistorted marker corners"
    else:
        source = "raw marker corners (lens distortion not removed)"
    tested = []
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICTIONARY_NAME))
    for marker_mm in np.arange(18.0, 25.01, 0.1):
        board = cv2.aruco.CharucoBoard(
            BOARD_SQUARES, SQUARE_SIZE_M, float(marker_mm / 1000.0), dictionary
        )
        board.setLegacyPattern(True)
        lookup = {
            int(i): np.asarray(obj, np.float32).reshape(4, 3)[:, :2]
            for i, obj in zip(board.getIds().reshape(-1), board.getObjPoints())
        }
        obj = np.concatenate([lookup[i] for i in detection.marker_ids])
        homography, _ = cv2.findHomography(obj, image, 0)
        if homography is None:
            continue
        projected = cv2.perspectiveTransform(
            obj.reshape(-1, 1, 2), homography
        ).reshape(-1, 2)
        error = np.linalg.norm(projected - image, axis=1)
        tested.append(
            {
                "marker_size_mm": round(float(marker_mm), 1),
                "rms_px": float(np.sqrt(np.mean(np.square(error)))),
                "median_px": float(np.median(error)),
            }
        )
    best = min(tested, key=lambda x: x["rms_px"])
    return {
        "source": source,
        "best_visual_marker_size_mm_given_30mm_pitch": best["marker_size_mm"],
        "best_rms_px": best["rms_px"],
        "supplied_marker_size_mm": SUPPLIED_MARKER_SIZE_M * 1000.0,
        "warning": (
            "This is a projective image-ratio check, not a physical ruler "
            "measurement. Formal calibration uses the 30mm checker intersections."
        ),
        "scan": tested,
    }


class RosFrameSource(Node):
    def __init__(self, image_topic: str, info_topic: str) -> None:
        super().__init__("washbot_rgb_intrinsics_collector")
        self.bridge = CvBridge()
        self.frame: np.ndarray | None = None
        self.frame_meta: dict[str, Any] = {}
        self.sequence = 0
        self.camera_matrix: np.ndarray | None = None
        self.distortion: np.ndarray | None = None
        self.distortion_model = ""
        self.create_subscription(Image, image_topic, self._image, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, info_topic, self._info, qos_profile_sensor_data
        )

    def _image(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        if frame.shape[:2] != (msg.height, msg.width):
            raise RuntimeError("decoded Image shape differs from ROS message")
        self.frame = frame
        self.sequence += 1
        self.frame_meta = {
            "width": int(msg.width),
            "height": int(msg.height),
            "source_encoding": msg.encoding,
            "saved_encoding": "lossless PNG from bgr8, no resize or crop",
            "step": int(msg.step),
            "frame_id": msg.header.frame_id,
            "stamp": {
                "sec": int(msg.header.stamp.sec),
                "nanosec": int(msg.header.stamp.nanosec),
            },
        }

    def _info(self, msg: CameraInfo) -> None:
        self.camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(msg.d, dtype=np.float64).reshape(-1, 1)
        self.distortion_model = msg.distortion_model


def descriptor_from_sample(sample: dict[str, Any]) -> dict[str, Any]:
    return sample["detection"]["metrics"]


def common_point_displacement(a: Detection, sample: dict[str, Any]) -> float:
    old = sample["detection"]
    old_points = {
        int(i): np.asarray(p, dtype=np.float32)
        for i, p in zip(old["point_ids"], old["image_points"])
    }
    distances = [
        np.linalg.norm(p - old_points[int(i)])
        for i, p in zip(a.point_ids, a.image_points)
        if int(i) in old_points
    ]
    diagonal = math.hypot(a.metrics["image_width"], a.metrics["image_height"])
    return float(np.mean(distances) / diagonal) if distances else float("inf")


def duplicate_of_existing(detection: Detection, samples: list[dict[str, Any]]) -> bool:
    center = np.asarray(detection.metrics["board_center_normalized"])
    area = max(float(detection.metrics["board_area_ratio"]), 1e-9)
    roll = float(detection.metrics["roll_deg_mod_180"])
    for sample in samples:
        old = descriptor_from_sample(sample)
        center_delta = float(
            np.linalg.norm(center - np.asarray(old["board_center_normalized"]))
        )
        area_delta = abs(math.log(area / max(float(old["board_area_ratio"]), 1e-9)))
        roll_delta = angle_difference_deg(roll, float(old["roll_deg_mod_180"]))
        displacement = common_point_displacement(detection, sample)
        if (
            center_delta < 0.055
            and area_delta < 0.16
            and roll_delta < 9.0
            and displacement < 0.035
        ):
            return True
    return False


def coverage_summary(samples: list[dict[str, Any]]) -> dict[str, Any]:
    positions: set[str] = set()
    sizes: set[str] = set()
    tilts: set[str] = set()
    for sample in samples:
        m = descriptor_from_sample(sample)
        x, y = m["board_center_normalized"]
        col = "left" if x < 0.38 else "right" if x > 0.62 else "center"
        row = "top" if y < 0.38 else "bottom" if y > 0.62 else "middle"
        positions.add(f"{row}-{col}")
        area = float(m["board_area_ratio"])
        sizes.add("far" if area < 0.055 else "near" if area > 0.16 else "medium")
        tx = float(m.get("normal_tilt_x_deg", 0.0))
        ty = float(m.get("normal_tilt_y_deg", 0.0))
        if abs(tx) < 10 and abs(ty) < 10:
            tilts.add("front")
        if tx > 12:
            tilts.add("tilt-right")
        if tx < -12:
            tilts.add("tilt-left")
        if ty > 12:
            tilts.add("tilt-down")
        if ty < -12:
            tilts.add("tilt-up")
    desired_positions = {
        "top-left",
        "top-right",
        "middle-center",
        "bottom-left",
        "bottom-right",
    }
    desired_sizes = {"far", "medium", "near"}
    desired_tilts = {"front", "tilt-left", "tilt-right", "tilt-up", "tilt-down"}
    return {
        "positions_seen": sorted(positions),
        "sizes_seen": sorted(sizes),
        "tilts_seen": sorted(tilts),
        "missing_positions": sorted(desired_positions - positions),
        "missing_sizes": sorted(desired_sizes - sizes),
        "missing_tilts": sorted(desired_tilts - tilts),
        "ready": (
            desired_positions.issubset(positions)
            and desired_sizes.issubset(sizes)
            and len(tilts & desired_tilts) >= 3
        ),
    }


def next_pose_prompt(coverage: dict[str, Any]) -> str:
    if coverage["missing_positions"]:
        return "move board to " + coverage["missing_positions"][0]
    if coverage["missing_sizes"]:
        size = coverage["missing_sizes"][0]
        return {"far": "move board farther away", "near": "move board closer", "medium": "use medium distance"}[size]
    if coverage["missing_tilts"]:
        return "orient board: " + coverage["missing_tilts"][0]
    return "coverage complete; add a few edge/tilted views or press Q"


def load_manifest(root: Path, detector: HybridBoardDetector) -> dict[str, Any]:
    path = root / "manifest.json"
    if path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))
    return {
        "schema": "washbot.rgb_intrinsics_samples.v1",
        "created_at": now_iso(),
        "image_topic": "",
        "camera_info_topic": "",
        "board": detector.board_definition(),
        "samples": [],
        "rejected_counts": {},
    }


def save_sample(
    root: Path,
    detector: HybridBoardDetector,
    manifest: dict[str, Any],
    frame: np.ndarray,
    meta: dict[str, Any],
    detection: Detection,
) -> None:
    index = len(manifest["samples"]) + 1
    stem = f"sample_{index:03d}"
    image_rel = f"samples/{stem}.png"
    detection_image_rel = f"detections/{stem}.png"
    detection_json_rel = f"detections/{stem}.json"
    if not cv2.imwrite(str(root / image_rel), frame):
        raise RuntimeError(f"failed to save {image_rel}")
    annotated = detector.annotate(frame, detection, f"accepted sample {index}")
    if not cv2.imwrite(str(root / detection_image_rel), annotated):
        raise RuntimeError(f"failed to save {detection_image_rel}")
    record = {
        "index": index,
        "captured_at": now_iso(),
        "image": image_rel,
        "detection_image": detection_image_rel,
        "detection_file": detection_json_rel,
        "image_metadata": meta,
        "detection": detection.serializable(),
    }
    json_write(root / detection_json_rel, record)
    manifest["samples"].append(record)
    manifest["coverage"] = coverage_summary(manifest["samples"])
    json_write(root / "manifest.json", manifest)


def remove_last_sample(root: Path, manifest: dict[str, Any]) -> None:
    if not manifest["samples"]:
        return
    record = manifest["samples"].pop()
    for key in ("image", "detection_image", "detection_file"):
        path = root / record[key]
        if path.exists():
            path.unlink()
    manifest["coverage"] = coverage_summary(manifest["samples"])
    json_write(root / "manifest.json", manifest)


def collect(args: argparse.Namespace) -> int:
    root = args.output_dir.expanduser().resolve()
    (root / "samples").mkdir(parents=True, exist_ok=True)
    (root / "detections").mkdir(parents=True, exist_ok=True)
    detector = HybridBoardDetector()
    manifest = load_manifest(root, detector)
    manifest["image_topic"] = args.image_topic
    manifest["camera_info_topic"] = args.camera_info_topic
    json_write(root / "board_definition.json", detector.board_definition())
    json_write(root / "manifest.json", manifest)

    rclpy.init()
    source = RosFrameSource(args.image_topic, args.camera_info_topic)
    auto = bool(args.auto)
    last_sequence = -1
    last_detection_time = 0.0
    last_accept_time = 0.0
    last_status_time = 0.0
    previous_live: Detection | None = None
    stable_count = 0
    latest_detection: Detection | None = None
    latest_frame: np.ndarray | None = None
    old_terminal = None
    if sys.stdin.isatty():
        old_terminal = termios.tcgetattr(sys.stdin.fileno())
        tty.setcbreak(sys.stdin.fileno())
    print("SPACE=save A=toggle-auto R=remove-last Q=calibrate ESC=exit")
    print(f"auto={'ON' if auto else 'OFF'} existing_samples={len(manifest['samples'])}")
    try:
        while rclpy.ok():
            rclpy.spin_once(source, timeout_sec=0.05)
            key = None
            if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
            if key in ("a", "A"):
                auto = not auto
                print(f"auto={'ON' if auto else 'OFF'}")
            elif key in ("r", "R"):
                remove_last_sample(root, manifest)
                print(f"removed last; samples={len(manifest['samples'])}")
            elif key in ("q", "Q"):
                print("collection ended; starting calibration")
                break
            elif key == "\x1b":
                print("collection exited without calibration")
                return 2

            now = time.monotonic()
            if (
                source.frame is None
                or source.sequence == last_sequence
                or now - last_detection_time < args.detect_interval
            ):
                continue
            last_sequence = source.sequence
            last_detection_time = now
            latest_frame = source.frame.copy()
            latest_detection = detector.detect(
                latest_frame, source.camera_matrix, source.distortion
            )
            if previous_live is not None and latest_detection.valid and previous_live.valid:
                common_old = {
                    int(i): p
                    for i, p in zip(previous_live.point_ids, previous_live.image_points)
                }
                motion = [
                    np.linalg.norm(p - common_old[int(i)])
                    for i, p in zip(latest_detection.point_ids, latest_detection.image_points)
                    if int(i) in common_old
                ]
                stable_count = stable_count + 1 if motion and np.median(motion) < 1.5 else 0
            else:
                stable_count = 0
            previous_live = latest_detection

            coverage = coverage_summary(manifest["samples"])
            status = (
                f"samples={len(manifest['samples'])}/{args.target_samples} "
                f"auto={'ON' if auto else 'OFF'} next={next_pose_prompt(coverage)}"
            )
            annotated = detector.annotate(latest_frame, latest_detection, status)
            cv2.imwrite(str(root / "live_detection_preview.png"), annotated)
            if args.gui:
                cv2.imshow("Washbot RGB intrinsics calibration", annotated)
                gui_key = cv2.waitKey(1) & 0xFF
                if gui_key in (ord("q"), ord("Q")):
                    break

            should_save = key == " " or (
                auto
                and latest_detection.valid
                and stable_count >= 2
                and now - last_accept_time >= args.accept_cooldown
                and not duplicate_of_existing(latest_detection, manifest["samples"])
            )
            if should_save:
                if latest_detection.valid:
                    if key == " " or not duplicate_of_existing(latest_detection, manifest["samples"]):
                        save_sample(
                            root,
                            detector,
                            manifest,
                            latest_frame,
                            source.frame_meta,
                            latest_detection,
                        )
                        last_accept_time = now
                        coverage = coverage_summary(manifest["samples"])
                        print(
                            f"ACCEPTED {len(manifest['samples'])}: "
                            f"points={len(latest_detection.point_ids)} "
                            f"area={latest_detection.metrics['board_area_ratio']:.3f}; "
                            f"next={next_pose_prompt(coverage)}"
                        )
                else:
                    reason = latest_detection.reject_reason or "invalid detection"
                    counts = Counter(manifest.get("rejected_counts", {}))
                    counts[reason] += 1
                    manifest["rejected_counts"] = dict(counts)
                    json_write(root / "manifest.json", manifest)
            if now - last_status_time >= 3.0:
                last_status_time = now
                print(
                    f"STATUS markers={len(latest_detection.marker_ids)} "
                    f"points={len(latest_detection.point_ids)} stable={stable_count} "
                    f"samples={len(manifest['samples'])}; {next_pose_prompt(coverage)}"
                )
            if (
                args.auto_finish
                and len(manifest["samples"]) >= args.target_samples
                and coverage_summary(manifest["samples"])["ready"]
            ):
                print("target sample count and coverage reached; starting calibration")
                break
    finally:
        if old_terminal is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_terminal)
        if args.gui:
            cv2.destroyAllWindows()
        source.destroy_node()
        rclpy.shutdown()
    return calibrate(root)


def project_errors(
    object_points: list[np.ndarray],
    image_points: list[np.ndarray],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    rvecs: list[np.ndarray],
    tvecs: list[np.ndarray],
) -> tuple[list[dict[str, float]], float]:
    rows = []
    total_error = 0.0
    total_points = 0
    for obj, img, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(obj, rvec, tvec, camera_matrix, distortion)
        delta = projected.reshape(-1, 2) - img.reshape(-1, 2)
        distance = np.linalg.norm(delta, axis=1)
        rows.append(
            {
                "rms_px": float(np.sqrt(np.mean(np.square(distance)))),
                "mean_px": float(np.mean(distance)),
                "max_point_px": float(np.max(distance)),
                "point_count": int(len(distance)),
            }
        )
        total_error += float(np.sum(distance))
        total_points += len(distance)
    return rows, total_error / max(total_points, 1)


def run_calibration(
    object_points: list[np.ndarray], image_points: list[np.ndarray], image_size: tuple[int, int], flags: int = 0
) -> dict[str, Any]:
    result = cv2.calibrateCameraExtended(
        object_points, image_points, image_size, None, None, flags=flags
    )
    rms, matrix, distortion, rvecs, tvecs, std_i, std_e, per_view = result
    errors, mean_error = project_errors(
        object_points, image_points, matrix, distortion, rvecs, tvecs
    )
    return {
        "rms_px": float(rms),
        "mean_reprojection_error_px": float(mean_error),
        "camera_matrix": matrix,
        "distortion": distortion.reshape(-1),
        "rvecs": rvecs,
        "tvecs": tvecs,
        "std_intrinsics": std_i.reshape(-1),
        "per_frame": errors,
        "opencv_per_view_rms": per_view.reshape(-1),
        "flags": flags,
    }


def serializable_calibration(result: dict[str, Any]) -> dict[str, Any]:
    return {
        "rms_px": result["rms_px"],
        "mean_reprojection_error_px": result["mean_reprojection_error_px"],
        "camera_matrix": numpy_list(result["camera_matrix"]),
        "distortion_coefficients": numpy_list(result["distortion"]),
        "std_intrinsics": numpy_list(result["std_intrinsics"]),
        "per_frame": result["per_frame"],
        "flags": result["flags"],
    }


def line_straightness(points: np.ndarray, ids: np.ndarray) -> float:
    grid = {int(i): p for i, p in zip(ids.reshape(-1), points.reshape(-1, 2))}
    residuals = []
    for groups in (
        [[r * 10 + c for c in range(10)] for r in range(7)],
        [[r * 10 + c for r in range(7)] for c in range(10)],
    ):
        for group in groups:
            line_points = np.asarray([grid[i] for i in group if i in grid], np.float32)
            if len(line_points) < 4:
                continue
            vx, vy, x0, y0 = cv2.fitLine(line_points, cv2.DIST_L2, 0, 0.01, 0.01).reshape(-1)
            distance = np.abs(
                vy * (line_points[:, 0] - x0) - vx * (line_points[:, 1] - y0)
            )
            residuals.extend(float(x) for x in distance)
    return float(np.mean(residuals)) if residuals else float("nan")


def write_ros_yaml(path: Path, width: int, height: int, matrix: np.ndarray, distortion: np.ndarray) -> None:
    k = ", ".join(f"{float(x):.12g}" for x in matrix.reshape(-1))
    d = ", ".join(f"{float(x):.12g}" for x in distortion.reshape(-1)[:5])
    p = [matrix[0, 0], 0.0, matrix[0, 2], 0.0, 0.0, matrix[1, 1], matrix[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0]
    p_text = ", ".join(f"{float(x):.12g}" for x in p)
    path.write_text(
        f"""image_width: {width}
image_height: {height}
camera_name: camera_rgb
camera_matrix:
  rows: 3
  cols: 3
  data: [{k}]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [{d}]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [{p_text}]
""",
        encoding="utf-8",
    )


def calibrate(root: Path) -> int:
    manifest_path = root / "manifest.json"
    if not manifest_path.is_file():
        print(f"missing {manifest_path}", file=sys.stderr)
        return 2
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    samples = manifest.get("samples", [])
    if len(samples) < 3:
        print("too few samples even for a diagnostic calibration", file=sys.stderr)
        return 2
    sizes = {
        (s["image_metadata"]["width"], s["image_metadata"]["height"])
        for s in samples
    }
    if len(sizes) != 1:
        raise RuntimeError(f"mixed image resolutions: {sizes}")
    width, height = next(iter(sizes))
    object_points = [
        np.asarray(s["detection"]["object_points_m"], np.float32).reshape(-1, 3)
        for s in samples
    ]
    image_points = [
        np.asarray(s["detection"]["image_points"], np.float32).reshape(-1, 2)
        for s in samples
    ]
    raw = run_calibration(object_points, image_points, (width, height))
    for sample, error in zip(samples, raw["per_frame"]):
        error["sample_index"] = sample["index"]
        error["image"] = sample["image"]
    json_write(root / "raw_calibration.json", serializable_calibration(raw))

    values = np.asarray([x["rms_px"] for x in raw["per_frame"]], dtype=np.float64)
    median = float(np.median(values))
    mad = float(np.median(np.abs(values - median)))
    threshold = max(1.5, median + 3.0 * 1.4826 * max(mad, 0.02), median * 1.8)
    outliers = [int(i) for i, value in enumerate(values) if value > threshold]
    max_remove = min(max(1, len(samples) // 8), max(0, len(samples) - 20))
    outliers = sorted(outliers, key=lambda i: values[i], reverse=True)[:max_remove]
    keep = [i for i in range(len(samples)) if i not in set(outliers)]
    filtered = None
    final = raw
    final_indices = list(range(len(samples)))
    if outliers and len(keep) >= 20:
        candidate = run_calibration(
            [object_points[i] for i in keep],
            [image_points[i] for i in keep],
            (width, height),
        )
        for index, error in zip(keep, candidate["per_frame"]):
            error["sample_index"] = samples[index]["index"]
            error["image"] = samples[index]["image"]
        filtered = candidate
        if candidate["rms_px"] < raw["rms_px"] * 0.98:
            final = candidate
            final_indices = keep
    if filtered is not None:
        json_write(root / "filtered_calibration.json", serializable_calibration(filtered))

    rational = run_calibration(
        object_points, image_points, (width, height), cv2.CALIB_RATIONAL_MODEL
    )
    json_write(root / "rational_model_comparison.json", serializable_calibration(rational))

    matrix = final["camera_matrix"]
    distortion = final["distortion"][:5]
    fx, fy = float(matrix[0, 0]), float(matrix[1, 1])
    cx, cy = float(matrix[0, 2]), float(matrix[1, 2])
    hfov = math.degrees(2.0 * math.atan(width / (2.0 * fx)))
    vfov = math.degrees(2.0 * math.atan(height / (2.0 * fy)))
    checks = {
        "fx_positive": fx > 0,
        "fy_positive": fy > 0,
        "cx_in_image": 0 < cx < width,
        "cy_in_image": 0 < cy < height,
        "fx_fy_ratio": fx / fy,
        "fx_fy_ratio_reasonable": 0.8 < fx / fy < 1.25,
        "all_finite": bool(
            np.all(np.isfinite(matrix)) and np.all(np.isfinite(distortion))
        ),
    }

    # Use an edge-positioned accepted frame for an undistortion diagnostic.
    validation_index = max(
        final_indices,
        key=lambda i: np.linalg.norm(
            np.asarray(samples[i]["detection"]["metrics"]["board_center_normalized"])
            - np.array([0.5, 0.5])
        ),
    )
    validation = samples[validation_index]
    before = cv2.imread(str(root / validation["image"]), cv2.IMREAD_COLOR)
    after = cv2.undistort(before, matrix, distortion, None, matrix)
    cv2.imwrite(str(root / "before_undistort.png"), before)
    cv2.imwrite(str(root / "after_undistort.png"), after)
    cv2.imwrite(str(root / "undistort_side_by_side.png"), np.hstack((before, after)))
    validation_points = np.asarray(
        validation["detection"]["image_points"], np.float32
    ).reshape(-1, 2)
    validation_ids = np.asarray(validation["detection"]["point_ids"], np.int32)
    undistorted_points = cv2.undistortPoints(
        validation_points.reshape(-1, 1, 2), matrix, distortion, P=matrix
    ).reshape(-1, 2)
    straight_before = line_straightness(validation_points, validation_ids)
    straight_after = line_straightness(undistorted_points, validation_ids)

    coverage = coverage_summary(samples)
    enough_samples = len(samples) >= 20 and len(final_indices) >= 20
    detection_pass = enough_samples and all(len(x) >= MIN_POINTS for x in image_points)
    max_frame = max(x["rms_px"] for x in final["per_frame"])
    reprojection_pass = final["rms_px"] <= 1.0 and max_frame <= 2.0
    undistortion_pass = (
        math.isfinite(straight_after)
        and math.isfinite(straight_before)
        and straight_after <= straight_before * 1.10
    )
    parameters_pass = all(
        checks[key]
        for key in (
            "fx_positive",
            "fy_positive",
            "cx_in_image",
            "cy_in_image",
            "fx_fy_ratio_reasonable",
            "all_finite",
        )
    )
    if detection_pass and reprojection_pass and undistortion_pass and parameters_pass and coverage["ready"]:
        conclusion = "PASS"
    elif detection_pass and reprojection_pass and parameters_pass:
        conclusion = "PASS_WITH_WARNING"
    else:
        conclusion = "FAIL"

    camera_info_generated = conclusion != "FAIL"
    if camera_info_generated:
        write_ros_yaml(
            root / "camera_intrinsics.yaml", width, height, matrix, distortion
        )

    ranked = sorted(final["per_frame"], key=lambda x: x["rms_px"], reverse=True)
    json_write(
        root / "calibration_result.json",
        {
            "conclusion": conclusion,
            "image_width": width,
            "image_height": height,
            "sample_count": len(samples),
            "final_used": len(final_indices),
            "removed_sample_indices": [samples[i]["index"] for i in outliers],
            "selected_model": "plumb_bob (k1,k2,p1,p2,k3)",
            "camera_matrix": numpy_list(matrix),
            "distortion_coefficients": numpy_list(distortion),
            "rms_px": final["rms_px"],
            "mean_reprojection_error_px": final["mean_reprojection_error_px"],
            "max_frame_rms_px": max_frame,
            "hfov_deg": hfov,
            "vfov_deg": vfov,
            "checks": checks,
            "coverage": coverage,
            "detection_pass": detection_pass,
            "reprojection_pass": reprojection_pass,
            "undistortion_automated_pass": undistortion_pass,
            "straightness_before_px": straight_before,
            "straightness_after_px": straight_after,
            "camera_info_generated": camera_info_generated,
            "per_frame_worst_first": ranked,
            "raw_rms_px": raw["rms_px"],
            "filtered_rms_px": None if filtered is None else filtered["rms_px"],
            "rational_model_rms_px": rational["rms_px"],
        },
    )

    coeff = list(distortion) + [0.0] * (5 - len(distortion))
    rows = "\n".join(
        f"| {x['sample_index']} | `{x['image']}` | {x['point_count']} | {x['rms_px']:.4f} | {x['mean_px']:.4f} |"
        for x in ranked
    )
    removed_text = ", ".join(str(samples[i]["index"]) for i in outliers) or "none"
    report = f"""# RGB camera intrinsics calibration report

Generated: {now_iso()}

## Result

- Final conclusion: **{conclusion}**
- Calibration resolution: **{width} x {height}**
- Source image topic: `{manifest.get('image_topic', '')}`
- CameraInfo topic: `{manifest.get('camera_info_topic', '')}`
- Frame ID: `{samples[0]['image_metadata'].get('frame_id', '')}`
- No image was resized, cropped, letterboxed, or passed through NN preprocessing.
- No OAK EEPROM write was performed.

## Board definition

- Type: legacy OpenCV ChArUco hybrid board
- 11 x 8 meaning: checkerboard squares / cells
- Formal corners: 10 x 7 = 70 checker intersections
- Square pitch: 30 mm
- Supplied marker size: 22 mm; supplied centered margin: 4 mm
- Code family: ArUco 4x4 (`DICT_4X4_50` compatible), **not AprilTag**
- Expected marker IDs: 0..43, row-major in alternating cells
- OpenCV `legacyPattern=True` is required for this 8-row printed layout
- Formal 3D points use the 30 mm checker intersections after ArUco-ID orientation validation.

## Samples

- Captured/accepted: {len(samples)}
- Final used: {len(final_indices)}
- Clearly rejected outliers: {removed_text}
- Coverage: `{json.dumps(coverage, sort_keys=True)}`

## Calibration

- Model: `plumb_bob` (k1, k2, p1, p2, k3)
- fx: {fx:.12g}
- fy: {fy:.12g}
- cx: {cx:.12g}
- cy: {cy:.12g}
- k1: {coeff[0]:.12g}
- k2: {coeff[1]:.12g}
- p1: {coeff[2]:.12g}
- p2: {coeff[3]:.12g}
- k3: {coeff[4]:.12g}
- fx/fy: {fx / fy:.8f}
- Estimated HFOV: {hfov:.4f} deg
- Estimated VFOV: {vfov:.4f} deg

## Error and filtering

- Raw overall RMS: {raw['rms_px']:.6f} px
- Final overall RMS: {final['rms_px']:.6f} px
- Final mean point reprojection error: {final['mean_reprojection_error_px']:.6f} px
- Final maximum frame RMS: {max_frame:.6f} px
- Rational model comparison RMS (not selected): {rational['rms_px']:.6f} px
- Outlier threshold: {threshold:.6f} px; removal capped at one eighth and never below 20 frames

| sample | image | points | RMS px | mean px |
|---:|---|---:|---:|---:|
{rows}

## Validation

- Detection: {'PASS' if detection_pass else 'FAIL'}
- Reprojection: {'PASS' if reprojection_pass else 'FAIL'}
- Parameter sanity: {'PASS' if parameters_pass else 'FAIL'}
- Undistortion line-straightness check: {'PASS' if undistortion_pass else 'FAIL'}
- Straightness mean residual before/after: {straight_before:.6f} / {straight_after:.6f} px
- ROS CameraInfo generated: {'YES' if camera_info_generated else 'NO'}
- Candidate only: not connected to production launch/config and not written to EEPROM.
"""
    (root / "calibration_report.md").write_text(report, encoding="utf-8")
    print(
        f"{conclusion}: samples={len(samples)} used={len(final_indices)} "
        f"RMS={final['rms_px']:.4f}px fx={fx:.3f} fy={fy:.3f} "
        f"cx={cx:.3f} cy={cy:.3f}"
    )
    return 0 if conclusion != "FAIL" else 3


def inspect(args: argparse.Namespace) -> int:
    image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(args.image)
    detector = HybridBoardDetector()
    matrix, distortion = load_camera_info_yaml(args.camera_info_yaml)
    detection = detector.detect(image, matrix, distortion)
    result = {
        "inspected_at": now_iso(),
        "image": str(args.image),
        "image_shape": list(image.shape),
        "board": detector.board_definition(),
        "dictionary_scan": dictionary_scan(image),
        "detection": detection.serializable(),
        "visual_marker_size_fit": visual_marker_size_fit(
            detection, matrix, distortion
        ),
    }
    annotated = detector.annotate(image, detection, "board geometry inspection")
    args.output_image.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(args.output_image), annotated)
    json_write(args.output_json, result)
    print(json.dumps({
        "valid": detection.valid,
        "method": detection.method,
        "marker_ids": detection.marker_ids,
        "point_count": len(detection.point_ids),
        "orientation_rms_px": detection.orientation_validation_rms_px,
        "dictionary_scan": result["dictionary_scan"],
        "visual_marker_size_fit": result["visual_marker_size_fit"],
    }, indent=2, sort_keys=True))
    return 0 if detection.valid else 3


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    inspect_parser = sub.add_parser("inspect")
    inspect_parser.add_argument("--image", type=Path, required=True)
    inspect_parser.add_argument("--camera-info-yaml", type=Path)
    inspect_parser.add_argument("--output-image", type=Path, required=True)
    inspect_parser.add_argument("--output-json", type=Path, required=True)

    collect_parser = sub.add_parser("collect")
    collect_parser.add_argument("--image-topic", default="/camera/rgb/image_raw")
    collect_parser.add_argument(
        "--camera-info-topic", default="/camera/rgb/camera_info"
    )
    collect_parser.add_argument("--output-dir", type=Path, required=True)
    collect_parser.add_argument("--auto", action="store_true")
    collect_parser.add_argument("--auto-finish", action="store_true")
    collect_parser.add_argument("--gui", action="store_true")
    collect_parser.add_argument("--target-samples", type=int, default=30)
    collect_parser.add_argument("--detect-interval", type=float, default=0.20)
    collect_parser.add_argument("--accept-cooldown", type=float, default=1.2)

    calibrate_parser = sub.add_parser("calibrate")
    calibrate_parser.add_argument("--output-dir", type=Path, required=True)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.command == "inspect":
        return inspect(args)
    if args.command == "collect":
        return collect(args)
    return calibrate(args.output_dir.expanduser().resolve())


if __name__ == "__main__":
    raise SystemExit(main())
