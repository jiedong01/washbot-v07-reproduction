"""Reproducible independent positive/negative image, archive, clip and contract checks."""

import hashlib
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import sys
import time
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

import cv2
import numpy as np

from .vision import DETECTOR, ROOT, associate_bays, make_confirmation, sha256, write_json
from washbot_mapping.semantic_bays import load_confirmed_bays

sys.path.insert(0, str(DETECTOR / "tools"))
from evaluation import evaluate_records

DATA = DETECTOR / "evidence/data"
CLIPS = (
    (
        "wash",
        "01_原始洗车视频.mp4",
        "Skinny Tie Media",
        "https://www.pexels.com/video/man-doing-a-car-wash-4849141/",
    ),
    (
        "rain",
        "04_原始雨天停车视频.mp4",
        "Nelson Axigoth",
        "https://www.pexels.com/video/a-white-car-parked-in-a-parking-lot-while-raining-5652726/",
    ),
)


def read_rgb(path):
    if not path.is_file():
        raise FileNotFoundError(str(path))
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Failed to decode " + str(path))
    return image


def read_json(path):
    return json.loads(path.read_text())


def image_entry(detector, path, image):
    return {
        "id": path.stem,
        "source_filename": path.name,
        "sha256": sha256(path),
        "image_size_px": list(image.shape[1::-1]),
        "result": detector.detect(image),
    }


def best(row):
    return max((det["score"] for det in row["result"]["detections"]), default=0.0)


def annotate(out, key, caption, image, record):
    annotated = image.copy()
    for det in record["result"]["detections"]:
        x1, y1, x2, y2 = np.rint(det["bbox"]).astype(int)
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 205, 112), 2)
        cv2.putText(
            annotated,
            "vehicle %.3f" % det["score"],
            (max(x1, 0), max(y1 - 4, 19)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.57,
            (0, 90, 0),
            3,
            cv2.LINE_AA,
        )
        cv2.putText(
            annotated,
            "vehicle %.3f" % det["score"],
            (max(x1, 0), max(y1 - 4, 19)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.57,
            (150, 255, 180),
            1,
            cv2.LINE_AA,
        )
    dest = Path("gallery") / (key + ".jpg")
    (out / dest.parent).mkdir(exist_ok=True, parents=True)
    scale = min(1.0, 1000 / max(annotated.shape[:2]))
    if scale < 1:
        annotated = cv2.resize(annotated, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    if not cv2.imwrite(str(out / dest), annotated):
        raise OSError("Could not write " + str(dest))
    return {
        "id": key,
        "caption": caption,
        "image": dest.as_posix(),
        "record_id": record["id"],
        "detections": len(record["result"]["detections"]),
        "max_detection_confidence": best(record) if record["result"]["present"] else None,
        "raw_peak_score": record["result"]["raw_peak_score"],
    }


def single_image(detector, path, out):
    image = read_rgb(path)
    record = image_entry(detector, path, image)
    key = record["sha256"]
    result = {
        "schema_version": 1,
        "model": detector.info,
        "record": record,
        "gallery": [annotate(out, key, path.name, image, record)],
        "bay_id": None,
    }
    result_file = out / "images" / (key + ".json")
    write_json(result_file, result)
    print(result_file, flush=True)


def obtain_public(row, args):
    dest = args.public_images / (row["id"] + ".jpg")
    if not dest.is_file():
        dest = args.out / "cache/coco" / dest.name
    if not dest.is_file() and args.download_public:
        dest.parent.mkdir(exist_ok=True, parents=True)
        if not dest.is_file():
            with NamedTemporaryFile(dir=dest.parent, delete=False) as stream:
                tmp = Path(stream.name)
                try:
                    with urlopen(row["url"], timeout=30) as response:
                        stream.write(response.read(row["bytes"] + 1))
                    stream.flush()
                    if sha256(tmp) != row["sha256"]:
                        raise ValueError("COCO download digest mismatch: " + row["id"])
                    os.replace(tmp, dest)
                finally:
                    if tmp.exists():
                        tmp.unlink()
    if not dest.is_file():
        raise FileNotFoundError(str(dest))
    if sha256(dest) != row["sha256"]:
        raise ValueError("COCO cache digest mismatch: " + row["id"])
    return dest


def public(detector, args, gate, gallery):
    manifest = DATA / "public_manifest.json"
    rows = []
    paths = []
    for sample in read_json(manifest)["samples"]:
        if sample["split"] != "test":
            continue
        path = obtain_public(sample, args)
        image = read_rgb(path)
        height, width = image.shape[:2]
        truth = []
        for line in sample["labels"]:
            _, x, y, w, h = map(float, line.split())
            truth.append(
                [
                    (x - w / 2) * width,
                    (y - h / 2) * height,
                    (x + w / 2) * width,
                    (y + h / 2) * height,
                ]
            )
        row = image_entry(detector, path, image)
        row.update(url=sample["url"], ground_truth=truth)
        rows.append(row)
        paths.append(path)
    metrics = {}
    for threshold in (detector.score_cutoff, gate):
        filtered = [
            {
                "ground_truth": row["ground_truth"],
                "result": {
                    "detections": [
                        d for d in row["result"]["detections"] if d["score"] >= threshold
                    ]
                },
            }
            for row in rows
        ]
        metrics[format(threshold, ".2f")] = evaluate_records(filtered)
    for label, caption, predicate in (
        (
            "public_positive",
            "COCO 测试集 · 达到业务分数门槛的正例",
            lambda r: r["ground_truth"] and best(r) >= gate,
        ),
        (
            "public_miss",
            "COCO 测试集 · 带标注车辆的漏检",
            lambda r: r["ground_truth"] and not r["result"]["present"],
        ),
        ("public_negative", "COCO 测试集 · 标注阴性样本", lambda r: not r["ground_truth"]),
    ):
        for row, path in zip(rows, paths):
            if predicate(row):
                gallery.append(annotate(args.out, label, caption, read_rgb(path), row))
                break
    return rows, {
        "metrics_by_threshold": metrics,
        "manifest_sha256": sha256(manifest),
        "source": "src/washbot_vehicle_detector/evidence/data/public_manifest.json",
    }


def heldout(detector, args, gate, gallery):
    manifest = DATA / "site_training_manifest.json"
    rows = []
    for filename in read_json(manifest)["heldout_site_files"]:
        path = args.site_images / filename
        image = read_rgb(path)
        row = image_entry(detector, path, image)
        rows.append(row)
        gallery.append(annotate(args.out, row["id"], "OAK-D · 既有工位同车留出实拍", image, row))
    return rows, {
        "same_vehicle": True,
        "sha256_training_manifest": sha256(manifest),
        "source": "src/washbot_vehicle_detector/evidence/data/site_training_manifest.json",
        "at_proposal": sum(row["result"]["present"] for row in rows),
        "at_business_gate": sum(best(row) >= gate for row in rows),
        "map_binding": None,
    }


def archive(detector, args, gate, gallery):
    path = args.archive_vision
    manifest = path / "frames.json"
    frames = read_json(manifest)
    raw_map = ROOT / "maps/real_world/20261124_site_v1/occupancy/map.yaml"
    try:
        bays = load_confirmed_bays(path.parent / "review/bays.yaml", raw_map)
        bay_read = "confirmed"
    except (ValueError, FileNotFoundError) as exc:
        bays, bay_read = {}, str(exc)
    rows = []
    posed = 0
    gallery_has_detection = False
    for f in frames:
        image_path = path / f["rgb"]
        image = read_rgb(image_path)
        row = image_entry(detector, image_path, image)
        has_pose = f["map_from_optical"] is not None
        posed += int(has_pose)
        row.update(id=str(f["id"]), stamp_s=f["stamp"], has_optimized_pose=has_pose)
        if row["result"]["present"] and bays:
            depth = cv2.imread(str(path / f["depth"]), cv2.IMREAD_UNCHANGED)
            row["rgbd_associations"] = associate_bays(
                row["result"]["detections"],
                image_shape=image.shape,
                depth=depth,
                intrinsics=f["K"],
                base_from_optical=f["base_from_optical"],
                map_from_optical=f["map_from_optical"],
                bays=bays,
                stamp_ns=round(f["stamp"] * 1e9),
            )
        rows.append(row)
        if len(rows) == 1:
            gallery.append(
                annotate(args.out, "archive_empty", "11 月 24 日空场建图实拍", image, row)
            )
        if row["result"]["present"] and not gallery_has_detection:
            gallery.append(
                annotate(
                    args.out, "archive_proposal", "空场建图 · 首次出现车辆候选的原帧", image, row
                )
            )
            gallery_has_detection = True
    return rows, {
        "source": "RTAB-Map RGB-D export",
        "sha256_frame_index": sha256(manifest),
        "posed_frames": posed,
        "semantic_bay_read": bay_read,
        "archive_span_s": max(f["stamp"] for f in frames) - min(f["stamp"] for f in frames),
        "at_proposal": sum(row["result"]["present"] for row in rows),
        "at_business_gate": sum(best(row) >= gate for row in rows),
        "label_scope": "User-designated empty mapping capture. No per-object or wheel annotations.",
    }


def clip(detector, args, gate, gallery, spec):
    key, name, author, source = spec
    if args.video_dir is None:
        raise FileNotFoundError("Set --video-dir to the archive of the two original MP4s")
    path = args.video_dir / name
    checksum = sha256(path)
    pinned = DETECTOR / "evidence/video_test_20261031/summary.json"
    if checksum != read_json(pinned)["files"][name]["sha256"]:
        raise ValueError("Video digest mismatch: " + name)
    probe = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "frame=best_effort_timestamp_time:stream=duration",
            "-of",
            "json",
            str(path),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    timing = json.loads(probe.stdout)
    stamps = [float(frame["best_effort_timestamp_time"]) for frame in timing["frames"]]
    video = cv2.VideoCapture(str(path))
    rows = []
    strongest = None
    first, longest, episodes = None, 0.0, 0
    try:
        for i, stamp in enumerate(stamps):
            ok, image = video.read()
            if not ok:
                raise ValueError("Missing video frame %d from %s" % (i, name))
            row = {
                "id": "%s_%04d" % (key, i),
                "frame_index": i,
                "pts_s": stamp,
                "result": detector.detect(image),
            }
            if not rows or row["result"]["raw_peak_score"] > strongest[0]:
                strongest = row["result"]["raw_peak_score"], row, image.copy()
            rows.append(row)
            if best(row) < gate:
                first = None
            else:
                if first is None:
                    first = stamp
                    episodes += 1
                longest = max(longest, stamp - first)
        if video.read()[0] or not rows:
            raise ValueError("ffprobe/OpenCV frame-count disagreement or empty video: " + name)
    finally:
        video.release()
    gallery.append(
        annotate(args.out, key, "项目公开原片 · 最高响应帧 · " + author, strongest[2], strongest[1])
    )
    return rows, {
        "source": source,
        "author": author,
        "license": "https://www.pexels.com/license/",
        "source_filename": name,
        "sha256_video": checksum,
        "timebase": "ffprobe presentation timestamps",
        "duration_s": float(timing["streams"][0]["duration"]),
        "at_proposal": sum(row["result"]["present"] for row in rows),
        "at_business_gate": sum(best(row) >= gate for row in rows),
        "peak_raw_score": strongest[0],
        "business_gate_episodes": episodes,
        "longest_score_only_span_s": longest,
        "span_definition": "Last minus first qualifying frame PTS. No stationary track, map or bay binding.",
    }


def contract(out, policy):
    target = "src/washbot_debug_control/test/test_dual_bay.py::"
    test_python = os.environ.get(
        "WASHBOT_TEST_PYTHON", sys.executable if sys.version_info >= (3, 9) else "/usr/bin/python3"
    )
    command = [
        test_python,
        "-m",
        "pytest",
        "-q",
        target + "test_thirty_seconds_requires_fresh_distinct_geometric_track",
        target + "test_confirmation_resets_on_each_invalid_observation",
    ]
    # ROS launch pytest entry points may use a different Python ABI from the
    # server detector venv. These two pure-Python unit tests use no plugins.
    proc = subprocess.run(
        command,
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=dict(os.environ, PYTEST_DISABLE_PLUGIN_AUTOLOAD="1"),
    )
    (out / "menu6_contract.log").write_text(proc.stdout)
    return {
        "status": "PASS" if proc.returncode == 0 else "FAIL",
        "command": command,
        "exit_code": proc.returncode,
        "log": "menu6_contract.log",
        "kind": "existing synthetic contract fixtures",
        "min_confidence": policy.confidence,
        "continuous_s": policy.duration,
        "max_gap_s": policy.max_gap,
        "implementation": "src/washbot_debug_control/washbot_debug_control/dual_bay_core.py#VehicleConfirmation",
    }


def run(detector, args):
    started = time.time()
    args.out.mkdir(parents=True, exist_ok=True)
    gate = make_confirmation()
    gallery, metrics, fingerprint, durations = [], {}, {}, []
    groups = [("coco", public), ("site_heldout", heldout), ("empty_archive", archive)]
    for spec in CLIPS:
        groups.append((spec[0], lambda d, a, g, v, s=spec: clip(d, a, g, v, s)))
    for name, fn in groups:
        try:
            rows, summary = fn(detector, args, gate.confidence, gallery)
            # Timings vary between runs. Fingerprint every score, box and source frame in order.
            stable = [
                {
                    "id": r["id"],
                    "source": r.get("sha256", summary.get("sha256_video")),
                    "pts": r.get("pts_s", r.get("stamp_s")),
                    "peak": r["result"]["raw_peak_score"],
                    "detections": r["result"]["detections"],
                }
                for r in rows
            ]
            digest = hashlib.sha256(json.dumps(stable, sort_keys=True).encode()).hexdigest()
            filename = "records/" + name + ".json"
            write_json(args.out / filename, rows)
            times = [r["result"]["total_ms"] for r in rows]
            durations.extend(times)
            metrics[name] = dict(
                summary,
                status="PASS",
                records=filename,
                frames=len(rows),
                median_detection_ms=float(np.median(times)),
                stable_sha256=digest,
            )
            fingerprint[name] = digest
        except FileNotFoundError as exc:
            metrics[name] = {"status": "BLOCKED", "reason": str(exc)}
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            metrics[name] = {"status": "FAIL", "reason": str(exc)}
        print(
            name,
            metrics[name]["status"],
            metrics[name].get("frames", metrics[name].get("reason")),
            flush=True,
        )
    fixtures = contract(args.out, gate)
    previous = args.out / "result.json"
    last = read_json(previous) if previous.is_file() else {}
    repeat = None
    if last.get("model") == detector.info:
        repeat = {
            k: v == last["metrics"][k].get("stable_sha256")
            for k, v in fingerprint.items()
            if k in last.get("metrics", {}) and "stable_sha256" in last["metrics"][k]
        }
    result = {
        "schema_version": 1,
        "platform": platform.node(),
        "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "model": detector.info,
        "metrics": metrics,
        "gallery": gallery,
        "metric_status_scope": "PASS means that pinned inputs were processed; recognition scores, misses and false positives are reported separately.",
        "confirmation": {
            "contract": fixtures,
            "real_positive_stationary_30s": "BLOCKED",
            "reason": "The mapped capture is empty. The positive photos have no map/identity track, and each independent public clip is under 30 seconds with no bay calibration.",
        },
        "fusion": {
            "status": "NOT TESTED",
            "reason": "No synchronized, map-registered positive RGB-D and vehicle lidar track from the same vehicle.",
        },
        "resources": {
            "elapsed_s": time.time() - started,
            "self_peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
            "total_frames": len(durations),
            "median_detection_ms": float(np.median(durations)) if durations else None,
            "p95_detection_ms": float(np.percentile(durations, 95)) if durations else None,
            "paid_api_requests": 0,
        },
        "compared_to_previous_run": repeat,
    }
    write_json(previous, result)
    print(previous, flush=True)
    if any(m["status"] == "FAIL" for m in metrics.values()) or fixtures["status"] != "PASS":
        raise SystemExit(1)
