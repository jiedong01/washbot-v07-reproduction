#!/usr/bin/env python3
"""Generate map-registered visual evidence from a verified offline WashBot capture."""
import argparse
import csv
import fcntl
import gzip
import hashlib
import json
import os
from pathlib import Path
import resource
import sqlite3
import subprocess
import time

# Small dense transforms are faster with one worker and share this host with Gazebo.
if __name__ == "__main__":
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["OMP_NUM_THREADS"] = "1"
import cv2
import numpy as np
import yaml
from rtabmap_python.compression import uncompress

from consistency import consistency, floor_features
from ground_projection import ground_observations, image_to_raster, raster_affine, world_plane


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def dump(path, contents):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(contents, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    temp.replace(path)


def png(path, img):
    if not cv2.imwrite(str(path), img):
        raise OSError(f"Failed to write {path}")


def matrix(data):
    tf = np.eye(4)
    tf[:3] = np.asarray(data, dtype=float).reshape(3, 4)
    return tf


def decode_capture(site, db_file, out, expected_hash):
    if sha256(db_file) != expected_hash:
        raise ValueError("RTAB database SHA-256 differs from the selected site's metadata")
    env = dict(os.environ)
    build = out / "build"
    env["CMAKE_PREFIX_PATH"] = os.pathsep.join(
        v for v in [env.get("CMAKE_PREFIX_PATH"), env.get("AMENT_PREFIX_PATH")] if v)
    source = Path(__file__).resolve().parent
    with (out / "cmake.log").open("w") as log:
        subprocess.run(["cmake", "-S", source, "-B", build, "-DCMAKE_BUILD_TYPE=Release"],
                       env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    with (out / "build.log").open("w") as log:
        subprocess.run(["cmake", "--build", build, "-j1"], env=env, stdout=log,
                       stderr=subprocess.STDOUT, check=True)
    decoder = build / "export_rgbd"
    subprocess.run([decoder, db_file, out], check=True)
    graph = json.loads((site / "graph/pose_graph.json").read_text())
    nodes = {n["id"]: n for n in graph["nodes"]}
    with gzip.open(site / "calibration/rgbd_camera_models.csv.gz", "rt") as fp:
        archive = {int(m["node_id"]): m for m in csv.DictReader(fp)}
    with (out / "database-cameras.csv").open() as fp:
        cams = {int(m["node_id"]): m for m in csv.DictReader(fp)}
    conn = sqlite3.connect(db_file.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    try:
        version, opt_ids, opt_poses = conn.execute("SELECT version, opt_ids, opt_poses FROM Admin").fetchone()
        raw_ids = uncompress(opt_ids).ravel().tolist()
        raw_poses = uncompress(opt_poses).reshape(-1, 3, 4)
        rows = conn.execute("SELECT id, stamp, map_id FROM Node ORDER BY id").fetchall()
    finally:
        conn.close()
    if len(raw_ids) != len(set(raw_ids)) or len(raw_ids) != len(raw_poses):
        raise ValueError("Optimized ID/pose count mismatch")
    optimized = dict(zip(raw_ids, raw_poses))
    if (set(nodes) != set(cams) or set(nodes) != set(archive) or
            set(nodes) != {i for i, _, _ in rows} or
            set(optimized) != {i for i, node in nodes.items() if node["optimized"] is not None}):
        raise ValueError("Database/graph/calibration node IDs do not agree")

    frames = []
    t_keys = [f"T_base_footprint_optical_{r}{c}" for r in range(3) for c in range(4)]
    for i, stamp, map_id in rows:
        m, archived, node = cams[i], archive[i], nodes[i]
        # This validates all 328 nodes; a repeated stationary frame can have no optimized pose.
        fields = ["width_px", "height_px", "fx_px", "fy_px", "cx_px", "cy_px", *t_keys]
        if not np.allclose([float(m[k]) for k in fields], [float(archived[k]) for k in fields],
                           atol=1e-7, rtol=0):
            raise ValueError(f"Archived camera does not match DB model at node {i}")
        if float(m["distortion_abs_max"]) > 1e-9 or float(m["rectification_from_identity_max"]) > 1e-9:
            raise ValueError(f"Non-rectified camera at node {i}; this capture reader expects rectified RGB-D")
        if stamp != node["stamp"] or map_id != node["map"]:
            raise ValueError(f"Node {i} timestamp or map ID differs from archive")
        K = [[float(m["fx_px"]), 0, float(m["cx_px"])],
             [0, float(m["fy_px"]), float(m["cy_px"])], [0, 0, 1]]
        extrinsic = matrix([float(m[k]) for k in t_keys])
        pose = None
        if i in optimized:
            pose = matrix(optimized[i])
            if not np.allclose(pose, matrix(node["optimized"]), atol=1e-7, rtol=0):
                raise ValueError(f"Archived optimized pose differs at node {i}")
        rgb_name, depth_name = f"rgb/{i:04d}.jpg", f"depth/{i:04d}.png"
        im = cv2.imread(str(out / rgb_name))
        dep = cv2.imread(str(out / depth_name), cv2.IMREAD_UNCHANGED)
        if im is None or im.shape[:2] != (int(m["height_px"]), int(m["width_px"])) or (
                dep is None or dep.dtype != np.uint16 or dep.shape != im.shape[:2]):
            raise ValueError(f"RGB/depth/calibration alignment failed at {i}")
        frames.append({"id": i, "stamp": stamp, "rtab_map_id": map_id, "rgb": rgb_name,
                       "depth": depth_name, "K": K, "image_size_px": [im.shape[1], im.shape[0]],
                       "depth_valid_ratio": float(np.count_nonzero(dep) / dep.size),
                       "base_from_optical": extrinsic.tolist(),
                       "map_from_base": None if pose is None else pose.tolist(),
                       "map_from_optical": None if pose is None else (pose @ extrinsic).tolist()})
    return frames, version


class Mosaic:
    """Composite the strongest view with its next independently acquired, agreeing view."""
    def __init__(self, size):
        self.size = size
        shape = size[::-1]
        self.weights = [np.zeros(shape, np.float32) for _ in range(2)]
        self.images = [np.zeros((*shape, 3), np.uint8) for _ in range(2)]
        self.count = np.zeros(shape, np.uint16)
        self.direct = np.zeros(shape, np.uint16)
        self.source = np.zeros(shape, np.uint16)

    def add(self, H, color, floor, sharpness, node_id):
        def warp(src, interpolation):
            return cv2.warpPerspective(src, H, self.size, flags=interpolation)
        weight = warp(floor.confidence, cv2.INTER_NEAREST)
        # Laplacian variance of the floor crop downweights motion-blurred views.
        weight *= float(np.clip(np.sqrt(sharpness / 110), 0.35, 1))
        mask = weight > 0
        self.count += mask
        self.direct += warp(floor.direct.astype(np.uint8), cv2.INTER_NEAREST)
        stronger = weight > self.weights[0]
        runner = (weight > self.weights[1]) & ~stronger
        rgb = warp(color, cv2.INTER_LINEAR)
        self.weights[1][stronger] = self.weights[0][stronger]
        self.images[1][stronger] = self.images[0][stronger]
        for i, choice in enumerate((stronger, runner)):
            self.weights[i][choice] = weight[choice]
            self.images[i][choice] = rgb[choice]
        self.source[stronger] = node_id
        return mask

    def save(self, out):
        valid = self.count > 0
        a, b = self.images
        comparable = ((self.weights[1] >= 0.75 * self.weights[0]) &
                      (np.abs(a.astype(np.int16) - b).max(axis=2) <= 20))
        secondary = self.weights[1] * comparable
        fraction = secondary / np.maximum(self.weights[0] + secondary, 1e-6)
        rgb = np.rint(a * (1 - fraction[:, :, None]) + b * fraction[:, :, None]).astype(np.uint8)
        alpha = (valid * 255).astype(np.uint8)
        png(out / "orthomosaic_raw.png", np.dstack((rgb, alpha)))
        # A fixed sRGB display lift makes the dark capture readable. Keep the unmodified photometry too.
        lut = np.rint(255 * (np.arange(256) / 255)**(1/1.6)).astype(np.uint8)
        png(out / "orthomosaic.png", np.dstack((cv2.LUT(rgb, lut), alpha)))
        png(out / "mask.png", alpha)
        png(out / "counts.png", self.count)
        png(out / "depth_counts.png", self.direct)
        png(out / "source_ids.png", self.source)
        confidence = (np.minimum(1, np.log1p(self.count.astype(np.float32)) / np.log(9)) *
                      (0.45 + 0.55 * self.direct / np.maximum(self.count, 1)))
        quality = cv2.applyColorMap(np.uint8(255 * confidence), cv2.COLORMAP_VIRIDIS)
        png(out / "quality.png", np.dstack((quality, alpha)))


def summarize_planes(frames):
    planes = np.array([f["ground_plane"] for f in frames])
    n_mean = np.mean(planes[:, :3], axis=0)
    n_mean /= np.linalg.norm(n_mean)
    angles = np.degrees(np.arccos(np.clip(planes[:, :3] @ n_mean, -1, 1)))
    def stats(a):
        return dict(zip(("min", "p50", "p95", "max"), np.percentile(a, [0, 50, 95, 100]).tolist()))
    return {"tilt_from_vertical_deg": stats(np.degrees(np.arccos(np.clip(planes[:, 2], -1, 1)))),
            "angular_distance_to_mean_normal_deg": stats(angles),
            "map_origin_intercept_z_m": stats(-planes[:, 3] / planes[:, 2]),
            "camera_to_plane_m": stats([f["plane_fit"]["camera_plane_distance_m"] for f in frames]),
            "normal_coordinates": "upward expressed in map; per-node n.X+b=0",
            "interpretation": "Measured floor appears tilted after applying archived camera TF. "
                              "The fitted per-frame surface is projected orthographically to map XY."}


def generate(site, db_file, out):
    cv2.setNumThreads(1)
    cv2.setRNGSeed(0)
    started = time.monotonic()
    cpu0 = time.process_time()
    metadata = yaml.safe_load((site / "metadata.yaml").read_text())
    map_yaml = yaml.safe_load((site / "occupancy/map.yaml").read_text())
    pgm = cv2.imread(str(site / "occupancy" / map_yaml["image"]), cv2.IMREAD_GRAYSCALE)
    frames, db_version = decode_capture(site, db_file, out, metadata["rtab_database"]["sha256"])
    decoded_at = time.monotonic()
    scale = 4
    h, w = pgm.shape
    size = (w * scale, h * scale)
    resolution = float(map_yaml["resolution"]) / scale
    grid = raster_affine(map_yaml["origin"], resolution, size[1])
    mosaic = Mosaic(size)
    selected, features = [], {}
    (out / "masks").mkdir(exist_ok=True)
    (out / "footprints").mkdir(exist_ok=True)
    for row in frames:
        i = row["id"]
        if row["map_from_optical"] is None:
            row["projection_status"] = "no_optimized_pose"
            continue
        tf = np.array(row["map_from_optical"])
        K = np.array(row["K"])
        color = cv2.imread(str(out / row["rgb"]))
        depth = cv2.imread(str(out / row["depth"]), cv2.IMREAD_UNCHANGED)
        floor = ground_observations(color, depth, K, tf, i)
        if floor is None:
            row["projection_status"] = "insufficient_depth_plane_support"
            continue
        plane = world_plane(floor, tf)
        H = image_to_raster(K, tf, plane, grid)
        accepted = floor.direct | floor.supported
        mask_rgb = (accepted * 255).astype(np.uint8)
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray, cv2.CV_32F)[accepted].var())
        mask_map = mosaic.add(H, color, floor, sharpness, i)
        if not mask_map.any():
            row["projection_status"] = "outside_map"
            continue
        footprint = cv2.resize(mask_map.astype(np.float32), (w, h), interpolation=cv2.INTER_AREA)
        rgbmask, groundmask = f"masks/{i:04d}.png", f"footprints/{i:04d}.png"
        png(out / rgbmask, mask_rgb)
        png(out / groundmask, (footprint * 255).round().astype(np.uint8))
        x, y, width, height = cv2.boundingRect(mask_rgb)
        rr, cc = np.where(mask_map)
        center = grid @ np.array([cc.mean(), rr.mean(), 1])
        base = np.array(row["map_from_base"])
        row["projection_status"] = "observed"
        selected.append({**row, "xy_m": base[:2, 3].tolist(), "camera_xy_m": tf[:2, 3].tolist(),
                         "yaw_rad": float(np.arctan2(base[1, 0], base[0, 0])),
                         "ground_center_m": center[:2].tolist(), "sharpness": sharpness,
                         "floor_bbox_px": [x, y, x + width, y + height],
                         "ground_plane": plane.tolist(), "plane_fit": floor.fit,
                         "floor_rgb_mask": rgbmask, "ground_mask": groundmask,
                         "ground_area_m2": float(mask_map.sum() * resolution**2),
                         "direct_pixels": int(floor.direct.sum()),
                         "supported_missing_pixels": int(floor.supported.sum())})
        features[i] = floor_features(color, mask_rgb)
    dump(out / "frames.json", frames)
    if not selected:
        raise ValueError("No optimized RGB-D frame has sufficient floor support inside the map")
    mosaic.save(out)
    fused_at = time.monotonic()
    agreement, pairs = consistency(selected, features, out, 2 * map_yaml["resolution"])
    dump(out / "reprojection_pairs.json", pairs)
    valid = mosaic.count > 0
    pgm_hi = np.repeat(np.repeat(pgm, scale, axis=0), scale, axis=1)
    regions = metadata["occupancy"]["pixel_values"]
    quality = {"coverage_ratio": float(valid.mean()), "coverage_m2": float(valid.sum() * resolution**2),
               "known_free_coverage_ratio": float(valid[pgm_hi == regions["free"]].mean()),
               "known_occupied_coverage_ratio": float(valid[pgm_hi == regions["occupied"]].mean()),
               "unknown_coverage_ratio": float(valid[pgm_hi == regions["unknown"]].mean()),
               "depth_supported_area_m2": float((mosaic.direct > 0).sum() * resolution**2),
               "multi_observation_ratio_of_visible": float((mosaic.count[valid] >= 2).mean()),
               "count_on_observed_p50": float(np.median(mosaic.count[valid])),
               "count_on_observed_max": int(mosaic.count.max()), "plane_summary": summarize_planes(selected),
               "consistency": agreement}
    stats = resource.getrusage(resource.RUSAGE_SELF)
    children = resource.getrusage(resource.RUSAGE_CHILDREN)
    manifest = {"schema_version": 1, "map_id": metadata["id"], "frame_id": "map",
                "image_id": "orthomosaic_v1", "width_px": size[0], "height_px": size[1],
                "resolution_m": resolution, "origin_xy_yaw": map_yaml["origin"],
                "map_from_pixel_center": grid.tolist(),
                "map_to_pixel_center": np.linalg.inv(grid).tolist(),
                "axes": "u increases right, v increases down. Origin is lower-left cell outer corner.",
                "orthomosaic": "orthomosaic.png", "raw_orthomosaic": "orthomosaic_raw.png",
                "valid_mask": "mask.png", "count_map": "counts.png", "depth_count_map": "depth_counts.png",
                "quality_map": "quality.png", "source_map": "source_ids.png", "all_frames": "frames.json",
                "rgb_images": len(frames), "depth_images": len(frames),
                "optimized_poses": sum(f["map_from_base"] is not None for f in frames),
                "used_frames": len(selected), "database_sha256": metadata["rtab_database"]["sha256"],
                "database_version": db_version, "map_pgm_sha256": sha256(site / "occupancy" / map_yaml["image"]),
                "depth_unit": "uint16 millimetres; zero is invalid", "ground_plane": None,
                "nominal_navigation_ground_plane": [0, 0, 1, 0],
                "projection": "Per-frame fitted floor in map using archived optical extrinsics; "
                              "orthographic XY, bounded hole support, no interpolation between frames.",
                "display_transfer": "orthomosaic.png RGB = 255 * (raw/255)^(1/1.6); zero alpha = unobserved",
                "quality": quality, "frames": selected, "resources_file": "resource.json"}
    resources = {"wall_s": time.monotonic() - started, "decode_wall_s": decoded_at - started,
                 "fusion_wall_s": fused_at - decoded_at, "validation_wall_s": time.monotonic() - fused_at,
                 "cpu_s": time.process_time() - cpu0 + children.ru_utime + children.ru_stime,
                 "parent_peak_rss_kib": stats.ru_maxrss, "child_peak_rss_kib": children.ru_maxrss,
                 "processing": "XPS CPU, one OpenCV worker, no GPU or model requests"}
    dump(out / manifest["resources_file"], resources)
    dump(out / "manifest.json", manifest)
    return manifest


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--site", type=Path, required=True)
    ap.add_argument("--db", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out / ".generate.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        m = generate(args.site, args.db, args.out)
    print(json.dumps({"map_id": m["map_id"], "frames": m["used_frames"], "quality": m["quality"],
                      "resources": json.loads((args.out / m["resources_file"]).read_text())}, ensure_ascii=False))


if __name__ == "__main__":
    main()
