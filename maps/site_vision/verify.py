#!/usr/bin/env python3
"""Read back real artifacts, measure an identifiable tie point, optionally regenerate end to end."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from ground_projection import image_to_raster, pixels_to_floor, rays_from_pixels
from orthomosaic import dump, png, sha256


def read(path):
    return cv2.imread(str(path), cv2.IMREAD_UNCHANGED)


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def check_urdf(site, frames):
    robot = ET.parse(site / "calibration/washbot_navigation.urdf")
    transform = np.eye(4)
    for joint in ("base_footprint_to_base_link", "base_link_to_oak_rgb_camera_link",
                  "oak_rgb_camera_optical_joint"):
        e = robot.find(f"joint[@name='{joint}']/origin")
        local = np.eye(4)
        local[:3, 3] = [float(x) for x in e.get("xyz").split()]
        local[:3, :3] = Rotation.from_euler("xyz", list(map(float, e.get("rpy").split()))).as_matrix()
        transform = transform @ local
    raw = np.array([row["base_from_optical"] for row in frames])
    angles = Rotation.from_matrix(raw[:, :3, :3] @ transform[:3, :3].T).magnitude()
    offsets = np.linalg.norm(raw[:, :3, 3] - transform[:3, 3], axis=1)
    return {"optical_center_m": transform[:3, 3].tolist(),
            "optical_axis_base": transform[:3, 2].tolist(),
            "downward_pitch_deg": math.degrees(math.asin(-transform[2, 2])),
            "per_node_max_translation_delta_m": float(offsets.max()),
            "per_node_max_rotation_delta_deg": float(np.rad2deg(angles.max())),
            "rtab_camera_basis": "node-specific base_from_optical used in projection"}


def cloud_sample_check(site, out, frames):
    # Reuse the package's binary PLY reader. Its geometry routines require no running simulator.
    repo = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(repo))
    from src.carwash_sim.site.world import read_vertices
    vertices = read_vertices(site / "pointcloud/rtab_cloud.ply.gz")
    cloud = np.column_stack([vertices[k] for k in "xyz"])
    tree = cKDTree(cloud)
    lower, upper = cloud.min(axis=0), cloud.max(axis=0)
    errors, total = [], 0
    for f in frames:
        depth = read(out / f["depth"])
        rr, cc = np.indices(depth.shape)
        rr, cc = rr[::24, ::24].ravel(), cc[::24, ::24].ravel()
        z = depth[rr, cc] * 0.001
        valid = z > 0
        total += int(valid.sum())
        rays = rays_from_pixels(np.column_stack((cc[valid], rr[valid])), np.array(f["K"]))
        T = np.array(f["map_from_optical"])
        xyz = (rays * z[valid, None]) @ T[:3, :3].T + T[:3, 3]
        inside = ((xyz >= lower) & (xyz <= upper)).all(axis=1)
        if inside.any():
            errors.extend(tree.query(xyz[inside])[0])
    check(len(errors) > 0, "No decoded depth points fall inside the archive cloud")
    return {"archive_vertices": len(vertices), "sampling_stride_px": 24,
            "depth_samples": total, "samples_inside_archive_bbox": len(errors),
            "nearest_neighbor_p50_m": float(np.median(errors)),
            "nearest_neighbor_p95_m": float(np.percentile(errors, 95)),
            "fraction_within_5cm": float(np.mean(np.array(errors) <= 0.05)),
            "scope": "Fixed-stride decoded depth, before floor fitting; nearest archived point inside PLY bounds. "
                     "Both products come from the same capture."}


def tie_check(manifest, out, checkpoint):
    fixture = json.loads(checkpoint.read_text())
    by_id = {f["id"]: f for f in manifest["frames"]}
    obs, thumbs = [], []
    for row in fixture["observations"]:
        f = by_id[row["id"]]
        uv = np.array([row["pixel"]])
        x, y = row["pixel"]
        observed = read(out / f["floor_rgb_mask"])
        check(observed[y, x] != 0, f"Marked pixel in frame {f['id']} lacks ground support")
        xyz = pixels_to_floor(uv, np.array(f["K"]), np.array(f["map_from_optical"]),
                              np.array(f["ground_plane"]))[0]
        depth = int(read(out / f["depth"])[y, x])
        obs.append({**row, "map_xyz_m": xyz.tolist(), "raw_depth_mm": depth})
        im = cv2.imread(str(out / f["rgb"]))
        im = cv2.LUT(im, np.rint(255 * (np.arange(256)/255)**(1/1.6)).astype(np.uint8))
        cv2.drawMarker(im, (x, y), (40, 230, 245), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        cv2.putText(im, f"node {f['id']}  ({x}, {y}) px", (14, 382),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.63, (5, 5, 5), 3, cv2.LINE_AA)
        cv2.putText(im, f"node {f['id']}  ({x}, {y}) px", (14, 382),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.63, (240, 240, 240), 1, cv2.LINE_AA)
        thumbs.append(im)
    distance = np.linalg.norm(np.subtract(obs[0]["map_xyz_m"][:2], obs[1]["map_xyz_m"][:2]))
    png(out / "landmark_check.png", np.hstack(thumbs))
    return {**fixture, "observations": obs, "map_xy_difference_m": float(distance),
            "image": "landmark_check.png"}


def verify(site, db_path, out, repeat):
    m = json.loads((out / "manifest.json").read_text())
    rows = json.loads((out / "frames.json").read_text())
    frames = {row["id"]: row for row in rows}
    mask, count, ids, direct = [read(out / m[k]) for k in
                                ("valid_mask", "count_map", "source_map", "depth_count_map")]
    alpha = read(out / m["orthomosaic"])[:, :, 3]
    check(mask.shape == (m["height_px"], m["width_px"]), "Invalid output extent")
    for x in (alpha, read(out / m["raw_orthomosaic"])[:, :, 3], read(out / m["quality_map"])[:, :, 3]):
        check(np.array_equal(mask, x), "Layer alpha differs from observed mask")
    check(np.array_equal(ids > 0, mask > 0) and np.array_equal(count > 0, mask > 0),
          "Missing count or source provenance on observed pixels")
    check((direct <= count).all(), "Direct observation count exceeds total")
    db = sqlite3.connect(db_path.resolve().as_uri() + "?immutable=1&mode=ro", uri=True)
    try:
        db_rows = 0
        for i, stamp, jpg in db.execute("SELECT n.id,n.stamp,d.image FROM Node n JOIN Data d ON n.id=d.id"):
            f = frames[i]
            check(f["stamp"] == stamp and (out / f["rgb"]).read_bytes() == jpg, f"RGB/ID/stamp mismatch at {i}")
            dep = read(out / f["depth"])
            check(dep.dtype == np.uint16 and list(dep.shape[::-1]) == f["image_size_px"], f"Depth mismatch at {i}")
            db_rows += 1
    finally:
        db.close()
    with (site / "graph/trajectory.csv").open() as fp:
        optimized_ids = {int(r["node_id"]) for r in csv.DictReader(fp) if r["source"] == "Admin.opt_poses"}
    check(optimized_ids == {i for i, f in frames.items() if f["map_from_base"] is not None},
          "Wrong optimized pose association")
    check(db_rows == m["rgb_images"] == m["depth_images"] == len(rows), "Wrong frame counts")
    check(set(np.unique(ids)) - {0} <= optimized_ids, "Unlocalized RGB contributed")
    grid = np.array(m["map_from_pixel_center"])
    selected = m["frames"]
    max_error = 0
    for f in selected:
        # Round-trip actual saved source pixel IDs to an in-mask raw RGB location.
        rr, cc = np.nonzero(ids == f["id"])
        if not len(cc):
            continue
        H = image_to_raster(np.array(f["K"]), np.array(f["map_from_optical"]), np.array(f["ground_plane"]), grid)
        sample = np.linspace(0, len(cc) - 1, min(40, len(cc)), dtype=int)
        px = np.column_stack((cc[sample], rr[sample])).astype(np.float64)
        rgb_px = cv2.perspectiveTransform(px[None], np.linalg.inv(H))[0]
        src = np.rint(rgb_px).astype(int)
        ok = read(out / f["floor_rgb_mask"])
        check(ok[src[:, 1], src[:, 0]].all(), f"Source index mapped outside frame {f['id']}'s supported floor")
        xyz = pixels_to_floor(rgb_px, np.array(f["K"]), np.array(f["map_from_optical"]), np.array(f["ground_plane"]))
        actual = (np.column_stack((px, np.ones(len(px)))) @ grid.T)[:, :2]
        max_error = max(max_error, float(abs(actual - xyz[:, :2]).max()))
    # Both archived rigid rotations were stored as float32. Their recorded transposes
    # invert to approximately a few single-precision ulps over the full map extent.
    bound = 4 * np.finfo(np.float32).eps * max(mask.shape) * m["resolution_m"]
    check(max_error < bound, f"Map/optical round trip {max_error} m exceeds {bound} m")
    pgm = site / "occupancy" / yaml.safe_load((site / "occupancy/map.yaml").read_text())["image"]
    check(sha256(pgm) == m["map_pgm_sha256"] and sha256(db_path) == m["database_sha256"], "Asset checksum changed")
    result = {"T11_rgb_calibration_pose_join": "PASS", "T12_metric_orthomosaic": "PASS",
              "T13_quality_inspectable": "PASS", "raw_jpegs_compared": db_rows,
              "optimized_by_sql_and_archive_id": len(optimized_ids),
              "node_ids_without_optimized_pose": sorted(set(frames) - optimized_ids),
              "source_pixel_to_map_max_roundtrip_m": max_error, "float32_extent_bound_m": bound, "quality": m["quality"],
              "camera_extrinsics": check_urdf(site, rows),
              "rgbd_to_archived_cloud": cloud_sample_check(site, out, selected)}
    fixture = Path(__file__).resolve().parent / "checkpoints" / (m["map_id"] + ".json")
    if fixture.exists():
        result["ground_marking"] = tie_check(m, out, fixture)
    if repeat:
        with tempfile.TemporaryDirectory(prefix="washbot-vision-repeat-") as tmp:
            replay = Path(tmp)
            cmd = [sys.executable, str(Path(__file__).with_name("orthomosaic.py")), "--site", str(site),
                   "--db", str(db_path), "--out", str(replay)]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
            other = json.loads((replay / "manifest.json").read_text())
            check(m == other, "Non-reproducible vision manifest")
            names = [m[k] for k in ("orthomosaic","raw_orthomosaic","valid_mask","quality_map","count_map",
                                    "depth_count_map","source_map","all_frames")]
            names += ["manifest.json", "reprojection_matches.csv", "reprojection_pairs.json", "database-cameras.csv"]
            names += [f[k] for f in rows for k in ("rgb", "depth")]
            names += [f[k] for f in selected for k in ("ground_mask", "floor_rgb_mask")]
            for name in names:
                check(sha256(out / name) == sha256(replay / name), f"Re-generation changed {name}")
            result["T23_vision_repeat"] = {"status": "PASS", "file_hashes_compared": len(names),
                                           "stable_manifest_sha256": sha256(out / "manifest.json")}
    dump(out / "verification.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("site", "db", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--repeat", action="store_true")
    args = parser.parse_args()
    result = verify(args.site, args.db, args.out, args.repeat)
    print(json.dumps({k: v for k, v in result.items() if k.startswith("T")}))


if __name__ == "__main__":
    main()
