"""Independent image feature matches, evaluated with the archived metric geometry."""
import csv
import math

import cv2
import numpy as np

from ground_projection import pixels_to_floor


def floor_features(image, mask):
    mono = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    # Denoise dark frames before feature extraction. The display and texture retain raw RGB.
    mono = cv2.GaussianBlur(mono, (3, 3), 0.7)
    mono = cv2.createCLAHE(2, (8, 8)).apply(mono)
    sift = cv2.SIFT_create(nfeatures=450, contrastThreshold=0.025)
    kps, descriptors = sift.detectAndCompute(mono, mask)
    return np.asarray([kp.pt for kp in kps]), descriptors


def pair_matches(first, second):
    p, desc1 = first
    q, desc2 = second
    if min(len(p), len(q)) < 12:
        return None
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    forward = matcher.knnMatch(desc1, desc2, k=2)
    reverse = matcher.knnMatch(desc2, desc1, k=2)
    reciprocal = {m.queryIdx: m.trainIdx for m, n in reverse if m.distance < 0.77 * n.distance}
    good = [m for m, n in forward if m.distance < 0.77 * n.distance and
            reciprocal.get(m.trainIdx) == m.queryIdx]
    if len(good) < 12:
        return None
    uv = np.float32([p[m.queryIdx] for m in good])
    vw = np.float32([q[m.trainIdx] for m in good])
    # Match filtering uses only image geometry, independent of the archived poses or metric error.
    homography, mask = cv2.findHomography(uv, vw, cv2.RANSAC, 2.5)
    if homography is None:
        return None
    inliers = mask.ravel().astype(bool)
    if inliers.sum() < 12 or inliers.mean() < 0.55:
        return None
    uv, vw = uv[inliers], vw[inliers]
    if min(cv2.contourArea(cv2.convexHull(x)) for x in (uv, vw)) < 1800:
        return None
    return uv, vw


def consistency(frames, features, out, threshold):
    pairs, errors = [], []
    candidates = set()
    for index, frame in enumerate(frames):
        # Medium and longer temporal baselines, plus a temporally separate
        # observation of the same map region if available. No error-based pair selection.
        for step in (3, 8, 16):
            if index + step < len(frames):
                candidates.add((index, index + step))
        revisits = [j for j in range(index + 1, len(frames))
                    if frames[j]["stamp"] - frame["stamp"] > 25 and
                    np.linalg.norm(np.subtract(frames[j]["ground_center_m"], frame["ground_center_m"])) < 1.5]
        if revisits:
            farthest_time = revisits[-1]
            candidates.add((index, farthest_time))

    with (out / "reprojection_matches.csv").open("w") as fp:
        table = csv.writer(fp)
        table.writerow(["node_a", "node_b", "u1", "v1", "u2", "v2", "x1_m", "y1_m", "x2_m", "y2_m", "delta_m"])
        for ia, ib in sorted(candidates):
            f, g = frames[ia], frames[ib]
            delta = np.subtract(f["camera_xy_m"], g["camera_xy_m"])
            baseline = float(np.linalg.norm(delta))
            angle = abs(math.remainder(f["yaw_rad"] - g["yaw_rad"], 2*math.pi))
            if baseline < 0.12 and angle < math.radians(10):
                continue
            obs = pair_matches(features[f["id"]], features[g["id"]])
            if obs is None:
                continue
            uv, vw = obs
            xyz = [pixels_to_floor(px, np.array(row["K"]), np.array(row["map_from_optical"]),
                                   np.array(row["ground_plane"])) for row, px in zip((f, g), obs)]
            err = np.linalg.norm(xyz[0][:, :2] - xyz[1][:, :2], axis=1)
            errors.extend(err)
            pairs.append({"ids": [f["id"], g["id"]], "matches": len(err),
                          "camera_baseline_m": baseline, "abs_delta_yaw_deg": math.degrees(angle),
                          "p50_m": float(np.median(err)), "p95_m": float(np.percentile(err, 95))})
            for a, b, x, y, e in zip(uv, vw, *xyz, err):
                table.writerow([f["id"], g["id"], *a, *b, *x[:2], *y[:2], e])

    p50, p95 = np.percentile(errors, [50, 95]).tolist() if errors else (None, None)
    status = "insufficient_matches" if len(pairs) < 3 else (
        "usable_for_overlay" if p95 <= threshold else "keyframes_required")
    return {"status": status, "matches": len(errors), "pairs_matched": len(pairs),
            "p50_m": p50, "p95_m": p95, "threshold_m": threshold,
            "metric": "XY separation of reciprocal SIFT matches after an independent image homography filter",
            "applicability": "Internal agreement only. Split by viewpoint in reprojection_pairs.json.",
            "pairs_file": "reprojection_pairs.json", "matches_file": "reprojection_matches.csv"}, pairs
