"""Metric ray / plane and raster transformations for the archived RGB-D capture."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy import ndimage


@dataclass
class Floor:
    normal: np.ndarray  # camera optical, points from camera towards floor
    distance: float     # n.X = distance, metres in the camera frame
    direct: np.ndarray
    supported: np.ndarray
    confidence: np.ndarray
    fit: dict


def rays_from_pixels(uv, intrinsics):
    return np.column_stack(((uv[:, 0] - intrinsics[0, 2]) / intrinsics[0, 0],
                            (uv[:, 1] - intrinsics[1, 2]) / intrinsics[1, 1],
                            np.ones(len(uv))))


def ground_observations(color, raw_depth, intrinsics, transform, node_id):
    """Fit the dominant near-ground-depth surface; return evidence, never inpaint."""
    height, width = raw_depth.shape
    rows, cols = np.indices(raw_depth.shape, dtype=np.float32)
    rays = np.stack(((cols - intrinsics[0, 2]) / intrinsics[0, 0],
                     (rows - intrinsics[1, 2]) / intrinsics[1, 1],
                     np.ones_like(rows)), axis=-1)
    depth = raw_depth.astype(np.float32) * 0.001
    # All archived frames have a black image border and a fixed piece of housing
    # in the bottom strip. Do not allow that strip to seed missing-depth texture.
    interior = ((rows >= 0.02 * height) & (rows < 0.77 * height) &
                (cols >= 0.02 * width) & (cols < 0.98 * width))
    valid = interior & (depth > 0.35) & (depth < 6.0)
    sample = valid[::5, ::5]
    xyz = (rays[::5, ::5] * depth[::5, ::5, None])[sample].astype(float)
    if len(xyz) < 80:
        return None
    # Stereo disparity steps grow with range. The 7 cm floor and 3.5% slope
    # admit the quantization seen in the 16-bit acquisition, in normal distance.
    tolerance = np.maximum(0.07, 0.035 * xyz[:, 2])
    rng = np.random.default_rng(node_id)
    camera_height = float(transform[2, 3])
    best_count = 0
    for _ in range(180):
        a, b, c = xyz[rng.choice(len(xyz), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal /= norm
        distance = float(normal @ a)
        if distance < 0:
            normal, distance = -normal, -distance
        # A wall and a nearby sensor bracket do not satisfy the normal and optical
        # height priors simultaneously. Tolerate observed attitude error and slope.
        if not (0.75 * camera_height < distance < 1.22 * camera_height and
                (transform[:3, :3] @ normal)[2] < -np.cos(np.deg2rad(45))):
            continue
        inliers = np.abs(xyz @ normal - distance) < tolerance
        count = int(inliers.sum())
        if count > best_count:
            best_count, selection = count, inliers
    if best_count < max(60, 0.45 * len(xyz)):
        return None
    for _ in range(3):
        sample_xyz = xyz[selection]
        center = sample_xyz.mean(axis=0)
        normal = np.linalg.svd(sample_xyz - center, full_matrices=False)[2][-1]
        distance = float(normal @ center)
        if distance < 0:
            normal, distance = -normal, -distance
        selection = np.abs(xyz @ normal - distance) < tolerance
    surface_residuals = np.abs(xyz[selection] @ normal - distance)
    ray_dot = rays @ normal.astype(np.float32)
    cos_incidence = ray_dot / np.linalg.norm(rays, axis=2)
    front = (ray_dot > 0) & (cos_incidence > np.cos(np.deg2rad(65)))
    signed_residual = depth * ray_dot - distance
    direct = valid & front & (np.abs(signed_residual) <= np.maximum(0.07, 0.035 * depth))

    # Missing-depth samples need nearby depth-confirmed floor of similar colour.
    # Keep a clear band around foreground, background and depth-discontinuity pixels.
    measured_off_plane = (raw_depth > 0) & ~direct
    bad_neighborhood = cv2.dilate(measured_off_plane.astype(np.uint8),
                                  np.ones((5, 5), np.uint8)).astype(bool)
    distance_px, nearest = ndimage.distance_transform_edt(~direct, return_indices=True)
    color_delta = np.max(np.abs(color.astype(np.int16) -
                                color[nearest[0], nearest[1]].astype(np.int16)), axis=2)
    support_count = cv2.boxFilter(direct.astype(np.float32), -1, (17, 17), normalize=False)
    supported = ((raw_depth == 0) & interior & front & ~bad_neighborhood &
                 (distance_px <= 10) & (support_count >= 8) & (color_delta <= 20))
    # Feather near field-of-view edges; downweight inferred rays and grazing incidence.
    margin = (np.minimum.reduce((rows - 0.02 * height, 0.77 * height - rows,
                                 cols - 0.02 * width, 0.98 * width - cols)))
    edge_weight = np.clip(margin / 32, 0.1, 1)
    confidence = (direct.astype(np.float32) + supported * 0.42) * edge_weight * cos_incidence**2
    fit = {"sample_points": len(xyz), "inlier_ratio": float(np.mean(selection)),
           "plane_residual_median_m": float(np.median(surface_residuals)),
           "plane_residual_p95_m": float(np.percentile(surface_residuals, 95)),
           "camera_plane_distance_m": distance}
    return Floor(normal, distance, direct, supported, confidence.astype(np.float32), fit)


def world_plane(floor, optical_tf):
    # Orient the map-space normal upwards. Plane equation in map: n.X + b = 0.
    n = -(optical_tf[:3, :3] @ floor.normal)
    return np.r_[n, floor.distance - n @ optical_tf[:3, 3]]


def pixels_to_floor(uv, intrinsics, optical_tf, plane):
    rays = rays_from_pixels(uv, intrinsics) @ optical_tf[:3, :3].T
    camera = optical_tf[:3, 3]
    scales = -(camera @ plane[:3] + plane[3]) / (rays @ plane[:3])
    if not np.isfinite(scales).all() or (scales <= 0).any():
        raise ValueError("queried pixels do not intersect the observed plane in front of the camera")
    return camera + rays * scales[:, None]


def image_to_raster(intrinsics, optical_tf, plane, grid):
    """Homography between optical pixels and orthographic raster pixel centres."""
    nx, ny, nz, offset = plane
    # Lift an ortho pixel to the fitted surface then project through the camera.
    surface = np.array([[1, 0, 0], [0, 1, 0], [-nx/nz, -ny/nz, -offset/nz]])
    surface[:, 2] -= optical_tf[:3, 3]
    return np.linalg.inv(intrinsics @ optical_tf[:3, :3].T @ surface @ grid)


def raster_affine(origin, resolution, height):
    """Homogeneous (column,row,1) -> map XY. origin is the lower-left outer corner."""
    x, y, yaw = origin
    rotate = np.array([[np.cos(yaw), -np.sin(yaw), x], [np.sin(yaw), np.cos(yaw), y], [0, 0, 1]])
    return rotate @ np.array([[resolution, 0, 0.5 * resolution],
                              [0, -resolution, (height - 0.5) * resolution], [0, 0, 1]])
