#!/usr/bin/env python3
"""One-shot: capture RGB-D, fit largest plane as ground, estimate mount z/pitch.

Subscribes to ROS topics (default washbot OAK USB2 names). Optional
--launch-camera starts a camera command for the capture window only.
Does not write URDF/TF; outputs summary.json + mount_estimate.json + viz.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

DEFAULT_RGB = '/washbot/camera/color/image_raw'
DEFAULT_DEPTH = '/washbot/camera/aligned_depth_to_color/image_raw'
DEFAULT_INFO = '/washbot/camera/color/camera_info'
DEFAULT_CAMERA_CMD = 'ros2 launch washbot_sight oak_usb2_rgbd.launch.py'
DEPTH_MIN_M = 0.05
DEPTH_MAX_M = 20.0


def _depth_scale(encoding: str) -> float:
    from washbot_sight.geometry.camera_geometry import depth_scale_for_encoding

    return depth_scale_for_encoding(encoding)


def _image_to_array(message) -> np.ndarray:
    from washbot_sight.geometry.image_codec import image_to_array

    return image_to_array(message)


def _rgb_to_bgr(message) -> np.ndarray:
    encoding = message.encoding.lower()
    if encoding in ('bgr8', '8uc3'):
        return np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.width, 3
        ).copy()
    if encoding == 'rgb8':
        rgb = np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.width, 3
        )
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    try:
        from cv_bridge import CvBridge

        return CvBridge().imgmsg_to_cv2(message, desired_encoding='bgr8')
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f'unsupported RGB encoding {message.encoding!r}: {exc}') from exc


def _intrinsics_from_info(info) -> Tuple[float, float, float, float]:
    k = info.k
    fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
    if fx <= 0 or fy <= 0:
        raise ValueError('invalid CameraInfo intrinsics')
    return fx, fy, cx, cy


def _depth_color(depth_m: np.ndarray, valid: np.ndarray) -> np.ndarray:
    norm = np.zeros(depth_m.shape, dtype=np.uint8)
    if not np.any(valid):
        return cv2.cvtColor(norm, cv2.COLOR_GRAY2BGR)
    vals = depth_m[valid]
    d_min = float(np.percentile(vals, 2))
    d_max = float(np.percentile(vals, 98))
    if d_max <= d_min:
        d_max = d_min + 1e-3
    scaled = np.clip((depth_m - d_min) / (d_max - d_min), 0.0, 1.0)
    norm[valid] = (scaled[valid] * 255.0).astype(np.uint8)
    color = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    color[~valid] = 0
    return color


def _write_ply(
    path: Path,
    points: np.ndarray,
    colors: Optional[np.ndarray] = None,
) -> None:
    n = int(points.shape[0])
    with path.open('w', encoding='utf-8') as handle:
        handle.write('ply\nformat ascii 1.0\n')
        handle.write(f'element vertex {n}\n')
        handle.write('property float x\nproperty float y\nproperty float z\n')
        if colors is not None:
            handle.write(
                'property uchar red\nproperty uchar green\nproperty uchar blue\n'
            )
        handle.write('end_header\n')
        if colors is None:
            for x, y, z in points:
                handle.write(f'{x:.6f} {y:.6f} {z:.6f}\n')
        else:
            for (x, y, z), (r, g, b) in zip(points, colors):
                handle.write(
                    f'{x:.6f} {y:.6f} {z:.6f} {int(r)} {int(g)} {int(b)}\n'
                )


def _ransac_plane_numpy(
    points: np.ndarray,
    *,
    distance_threshold: float,
    iterations: int,
    rng: np.random.Generator,
) -> Tuple[np.ndarray, float, np.ndarray]:
    """Return (unit normal, d) for n·x + d = 0 and boolean inlier mask."""
    n_pts = points.shape[0]
    if n_pts < 3:
        raise RuntimeError('need at least 3 points for plane RANSAC')

    best_count = -1
    best_normal = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    best_d = 0.0
    best_mask = np.zeros(n_pts, dtype=bool)

    for _ in range(iterations):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = points[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-9:
            continue
        normal = normal / norm
        d = float(-np.dot(normal, p0))
        dist = np.abs(points @ normal + d)
        mask = dist <= distance_threshold
        count = int(np.count_nonzero(mask))
        if count > best_count:
            best_count = count
            best_normal = normal
            best_d = d
            best_mask = mask

    if best_count < 3:
        raise RuntimeError('RANSAC failed to find a plane with enough inliers')

    inliers = points[best_mask]
    centroid = inliers.mean(axis=0)
    _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vh[-1]
    normal = normal / (np.linalg.norm(normal) + 1e-12)
    d = float(-np.dot(normal, centroid))
    dist = np.abs(points @ normal + d)
    mask = dist <= distance_threshold
    return normal.astype(np.float64), d, mask


def _ransac_plane(
    points: np.ndarray,
    *,
    distance_threshold: float,
    iterations: int,
    rng: np.random.Generator,
) -> Tuple[np.ndarray, float, np.ndarray, str]:
    try:
        import open3d as o3d  # type: ignore

        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points.astype(np.float64))
        model, _indices = cloud.segment_plane(
            distance_threshold=distance_threshold,
            ransac_n=3,
            num_iterations=iterations,
        )
        a, b, c, d = [float(v) for v in model]
        normal = np.array([a, b, c], dtype=np.float64)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-12:
            raise RuntimeError('degenerate Open3D plane')
        normal = normal / norm
        d = d / norm
        dist = np.abs(points @ normal + d)
        mask = dist <= distance_threshold
        return normal, float(d), mask, 'open3d'
    except Exception:  # noqa: BLE001
        normal, d, mask = _ransac_plane_numpy(
            points,
            distance_threshold=distance_threshold,
            iterations=iterations,
            rng=rng,
        )
        return normal, d, mask, 'numpy'


def _orient_ground_normal(normal: np.ndarray, d: float) -> Tuple[np.ndarray, float]:
    """Prefer optical +Y (down) so ground normal points roughly downward."""
    down = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    if float(np.dot(normal, down)) < 0.0:
        normal = -normal
        d = -d
    return normal, d


def plane_angles(normal: np.ndarray) -> Dict[str, float]:
    """Angles from unit ground normal in camera optical frame."""
    nx = float(normal[0])
    ny = float(normal[1])
    nz = float(normal[2])
    return {
        'tilt_from_optical_down_deg': float(
            math.degrees(math.acos(float(np.clip(abs(ny), 0.0, 1.0))))
        ),
        'look_axis_vs_plane_deg': float(
            math.degrees(math.acos(float(np.clip(abs(nz), 0.0, 1.0))))
        ),
        'pitch_down_from_horizontal_deg': float(math.degrees(math.atan2(nz, ny))),
        'roll_from_horizontal_deg': float(math.degrees(math.atan2(nx, ny))),
    }


def _backproject(
    depth_m: np.ndarray,
    valid: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    step: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return points (N,3), pixel_u, pixel_v for subsampled valid pixels."""
    ys, xs = np.where(valid)
    keep = (ys % step == 0) & (xs % step == 0)
    ys = ys[keep]
    xs = xs[keep]
    z = depth_m[ys, xs].astype(np.float64)
    x = (xs.astype(np.float64) - cx) * z / fx
    y = (ys.astype(np.float64) - cy) * z / fy
    points = np.stack((x, y, z), axis=1)
    return points, xs, ys


def _capture_synced_frame(
    rgb_topic: str,
    depth_topic: str,
    info_topic: str,
    timeout_s: float,
) -> Tuple[Any, Any, Any]:
    import rclpy
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    class CaptureNode(Node):
        def __init__(self) -> None:
            super().__init__('ground_plane_mount_calib')
            self.rgb_msg = None
            self.depth_msg = None
            self.info_msg = None
            self._done = False
            qos = qos_profile_sensor_data
            self._rgb_sub = Subscriber(self, Image, rgb_topic, qos_profile=qos)
            self._depth_sub = Subscriber(self, Image, depth_topic, qos_profile=qos)
            self._info_sub = Subscriber(self, CameraInfo, info_topic, qos_profile=qos)
            self._sync = ApproximateTimeSynchronizer(
                [self._rgb_sub, self._depth_sub, self._info_sub],
                queue_size=20,
                slop=0.1,
            )
            self._sync.registerCallback(self._on_sync)

        def _on_sync(self, rgb, depth, info) -> None:
            if self._done:
                return
            self.rgb_msg = rgb
            self.depth_msg = depth
            self.info_msg = info
            self._done = True

    if not rclpy.ok():
        rclpy.init()
    node = CaptureNode()
    deadline = time.monotonic() + timeout_s
    try:
        while rclpy.ok() and not node._done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node._done:
            raise TimeoutError(
                f'no synchronized RGB/depth/CameraInfo within {timeout_s:.0f}s '
                f'(topics: {rgb_topic}, {depth_topic}, {info_topic})'
            )
        return node.rgb_msg, node.depth_msg, node.info_msg
    finally:
        node.destroy_node()


def _start_camera(cmd: str) -> subprocess.Popen:
    print(f'[ground_plane_mount_calib] launching camera: {cmd}', flush=True)
    log_path = Path('/tmp/ground_plane_mount_calib_camera.log')
    log_handle = log_path.open('w', encoding='utf-8')
    # Inherit current ROS env (do not use login shell -lc which drops workspace).
    return subprocess.Popen(
        cmd,
        shell=True,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        env=os.environ.copy(),
    )


def _stop_camera(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def process_frame(
    rgb_msg,
    depth_msg,
    info_msg,
    *,
    output_dir: Path,
    distance_threshold: float,
    ransac_iterations: int,
    sample_step: int,
    seed: int = 0,
) -> Dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    bgr = _rgb_to_bgr(rgb_msg)
    depth_raw = _image_to_array(depth_msg)
    if bgr.shape[:2] != depth_raw.shape[:2]:
        raise RuntimeError(
            f'RGB size {bgr.shape[:2]} != depth size {depth_raw.shape[:2]}'
        )
    scale = _depth_scale(depth_msg.encoding)
    depth_m = depth_raw.astype(np.float64) * scale
    valid = np.isfinite(depth_m) & (depth_m > DEPTH_MIN_M) & (depth_m < DEPTH_MAX_M)
    fx, fy, cx, cy = _intrinsics_from_info(info_msg)
    points, _, _ = _backproject(
        depth_m, valid, fx, fy, cx, cy, step=max(1, sample_step)
    )
    if points.shape[0] < 200:
        raise RuntimeError(
            f'too few valid depth points after sampling: {points.shape[0]}'
        )

    rng = np.random.default_rng(seed)
    normal, d, sample_mask, backend = _ransac_plane(
        points,
        distance_threshold=distance_threshold,
        iterations=ransac_iterations,
        rng=rng,
    )
    normal, d = _orient_ground_normal(normal, d)
    angles = plane_angles(normal)

    h, w = depth_m.shape
    uu, vv = np.meshgrid(np.arange(w), np.arange(h))
    z = depth_m
    x = (uu.astype(np.float64) - cx) * z / fx
    y = (vv.astype(np.float64) - cy) * z / fy
    dist = np.abs(normal[0] * x + normal[1] * y + normal[2] * z + d)
    ground = valid & (dist <= distance_threshold)
    inlier_ratio = float(np.count_nonzero(ground)) / max(
        float(np.count_nonzero(valid)), 1.0
    )

    cv2.imwrite(str(output_dir / 'rgb.png'), bgr)
    cv2.imwrite(str(output_dir / 'depth_color.png'), _depth_color(depth_m, valid))
    overlay = bgr.copy()
    green = np.zeros_like(bgr)
    green[:, :] = (0, 200, 0)
    overlay[ground] = (0.45 * green[ground] + 0.55 * overlay[ground]).astype(np.uint8)
    cv2.imwrite(str(output_dir / 'ground_mask_overlay.png'), overlay)
    cv2.imwrite(str(output_dir / 'ground_depth_color.png'), _depth_color(depth_m, ground))

    _, xs_s, ys_s = _backproject(
        depth_m, valid, fx, fy, cx, cy, step=max(1, sample_step)
    )
    cloud_cols = bgr[ys_s, xs_s][:, ::-1]
    _write_ply(output_dir / 'cloud.ply', points, cloud_cols)

    gy, gx = np.where(ground)
    ply_step = max(1, int(math.sqrt(max(len(gx), 1) / 200_000)))
    keep = ((gx % ply_step) == 0) & ((gy % ply_step) == 0)
    gx = gx[keep]
    gy = gy[keep]
    gz = depth_m[gy, gx]
    gpts = np.stack(
        [
            (gx.astype(np.float64) - cx) * gz / fx,
            (gy.astype(np.float64) - cy) * gz / fy,
            gz,
        ],
        axis=1,
    )
    gcols = bgr[gy, gx][:, ::-1]
    _write_ply(output_dir / 'ground.ply', gpts, gcols)

    z_m = float(abs(d))
    summary: Dict[str, Any] = {
        'status': 'ok',
        'output_dir': str(output_dir),
        'frame': 'camera optical: +X right, +Y down, +Z forward',
        'image_size': [int(w), int(h)],
        'intrinsics': {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy},
        'plane': {
            'normal': [float(normal[0]), float(normal[1]), float(normal[2])],
            'd': float(d),
            'equation': 'n·x + d = 0 (camera optical frame)',
            'origin_distance_m': z_m,
            **angles,
        },
        'angles': angles,
        'note': (
            'pitch_down_from_horizontal_deg = atan2(nz, ny); positive looks downward'
        ),
        'ransac': {
            'backend': backend,
            'distance_threshold_m': distance_threshold,
            'iterations': ransac_iterations,
            'sample_step': sample_step,
            'sampled_points': int(points.shape[0]),
            'sampled_inliers': int(np.count_nonzero(sample_mask)),
        },
        'counts': {
            'valid_depth_pixels': int(np.count_nonzero(valid)),
            'ground_pixels': int(np.count_nonzero(ground)),
            'inlier_ratio_of_valid': inlier_ratio,
        },
        'files': [
            'rgb.png',
            'depth_color.png',
            'ground_mask_overlay.png',
            'ground_depth_color.png',
            'cloud.ply',
            'ground.ply',
            'summary.json',
            'mount_estimate.json',
        ],
    }
    (output_dir / 'summary.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8'
    )

    mount = {
        'z_m': z_m,
        'origin_distance_m': z_m,
        'pitch_down_from_horizontal_deg': angles['pitch_down_from_horizontal_deg'],
        'roll_from_horizontal_deg': angles['roll_from_horizontal_deg'],
        'tilt_from_optical_down_deg': angles['tilt_from_optical_down_deg'],
        'look_axis_vs_plane_deg': angles['look_axis_vs_plane_deg'],
        'inlier_ratio_of_valid': inlier_ratio,
        'plane_normal': [float(normal[0]), float(normal[1]), float(normal[2])],
        'plane_d': float(d),
        'note': (
            'Estimate only; does not write URDF/TF. z_m is camera optical origin '
            'height above fitted ground plane.'
        ),
        'output_dir': str(output_dir),
    }
    (output_dir / 'mount_estimate.json').write_text(
        json.dumps(mount, indent=2, ensure_ascii=False) + '\n', encoding='utf-8'
    )
    return summary


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            'Capture one RGB-D frame, fit largest plane as ground, '
            'estimate mount z/pitch and save viz'
        )
    )
    parser.add_argument('--rgb-topic', default=DEFAULT_RGB)
    parser.add_argument('--depth-topic', default=DEFAULT_DEPTH)
    parser.add_argument('--camera-info-topic', default=DEFAULT_INFO)
    parser.add_argument(
        '--output-dir',
        default='',
        help='default: ~/ros2_ws/maps/ground_plane_calib/<timestamp>',
    )
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--distance-threshold', type=float, default=0.02)
    parser.add_argument('--ransac-iterations', type=int, default=500)
    parser.add_argument('--sample-step', type=int, default=2)
    parser.add_argument(
        '--launch-camera',
        action='store_true',
        help='start camera command for this capture, then stop it',
    )
    parser.add_argument(
        '--camera-cmd',
        default=os.environ.get('REAL_CAMERA_CMD', DEFAULT_CAMERA_CMD),
    )
    parser.add_argument(
        '--camera-warmup',
        type=float,
        default=5.0,
        help='seconds to wait after launching camera before capturing',
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    if args.output_dir:
        output_dir = Path(args.output_dir).expanduser().resolve()
    else:
        output_dir = (
            Path.home() / 'ros2_ws' / 'maps' / 'ground_plane_calib' / stamp
        ).resolve()

    camera_proc: Optional[subprocess.Popen] = None
    try:
        if args.launch_camera:
            camera_proc = _start_camera(args.camera_cmd)
            warmup = max(0.0, float(args.camera_warmup))
            print(
                f'[ground_plane_mount_calib] waiting {warmup:.1f}s for camera topics…',
                flush=True,
            )
            time.sleep(warmup)

        rgb_msg, depth_msg, info_msg = _capture_synced_frame(
            args.rgb_topic,
            args.depth_topic,
            args.camera_info_topic,
            float(args.timeout),
        )
        summary = process_frame(
            rgb_msg,
            depth_msg,
            info_msg,
            output_dir=output_dir,
            distance_threshold=float(args.distance_threshold),
            ransac_iterations=int(args.ransac_iterations),
            sample_step=int(args.sample_step),
        )
        mount_path = output_dir / 'mount_estimate.json'
        mount = json.loads(mount_path.read_text(encoding='utf-8'))
        print(f'\n[ground_plane_mount_calib] wrote: {output_dir}', flush=True)
        print(
            '  z_m={origin_distance_m:.4f}  pitch_down={pitch_down_from_horizontal_deg:.2f}°  '
            'roll={roll_from_horizontal_deg:.2f}°  inlier={inlier_ratio_of_valid:.3f}'.format(
                **{
                    'origin_distance_m': mount['origin_distance_m'],
                    'pitch_down_from_horizontal_deg': mount[
                        'pitch_down_from_horizontal_deg'
                    ],
                    'roll_from_horizontal_deg': mount['roll_from_horizontal_deg'],
                    'inlier_ratio_of_valid': mount['inlier_ratio_of_valid'],
                }
            ),
            flush=True,
        )
        print(f'  mount_estimate.json + summary.json ready', flush=True)
        _ = summary
        return 0
    except Exception as error:  # noqa: BLE001
        print(f'[ground_plane_mount_calib] FAIL: {error}', file=sys.stderr, flush=True)
        return 1
    finally:
        _stop_camera(camera_proc)


if __name__ == '__main__':
    raise SystemExit(main())
