"""Mode 48.1 pure local lidar geometry, extracted without algorithm changes.

No ROS or hardware I/O. Coordinates: robot x forward, y left, yaw CCW.
Missing lidar returns never constitute evidence of free space at an endpoint.
"""
from dataclasses import dataclass
import math
import time
from typing import Optional

import numpy as np
from washbot_decision.vehicle_side_config import CONFIG as SIDE_CONFIG


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def line_heading(angle):
    """Unoriented line: choose the tangent nearest the robot's forward axis."""
    return (angle+math.pi/2) % math.pi-math.pi/2


def clip(x, lo, hi):
    return max(lo, min(hi, x))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    v: float = 0.0
    w: float = 0.0

    def world(self, p):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([self.x + c*p[0] - s*p[1],
                         self.y + s*p[0] + c*p[1]])


@dataclass
class GeometryConfig:
    """Perception calibration and sensor leases; no motion execution parameters."""
    development_mode: bool = False
    target: float = SIDE_CONFIG['target']
    lidar_x: float = 0.
    lidar_y: float = .1515
    lidar_yaw: float = math.pi/2
    fit_rear: float = .30
    fit_front: float = .40
    fit_max_distance: float = 1.
    line_join_gap: float = .06
    line_min_points: int = 8
    line_threshold: float = .012
    line_min_ratio: float = .65
    line_min_span: float = .15
    line_max_angle: float = math.radians(60)
    heading_window_center: float = .05
    heading_window_half_width: float = .02
    heading_window_min_points: int = 3
    heading_observation_period_s: float = 2.
    heading_freshness_s: float = 4.
    edge_front: float = .90
    edge_forward_min: float = .025
    edge_entry_tolerance_m: float = .05
    edge_alignment_tolerance: float = .008
    edge_reappearance_length: float = .35
    edge_clear_length: float = .10
    edge_world_tolerance: float = .025
    edge_frames: int = 3
    edge_min_advance: float = .015
    free_margin: float = .04
    collision_distance: float = .08
    new_face_min_span_m: float = .05
    pose_sync_tolerance: float = .08
    scan_timeout: float = .30
    odom_timeout: float = .20
    allow_timeout: float = .35
    link_timeout: float = .25


@dataclass
class Scan:
    stamp: int  # original ROS header nanoseconds, never timer tick count
    angle_min: float
    increment: float
    ranges: np.ndarray
    range_min: float
    range_max: float


@dataclass
class Fit:
    distance: float
    tangent: float  # local forward tangent relative to robot x
    normal: np.ndarray
    points: np.ndarray
    rms: float
    ratio: float
    span: float
    endpoint: Optional[np.ndarray] = None  # lidar origin, robot-aligned axes
    heading_stamp: int = 0
    heading_valid: bool = True
    heading_age: float = 0.0
    heading_frozen: bool = False


@dataclass
class Observation:
    stamp: int
    received: float
    pose: Pose  # odometry interpolated at scan timestamp
    fit: Optional[Fit]
    collision: bool
    valid: bool
    distance: Optional[float] = None  # fresh lightweight distance, independent of heading
    lateral_valid: Optional[bool] = None
    heading_valid: Optional[bool] = None
    edge_valid: Optional[bool] = None
    reacquire_pending: bool = False
    generation: Optional[int] = None
    segment_span: float = 0.0  # Measured fresh continuous local support, never inferred from heading.

    def __post_init__(self):
        if self.distance is None and self.fit is not None:
            self.distance = self.fit.distance
        if self.lateral_valid is None:
            self.lateral_valid = bool(self.valid and not self.collision and self.distance is not None
                                      and math.isfinite(self.distance) and self.distance > 0)
        if self.heading_valid is None:
            self.heading_valid = bool(self.valid and not self.collision and self.fit and self.fit.heading_valid)
        if self.edge_valid is None:
            self.edge_valid = bool(self.valid and not self.collision and self.fit and self.fit.endpoint is not None
                                   and np.all(np.isfinite(self.fit.endpoint)))


class Freshness:
    """Receipt leases; duplicate/backward stamps do not renew sensor leases."""
    def __init__(self):
        self.received = {}
        self.stamps = {}

    def touch(self, name, now, stamp=None):
        if stamp is not None:
            if stamp <= 0 or stamp <= self.stamps.get(name, 0):
                return False
            self.stamps[name] = stamp
        self.received[name] = now
        return True

    def stale(self, now, cfg):
        for name in ('scan', 'odom', 'allow', 'link'):
            age = now - self.received.get(name, -math.inf)
            if age < 0 or age > getattr(cfg, name + '_timeout'):
                return name + '_stale'
        return ''


def scan_points(scan, cfg):
    angles = scan.angle_min + np.arange(len(scan.ranges))*scan.increment
    valid = (np.isfinite(scan.ranges) & (scan.ranges >= scan.range_min)
             & (scan.ranges <= scan.range_max) & (scan.ranges > 0))
    indices = np.nonzero(valid)[0]
    a = angles[valid] + cfg.lidar_yaw
    r = scan.ranges[valid]
    return np.column_stack((r*np.cos(a), r*np.sin(a))), indices


def _continuous_groups(points, indices, gap):
    if not len(points):
        return []
    splits = np.nonzero((np.linalg.norm(np.diff(points, axis=0), axis=1) > gap)
                        | (np.diff(indices) != 1))[0] + 1
    return np.split(np.arange(len(points)), splits)


def local_segment(scan, cfg, points_indices=None):
    """Nearest continuous surface around the lidar's lateral origin; no model search."""
    points, indices = points_indices if points_indices is not None else scan_points(scan, cfg)
    roi = ((points[:, 0] >= -cfg.fit_rear) & (points[:, 0] <= cfg.fit_front)
           & (points[:, 1] > .02) & (points[:, 1] <= cfg.fit_max_distance))
    p, ix = points[roi], indices[roi]
    candidates = []
    for group in _continuous_groups(p, ix, cfg.line_join_gap):
        q = p[group]
        near = q[np.abs(q[:, 0]) <= .10]
        if len(near) < cfg.line_min_points:
            continue
        candidates.append((float(np.median(near[:, 1])), q))
    return min(candidates, key=lambda item: item[0])[1] if candidates else None


def estimate_heading(q, cfg):
    """Two small local coordinate-median windows and one atan2; no RANSAC/TLS/SVD."""
    if q is None:
        return None
    center, half = cfg.heading_window_center, cfg.heading_window_half_width
    back = q[np.abs(q[:, 0]+center) <= half]
    front = q[np.abs(q[:, 0]-center) <= half]
    if min(len(back), len(front)) < cfg.heading_window_min_points:
        return None
    delta = np.median(front, axis=0)-np.median(back, axis=0)
    theta = line_heading(math.atan2(float(delta[1]), float(delta[0])))
    return theta if np.linalg.norm(delta) > .001 and abs(theta) <= cfg.line_max_angle else None


def fit_local(scan, cfg, tangent=None, segment=None, points_indices=None, include_endpoint=True):
    """Lightweight local distance/support; optional odom-compensated cached direction."""
    points_indices = points_indices if points_indices is not None else scan_points(scan, cfg)
    points, _ = points_indices
    q = segment if segment is not None else local_segment(scan, cfg, points_indices)
    if q is None:
        return None
    theta = estimate_heading(q, cfg) if tangent is None else tangent
    if theta is None:
        return None
    normal = np.array([-math.sin(theta), math.cos(theta)])
    tangent_vector = np.array([math.cos(theta), math.sin(theta)])
    near = q[np.abs(q[:, 0]) <= .10]
    # Median projected distance is robust and keeps the distance-adjust normal convention.
    d = float(np.median(near @ normal))
    local_residual = np.abs(near @ normal-d)
    ratio = float(np.mean(local_residual <= cfg.line_threshold))
    inside = q[np.abs(q @ normal-d) <= cfg.line_threshold]
    if d <= 0 or ratio < cfg.line_min_ratio or len(inside) < cfg.line_min_points:
        return None
    span = float(np.ptp(inside @ tangent_vector))
    if span < cfg.line_min_span:
        return None
    rms = float(np.sqrt(np.mean((inside @ normal-d)**2)))
    result = Fit(d, theta, normal, inside, rms, ratio, span, heading_stamp=scan.stamp)
    if include_endpoint:
        result.endpoint = terminal_endpoint(scan, cfg, result, points, points_indices[1])
    return result


def edge_from_raw_scan(scan, cfg, tangent, distance, allow_without_lateral=False):
    """Independent EDGE path: start from raw ranges/beam indices, never heading ROI arrays."""
    points, indices = scan_points(scan, cfg)
    normal = np.array([-math.sin(tangent), math.cos(tangent)])
    direction = np.array([math.cos(tangent), math.sin(tangent)])
    if distance is None or not math.isfinite(distance):
        if not allow_without_lateral:
            return None
        # Current raw support may remain ahead even when the near lateral window is empty.
        # Keep original beam adjacency and all terminal/free-space checks below.
        roi = ((points[:, 0] >= -cfg.fit_rear) & (points[:, 0] <= cfg.edge_front)
               & (points@normal > .02) & (points@normal <= cfg.fit_max_distance))
        raw, beams = points[roi], indices[roi]
        groups = [raw[g] for g in _continuous_groups(raw, beams, cfg.line_join_gap)
                  if len(g) >= cfg.line_min_points]
        if not groups:
            return None
        support = min(groups, key=lambda q: float(np.median(q@normal)))
        distance = float(np.median(support@normal))
    on_face = ((np.abs(points@normal-distance) <= cfg.line_threshold)
               & (points[:, 0] >= -cfg.fit_rear) & (points[:, 0] <= cfg.edge_front))
    face, beams = points[on_face], indices[on_face]
    candidates = []
    for group in _continuous_groups(face, beams, cfg.line_join_gap):
        support = face[group]
        if (len(support) >= cfg.line_min_points if allow_without_lateral
                else np.sum(np.abs(support[:, 0]) <= .10) >= cfg.line_min_points):
            candidates.append(support)
    if not candidates:
        return None
    support = max(candidates, key=len)
    span = float(np.ptp(support@direction))
    fit = Fit(distance, tangent, normal, support, 0., 1., span)
    fit.endpoint = terminal_endpoint(scan, cfg, fit, points, indices)
    return fit


def terminal_endpoint(scan, cfg, fit, points, indices=None):
    """Require finite rays beyond the expected surface, not NaN/Inf or occlusion.

    Search also beyond the first 10 cm to reject visible wheel-arch gaps.
    Unobservable continuation (FOV limit, occlusion, missing returns) is unknown.
    """
    t = np.array([math.cos(fit.tangent), math.sin(fit.tangent)])
    u = points @ t
    if indices is None:
        _, indices = scan_points(scan, cfg)
    on_line = (np.abs(points@fit.normal-fit.distance) <= 2*cfg.line_threshold)
    values = np.sort(u[on_line & (points[:, 0] <= cfg.edge_front)])
    if not len(values):
        return None
    end = float(np.max(fit.points @ t))
    last_index = int(indices[np.argmin(np.abs(u-end))])
    candidates = np.flatnonzero(on_line & (points[:, 0] <= cfg.edge_front) & (u > end))
    for j in candidates[np.argsort(u[candidates])]:
        val = float(u[j])
        if val-end > cfg.line_join_gap:
            break
        if abs(int(indices[j])-last_index) != 1:
            break
        end = float(val)
        last_index = int(indices[j])
    # A bend leaving the saved tangent's tolerance is not a terminal endpoint.
    # Inspect raw neighboring beams, including points excluded by the line mask.
    end_point = points[np.argmin(np.abs(indices-last_index))]
    neighbors = (np.abs(indices-last_index) <= 3) & (u > end+1e-6)
    if np.any(np.linalg.norm(points[neighbors]-end_point, axis=1) <= cfg.line_join_gap):
        return None
    endpoint = t*end + fit.normal*fit.distance
    # Keep observing a previously confirmed edge all the way to side alignment.
    # The stricter forward-only admission rule belongs to _edge_update().
    entry_tolerance = cfg.edge_entry_tolerance_m if cfg.development_mode else cfg.edge_alignment_tolerance
    if endpoint[0] < -entry_tolerance:
        return None
    # A nearby reappearing surface invalidates a wheel-arch/concavity candidate.
    if np.any((values > end + cfg.line_join_gap)
              & (values <= end + cfg.edge_reappearance_length)):
        return None
    beam_indices = set()
    clear = 0
    samples = np.linspace(.015, cfg.edge_clear_length + .015, 12)
    for advance in samples:
        target = endpoint + advance*t
        angle = wrap(math.atan2(target[1], target[0]) - cfg.lidar_yaw)
        i = int(round((angle-scan.angle_min)/scan.increment))
        if i < 0 or i >= len(scan.ranges):
            return None
        beam_indices.add(i)
        r = float(scan.ranges[i])
        if (math.isfinite(r) and scan.range_min <= r <= scan.range_max
                and r > np.linalg.norm(target) + cfg.free_margin):
            clear += 1
    if len(beam_indices) < 4 or clear != len(samples):
        return None
    # Every intervening original ray must prove free space, not only the sampled rays.
    for i in range(min(beam_indices), max(beam_indices)+1):
        angle = scan.angle_min+i*scan.increment+cfg.lidar_yaw
        projection = float(np.array([math.cos(angle), math.sin(angle)]) @ fit.normal)
        r = float(scan.ranges[i])
        if (projection <= 0 or not math.isfinite(r) or not scan.range_min <= r <= scan.range_max
                or r <= fit.distance/projection+cfg.free_margin):
            return None
    return endpoint


def observe(scan, pose, now, cfg):
    points, _ = scan_points(scan, cfg)
    collision = bool(len(points) and np.any(np.linalg.norm(points, axis=1)
                                            < cfg.collision_distance))
    valid = len(points) >= cfg.line_min_points
    return Observation(scan.stamp, now, pose, fit_local(scan, cfg) if valid else None,
                       collision, valid)


