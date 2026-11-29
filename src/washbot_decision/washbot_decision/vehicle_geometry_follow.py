"""Mode 48.1 only: local lidar geometry and odometry-executed manoeuvres.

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


@dataclass(frozen=True)
class AdjustPlan:
    generation: int
    face_heading: float
    move_heading: float
    move_distance: float
    created_scan_stamp: int
    created_odom_pose: Pose
    adjust_delta: float
    adjust_alpha: float
    heading_source: str


@dataclass
class GeometryConfig:
    development_mode: bool = False
    edge_revalidate_tolerance_m: float = 0.05
    edge_entry_tolerance_m: float = 0.05
    development_corner_distance_margin_m: float = 0.005
    corner_lateral_min_m: float = SIDE_CONFIG['corner_min']
    corner_lateral_max_m: float = SIDE_CONFIG['corner_max']
    heading_pending_max_travel_m: float = 0.20
    heading_pending_max_time_s: float = 8.0
    closing_max_travel_m: float = 1.5
    closing_max_time_s: float = 60.0
    rearm_failure_timeout_s: float = 5.0
    startup_sync_failure_timeout_s: float = 10.0
    new_face_min_span_m: float = 0.05
    new_face_confirm_scans: int = 2
    development_finish_position_tolerance: float = 0.50
    development_finish_corner_yaw_tolerance: float = math.radians(30)
    band_min: float = SIDE_CONFIG['allowed_min']
    band_max: float = SIDE_CONFIG['allowed_max']
    target: float = SIDE_CONFIG['target']
    distance_trigger_min_m: float = SIDE_CONFIG['trigger_low']
    distance_trigger_max_m: float = SIDE_CONFIG['trigger_high']
    distance_trigger_scans: int = 2
    heading_distance_guard_m: float = 0.005
    edge_adjust_clearance: float = 0.05
    finish_position_tolerance: float = 0.30
    finish_corner_yaw_tolerance: float = math.radians(8)
    follow_speed: float = 0.025
    move_speed: float = 0.020
    arc_speed: float = 0.020
    adjust_forward: float = SIDE_CONFIG['adjust_forward']
    max_adjust_attempts: int = 2  # first attempt plus one retry
    max_adjust_delta: float = 0.35
    max_adjust_angle: float = math.radians(65)
    heading_limit: float = math.radians(5)
    heading_deadband: float = math.radians(5)
    heading_step: float = math.radians(2)
    heading_observation_period_s: float = 2.0
    heading_freshness_s: float = 4.0
    heading_window_center: float = 0.05
    heading_window_half_width: float = 0.02
    heading_window_min_points: int = 3
    heading_gain: float = 1.0
    max_omega: float = 0.12
    turn_tolerance: float = math.radians(1)
    move_tolerance: float = 0.005
    cross_track_limit: float = 0.025
    stop_dwell: float = 0.30
    stopped_v: float = 0.005
    stopped_w: float = 0.015
    fit_timeout: float = 3.0
    turn_stall_detect_s: float = 2.0
    turn_stall_min_error_deg: float = 5.0
    turn_stall_min_yaw_progress_deg: float = 1.0
    action_timeout: float = 40.0
    arc_timeout: float = 45.0
    arc_angle: float = math.pi / 2
    arc_yaw_tolerance: float = math.radians(0.5)
    base_radius: float = 0.20
    arc_tracking_tolerance: float = 0.025
    edge_alignment_tolerance: float = 0.008
    edge_frames: int = 3
    edge_world_tolerance: float = 0.025
    edge_min_advance: float = 0.015
    edge_forward_min: float = 0.025
    edge_clear_length: float = 0.10
    edge_reappearance_length: float = 0.35
    edge_timeout: float = 40.0
    line_threshold: float = 0.012
    line_min_points: int = 8
    line_min_span: float = 0.15
    line_min_ratio: float = 0.65
    line_max_rms: float = 0.012
    line_max_angle: float = math.radians(60)
    line_join_gap: float = 0.06
    fit_rear: float = 0.30
    fit_front: float = 0.40
    edge_front: float = 0.90
    fit_max_distance: float = 1.0
    free_margin: float = 0.04
    collision_distance: float = 0.08
    lidar_x: float = 0.0
    lidar_y: float = 0.1515  # existing URDF; not silently replaced by base_radius
    lidar_yaw: float = math.pi / 2
    scan_timeout: float = 0.30
    odom_timeout: float = 0.20
    allow_timeout: float = 0.35
    link_timeout: float = 0.25
    pose_sync_tolerance: float = 0.08

    def validate(self):
        for name in ('turn_stall_detect_s', 'turn_stall_min_error_deg', 'turn_stall_min_yaw_progress_deg', 'heading_pending_max_travel_m', 'heading_pending_max_time_s',
                     'closing_max_travel_m', 'closing_max_time_s', 'rearm_failure_timeout_s',
                     'startup_sync_failure_timeout_s', 'new_face_min_span_m'):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError('invalid bounded development parameter: '+name)
        if type(self.new_face_confirm_scans) is not int or self.new_face_confirm_scans < 2:
            raise ValueError('new_face_confirm_scans must be >=2')
        for name, value in vars(self).items():
            if not math.isfinite(value):
                raise ValueError('nonfinite parameter: ' + name)
        if (type(self.development_mode) is not bool
                or not 0 < self.edge_revalidate_tolerance_m <= .05
                or not 0 < self.edge_entry_tolerance_m <= .05
                or not 0 <= self.development_corner_distance_margin_m <= .005
                or not 0 < self.development_finish_position_tolerance <= .5
                or not 0 < self.development_finish_corner_yaw_tolerance <= math.radians(30)):
            raise ValueError('invalid development geometry tolerances')
        if not (0 < self.band_min < self.target < self.band_max):
            raise ValueError('invalid distance band')
        if not (math.isfinite(self.corner_lateral_min_m) and math.isfinite(self.corner_lateral_max_m)
                and 0 < self.corner_lateral_min_m <= self.band_min
                and self.band_max <= self.corner_lateral_max_m):
            raise ValueError('invalid development corner lateral limits')
        if (not 0 < self.distance_trigger_min_m <= self.band_min
                or not self.band_max <= self.distance_trigger_max_m <= SIDE_CONFIG['trigger_high']
                or type(self.distance_trigger_scans) is not int or self.distance_trigger_scans < 2
                or not 0 <= self.heading_distance_guard_m <= .02 or self.edge_adjust_clearance < .02
                or not 0 < self.finish_position_tolerance <= .5
                or not 0 < self.finish_corner_yaw_tolerance <= math.radians(15)):
            raise ValueError('invalid hysteresis/edge-clearance/completion parameters')
        if any(abs(a-b) > 1e-9 for a, b in zip(
                (self.band_min, self.band_max, self.target, self.base_radius),
                (SIDE_CONFIG['allowed_min'], SIDE_CONFIG['allowed_max'], SIDE_CONFIG['target'], .20))):
            raise ValueError('48.1 requires configured vehicle-side band and target, 20cm base radius')
        if self.heading_limit <= 0 or self.heading_limit > math.radians(5) + 1e-9:
            raise ValueError('FOLLOW heading correction must be <= 5 degrees')
        for name in ('follow_speed', 'move_speed', 'arc_speed', 'adjust_forward',
                     'max_omega', 'stop_dwell', 'fit_timeout', 'action_timeout',
                     'scan_timeout', 'odom_timeout', 'allow_timeout', 'link_timeout',
                     'line_threshold', 'line_min_span', 'line_join_gap',
                     'edge_world_tolerance', 'pose_sync_tolerance'):
            if getattr(self, name) <= 0:
                raise ValueError('nonpositive parameter: ' + name)
        if not (0 < self.follow_speed <= .05 and 0 < self.move_speed <= .05
                and 0 < self.arc_speed <= .05):
            raise ValueError('48.1 software speed ceiling is 0.05 m/s')
        if not 1 <= self.max_adjust_attempts <= 2 or self.edge_frames < 3 or self.line_min_points < 3:
            raise ValueError('invalid confirmation counts')
        if self.edge_clear_length < .10 or not 0 < self.line_min_ratio <= 1:
            raise ValueError('invalid fit/endpoint criteria')
        if abs(self.arc_angle - math.pi/2) > 1e-9 or abs(self.lidar_y-.1515) > 1e-9:
            raise ValueError('48.1 requires CCW 90 degrees and URDF lidar_y=0.1515 m')
        if not (0 < self.heading_window_half_width < self.heading_window_center
                and self.heading_window_center+self.heading_window_half_width < min(self.fit_rear, self.fit_front)
                and self.heading_window_min_points >= 3):
            raise ValueError('invalid local heading windows')
        if (abs(self.heading_deadband-math.radians(5)) > 1e-9
                or not 0 < self.heading_step <= self.heading_limit
                or self.heading_observation_period_s <= 0
                or self.heading_freshness_s <= self.heading_observation_period_s):
            raise ValueError('invalid heading deadband/step/freshness')
        if self.arc_timeout <= self.arc_angle*(self.band_max+self.lidar_y)/self.arc_speed:
            raise ValueError('arc timeout shorter than nominal arc')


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


class LocalScanGeometry:
    """Per-scan safety/distance/edge support, with a time-based FOLLOW heading cache."""
    FOLLOW_STATES = {'FOLLOW', 'EDGE_CANDIDATE', 'EDGE_CONFIRMED', 'APPROACH_EDGE', 'EDGE_STOP'}
    EDGE_STATES = {'EDGE_CANDIDATE', 'EDGE_CONFIRMED', 'APPROACH_EDGE', 'EDGE_STOP'}
    FROZEN_STATES = {'TURN', 'MOVE', 'TURN_BACK', 'CORNER_ARC'}

    def __init__(self, cfg):
        self.cfg = cfg
        self.last_attempt = -math.inf
        self.heading_world = None
        self.heading_time = -math.inf
        self.heading_stamp = 0
        self.last_stamp = 0
        self.last_state = None
        self.last_heading_valid = False
        self.heading_calculation_count = 0
        self.heading_calculation_ms = 0.
        self.back_count = self.front_count = 0
        self.resume_heading_after = -math.inf
        self.frozen_edge_heading = None
        self.frozen_edge_stamp = 0
        self.frozen_edge_time = -math.inf
        self.pre_edge_heading = None

    def clear_heading(self):
        self.heading_world = None
        self.heading_time = -math.inf
        self.heading_stamp = 0
        self.last_attempt = -math.inf
        self.last_heading_valid = False

    def clear_edge_heading(self):
        self.frozen_edge_heading = None
        self.frozen_edge_stamp = 0
        self.frozen_edge_time = -math.inf

    def enter_state(self, old, state, now):
        if state == 'EDGE_CANDIDATE' and old not in self.EDGE_STATES:
            self.pre_edge_heading = (self.heading_world, self.heading_time, self.heading_stamp,
                                     self.last_heading_valid, self.last_attempt)
            if self.heading_world is not None and 0 <= now-self.heading_time <= self.cfg.heading_freshness_s:
                self.frozen_edge_heading = self.heading_world
                self.frozen_edge_stamp = self.heading_stamp
                self.frozen_edge_time = self.heading_time
        elif old in self.EDGE_STATES and state == 'FOLLOW':
            self.clear_edge_heading()
            self.clear_heading()
            if self.cfg.development_mode and self.pre_edge_heading is not None:
                (self.heading_world, self.heading_time, self.heading_stamp,
                 self.last_heading_valid, self.last_attempt) = self.pre_edge_heading
                self.resume_heading_after = -math.inf
            else:
                self.resume_heading_after = now+self.cfg.heading_observation_period_s
                self.last_attempt = now
            self.pre_edge_heading = None
        elif state in ('ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'NEW_FACE_FIT', 'ADJUST_STOP', 'ABORTED', 'COMPLETED'):
            self.clear_heading()
            self.clear_edge_heading()
            self.resume_heading_after = -math.inf
            self.back_count = self.front_count = 0
            self.pre_edge_heading = None
        elif state in self.FROZEN_STATES:
            self.clear_heading()  # CORNER retains its frozen edge heading as history only.
        self.last_state = state

    def observe(self, scan, pose, now, state, controller=None):
        cfg = self.cfg
        generation = controller.observation_generation if controller is not None else None
        if controller is not None:
            controller.perception = self
        if state != self.last_state:
            self.enter_state(self.last_state, state, now)
        points_indices = scan_points(scan, cfg)
        points, _ = points_indices
        valid = len(points) >= cfg.line_min_points
        collision = bool(len(points) and np.any(np.linalg.norm(points, axis=1) < cfg.collision_distance))
        if state == 'NEW_FACE_FIT' and controller is not None and not controller.new_face_scan_ready(scan.stamp, now):
            return Observation(scan.stamp, now, pose, None, collision, valid, generation=generation)
        q = local_segment(scan, cfg, points_indices) if valid else None
        near = q[np.abs(q[:, 0]) <= .10] if q is not None else None
        distance = float(np.median(near[:, 1])) if near is not None and len(near) else None
        self.back_count = int(np.sum(np.abs(q[:, 0]+cfg.heading_window_center) <= cfg.heading_window_half_width)) if q is not None else 0
        self.front_count = int(np.sum(np.abs(q[:, 0]-cfg.heading_window_center) <= cfg.heading_window_half_width)) if q is not None else 0
        if state in self.FROZEN_STATES or state in ('ABORTED', 'COMPLETED'):
            self.last_stamp = max(self.last_stamp, scan.stamp)
            return Observation(scan.stamp, now, pose, None, collision, valid, distance, generation=generation)
        new_scan = scan.stamp > self.last_stamp
        edge_fit = None
        candidate_now = False
        # Fixed ordering: fresh distance -> independent raw EDGE -> heading timer.
        cached = self.frozen_edge_heading if state in self.EDGE_STATES else self.heading_world
        # Even a recently failed heading attempt must not bypass the raw EDGE veto.
        # An expired old direction may veto a new observation, but cannot become a valid frozen cache.
        reliable_reference = cached is not None and (state in self.EDGE_STATES
                             or 0 <= now-self.heading_time <= cfg.heading_freshness_s)
        edge_allowed = (not cfg.development_mode or
                        (reliable_reference and (controller is None or state in self.EDGE_STATES
                                                or controller.effective_edge_enabled(now))))
        if state in self.FOLLOW_STATES and cached is not None and edge_allowed:
            old_tangent = line_heading(cached-pose.yaw)
            if near is not None and len(near):
                normal = np.array([-math.sin(old_tangent), math.cos(old_tangent)])
                distance = float(np.median(near@normal))
            edge_fit = edge_from_raw_scan(scan, cfg, old_tangent, distance,
                                          allow_without_lateral=cfg.development_mode and distance is None)
            candidate_now = bool(edge_fit is not None and edge_fit.endpoint is not None
                                 and edge_fit.endpoint[0] > cfg.edge_forward_min)
            if controller is not None and new_scan and valid and not collision and state in ('FOLLOW', 'EDGE_CANDIDATE'):
                controller._edge_update(Observation(scan.stamp, now, pose, edge_fit, collision, valid, distance), now)
                controller.processed_scan = scan.stamp  # one physical scan, one EDGE vote
                state = controller.state
            elif candidate_now and state == 'FOLLOW':
                self.enter_state(state, 'EDGE_CANDIDATE', now)
                state = 'EDGE_CANDIDATE'
        if controller is not None and generation != controller.observation_generation:
            # Cancellation happened on this scan: preserve restored pre-edge heading,
            # discard this generation, and wait for the next real scan before observing again.
            self.last_stamp = max(self.last_stamp, scan.stamp)
            return Observation(scan.stamp, now, pose, None, collision, valid, distance, generation=generation)
        due = (state not in self.EDGE_STATES and not candidate_now and now >= self.resume_heading_after
               and (state not in self.FOLLOW_STATES or now-self.last_attempt >= cfg.heading_observation_period_s))
        if new_scan and due:
            self.last_attempt = now
            started = time.perf_counter()
            theta = estimate_heading(q, cfg)
            self.heading_calculation_ms = (time.perf_counter()-started)*1000
            self.heading_calculation_count += 1
            self.last_heading_valid = theta is not None
            if theta is not None:
                self.heading_world = wrap(pose.yaw+theta)
                self.heading_time, self.heading_stamp = now, scan.stamp
        self.last_stamp = max(self.last_stamp, scan.stamp)
        self.last_state = state
        fit = None
        frozen = state in self.EDGE_STATES and self.frozen_edge_heading is not None
        reference = self.frozen_edge_heading if frozen else self.heading_world
        age = now-(self.frozen_edge_time if frozen else self.heading_time)
        if q is not None and reference is not None and 0 <= age and (frozen or age <= cfg.heading_freshness_s):
            fit = fit_local(scan, cfg, line_heading(reference-pose.yaw), q, points_indices, include_endpoint=False)
            if fit is not None:
                fit.heading_stamp = self.frozen_edge_stamp if frozen else self.heading_stamp
                fit.heading_valid = frozen or self.last_heading_valid
                fit.heading_age = age
                fit.heading_frozen = frozen
                if state in self.FOLLOW_STATES:
                    fit.endpoint = edge_fit.endpoint if edge_fit is not None else None
                else:
                    edge_fit = edge_from_raw_scan(scan, cfg, fit.tangent, fit.distance)
                    fit.endpoint = edge_fit.endpoint if edge_fit is not None else None
                distance = fit.distance
        if fit is None and edge_fit is not None and state in self.EDGE_STATES:
            fit = edge_fit
            fit.heading_frozen = True
            fit.heading_stamp = self.frozen_edge_stamp
            fit.heading_age = max(0., now-self.frozen_edge_time)
        span = float(np.linalg.norm(q[-1]-q[0])) if q is not None and len(q) else 0.
        return Observation(scan.stamp, now, pose, fit, collision, valid, distance,
                           lateral_valid=distance is not None and math.isfinite(distance) and distance > 0,
                           reacquire_pending=now < self.resume_heading_after, generation=generation,
                           segment_span=span)


class GeometryController:
    """Development input pauses retain the lap; ABORTED still requires start().

    TURN/MOVE/TURN_BACK and ARC use frozen plans plus odometry. New scans can
    stop them for safety but cannot alter their trajectory.
    """
    STOP_STATES = {'INITIAL_FIT', 'ADJUST_STOP', 'FIT_BEFORE', 'ADJUST_STOP_AFTER',
                   'FIT_VERIFY', 'EDGE_STOP', 'NEW_FACE_FIT'}

    def __init__(self, cfg=None):
        self.cfg = cfg or GeometryConfig()
        self.cfg.validate()
        self.state = 'IDLE'
        self.reason = ''
        self.observation = None
        self.last_scan = 0
        self.attempts = 0
        self.endpoint = None
        self.candidate = None
        self.candidate_count = 0
        self.arc_progress = 0.
        self.reference = 0.
        self.since = 0.
        self.stop_since = None
        self.arc_radius = None
        self.follow_heading_stamp = 0
        self.follow_target = None
        self.adjust_plan = None
        self.adjust_plan_generation = 0
        self.distance_outside_count = 0
        self.distance_last_stamp = 0
        self.adjust_edge_endpoint = None
        self.confirmed_corner_count = 0
        self.signed_corner_yaw = 0.
        self.start_xy = None
        self.lap_start_pose = None
        self.lap_generation = 0
        self.perception = None
        self.pending_corner = False
        self.arc_yaw_this_corner = 0.
        self.corner_stop_time = -math.inf
        self.corner_stop_scan_stamp = 0
        self.heading_wait_since = None
        self.observation_generation = 0
        self.observation_floor_stamp = 0
        self.observation_invalidated_at = 0.
        self.completion_armed = False
        self.warning = ''
        self.warning_until = -math.inf
        self.heading_pending_since = None
        self.heading_pending_last_xy = None
        self.heading_pending_travel = 0.
        self.heading_pending_stopped = False
        self.closing_start_time = None
        self.closing_last_xy = None
        self.closing_travel = 0.
        self.new_face_good_scans = 0
        self.new_face_last_stamp = 0
        self.waiting_reason = ''

    def clear_heading_pending(self):
        self.heading_pending_since = None
        self.heading_pending_last_xy = None
        self.heading_pending_travel = 0.
        self.heading_pending_stopped = False

    def effective_edge_enabled(self, now):
        if self.state != 'FOLLOW' or self.completion_armed or self.confirmed_corner_count >= 4:
            return False
        o = self.observation
        if self.heading_pending_stopped and not (o and o.heading_valid and o.fit
                and 0 <= now-o.received <= self.cfg.scan_timeout
                and 0 <= o.fit.heading_age+now-o.received <= self.cfg.heading_freshness_s):
            return False
        if self.perception is not None:
            reliable = (self.perception.heading_world is not None
                        and 0 <= now-self.perception.heading_time <= self.cfg.heading_freshness_s)
        else:
            o = self.observation
            reliable = bool(o and o.heading_valid and o.fit and 0 <= now-o.received <= self.cfg.scan_timeout
                            and 0 <= o.fit.heading_age+now-o.received <= self.cfg.heading_freshness_s)
        return bool(reliable)  # A newly reliable reference releases any pending hold.

    def _pending_heading_command(self, pose, now):
        xy = np.array([pose.x, pose.y])
        if self.heading_pending_since is None:
            self.heading_pending_since = now
        if self.heading_pending_last_xy is not None:
            self.heading_pending_travel += float(np.linalg.norm(xy-self.heading_pending_last_xy))
        self.heading_pending_last_xy = xy
        self.heading_pending_stopped |= (now-self.heading_pending_since >= self.cfg.heading_pending_max_time_s
                                         or self.heading_pending_travel >= self.cfg.heading_pending_max_travel_m)
        self.waiting_reason = 'heading_pending'
        self.warn('heading_invalid', now)
        return (0., 0.) if self.heading_pending_stopped else (self.cfg.follow_speed, 0.)

    def _closing_guard(self, pose, now):
        xy = np.array([pose.x, pose.y])
        if self.closing_start_time is None:
            self.closing_start_time, self.closing_last_xy = now, xy
        if self.closing_last_xy is not None:
            self.closing_travel += float(np.linalg.norm(xy-self.closing_last_xy))
        self.closing_last_xy = xy
        if (now-self.closing_start_time >= self.cfg.closing_max_time_s
                or self.closing_travel >= self.cfg.closing_max_travel_m):
            return self.abort('lap_close_not_reached')
        return None

    def warn(self, reason, now):
        self.warning, self.warning_until = reason, now+2.

    def invalidate_observation(self, now, stamp=None):
        self.observation_floor_stamp = max(self.observation_floor_stamp, self.last_scan, stamp or 0)
        self.observation_generation += 1
        self.observation = None
        self.observation_invalidated_at = now

    def _corner_distance_ok(self, distance):
        lo, hi = ((self.cfg.corner_lateral_min_m, self.cfg.corner_lateral_max_m)
                  if self.cfg.development_mode else (self.cfg.band_min, self.cfg.band_max))
        return (distance is not None and math.isfinite(distance)
                and lo-1e-9 <= distance <= hi+1e-9)

    def _edge_entry_tolerance(self):
        return self.cfg.edge_entry_tolerance_m if self.cfg.development_mode else self.cfg.edge_alignment_tolerance

    @property
    def lap_corner_yaw_total(self):
        return self.signed_corner_yaw

    def reset_distance_debounce(self):
        self.distance_outside_count = 0
        self.distance_last_stamp = self.last_scan

    def clear_edge(self):
        self.endpoint = self.candidate = None
        self.candidate_count = 0
        for name in ('candidate_heading', 'candidate_start', 'edge_heading'):
            if hasattr(self, name):
                delattr(self, name)

    def new_face_scan_ready(self, stamp, received):
        return stamp > self.corner_stop_scan_stamp and received > self.corner_stop_time

    def transition(self, state, now):
        old = self.state
        if state in ('IDLE', 'ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'ADJUST_STOP', 'FOLLOW', 'WAIT_RECOVERY', 'NEW_FACE_FIT', 'ABORTED', 'COMPLETED'):
            self.adjust_plan = None
        self.reset_distance_debounce()
        self.heading_wait_since = None
        self.waiting_reason = ''
        if state in ('ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'NEW_FACE_FIT', 'ABORTED', 'COMPLETED'):
            self.clear_heading_pending()
        if state in ('ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'ABORTED', 'COMPLETED'):
            self.closing_start_time = self.closing_last_xy = None
            self.closing_travel = 0.
        if state == 'NEW_FACE_FIT':
            self.new_face_good_scans = self.new_face_last_stamp = 0
        if state in ('ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'ADJUST_STOP', 'NEW_FACE_FIT', 'ABORTED', 'COMPLETED'):
            self.clear_edge()
        if state in ('ARMED_WAIT_GEOMETRY', 'INITIAL_FIT', 'NEW_FACE_FIT', 'ABORTED', 'COMPLETED'):
            self.invalidate_observation(now)
            self.follow_target = None
            self.follow_heading_stamp = 0
            self.adjust_edge_endpoint = None
            self.arc_radius = None
            for name in ('arc_center', 'arc_d_edge', 'arc_start', 'arc_start_yaw', 'arc_last_yaw', 'arc_start_polar'):
                if hasattr(self, name):
                    delattr(self, name)
            for name in ('face_heading', 'move_heading', 'move_distance', 'move_start'):
                if hasattr(self, name):
                    delattr(self, name)
        if state == 'NEW_FACE_FIT':
            self.attempts = 0
        if state in ('ARMED_WAIT_GEOMETRY', 'ABORTED', 'COMPLETED'):
            self.warning = ''
            self.warning_until = -math.inf
            self.pending_corner = False
            self.arc_yaw_this_corner = 0.
            self.arc_progress = 0.
        if state == 'ARMED_WAIT_GEOMETRY':
            self.completion_armed = False
            self.start_xy = self.lap_start_pose = None
            self.confirmed_corner_count = 0
            self.signed_corner_yaw = 0.
            self.corner_stop_time = -math.inf
            self.corner_stop_scan_stamp = 0
        if self.perception is not None:
            self.perception.enter_state(old, state, now)
        self.state, self.since, self.stop_since = state, now, None
        self.entry_scan = self.last_scan

    def start(self, pose, now):
        self.attempts = 0
        self.endpoint = self.candidate = None
        self.candidate_count = 0
        self.reference = pose.yaw
        self.reason = ''
        self.confirmed_corner_count = 0
        self.signed_corner_yaw = 0.
        self.completion_armed = False
        self.warning = ''
        self.warning_until = -math.inf
        self.start_xy = None
        self.lap_start_pose = None
        self.pending_corner = False
        self.arc_yaw_this_corner = 0.
        self.arc_progress = 0.
        self.corner_stop_time = -math.inf
        self.corner_stop_scan_stamp = 0
        self.adjust_edge_endpoint = None
        self.transition('INITIAL_FIT', now)

    def pause(self, now):
        """Invalidate action observations without resetting the lap transaction."""
        if self.state == 'WAIT_RECOVERY':
            return
        self.pause_previous_state = self.state
        self.pause_since = now
        self.clear_edge()
        self.invalidate_observation(now)
        self.follow_target = None
        self.follow_heading_stamp = 0
        self.adjust_edge_endpoint = None
        self.arc_radius = None
        self.new_face_good_scans = self.new_face_last_stamp = 0
        if self.state != 'NEW_FACE_FIT':
            self.pending_corner = False
            self.arc_yaw_this_corner = self.arc_progress = 0.
        for name in ('face_heading', 'move_heading', 'move_distance', 'move_start',
                     'arc_center', 'arc_d_edge', 'arc_start', 'arc_start_yaw',
                     'arc_last_yaw', 'arc_start_polar'):
            if hasattr(self, name):
                delattr(self, name)
        self.transition('WAIT_RECOVERY', now)
        if self.perception is not None:
            self.perception.clear_heading()
            self.perception.clear_edge_heading()
            self.perception.pre_edge_heading = None

    def resume(self, now):
        if self.state != 'WAIT_RECOVERY':
            return False
        previous = self.pause_previous_state
        if previous == 'NEW_FACE_FIT':
            target = 'NEW_FACE_FIT'
            self.corner_stop_time, self.corner_stop_scan_stamp = now, self.last_scan
        elif previous == 'CORNER_ARC' or previous == 'RECOVERY_EDGE':
            target = 'RECOVERY_EDGE'
        elif previous in ('ADJUST_STOP', 'FIT_BEFORE', 'TURN', 'MOVE', 'TURN_BACK',
                          'ADJUST_STOP_AFTER', 'FIT_VERIFY'):
            target = 'ADJUST_STOP'
        elif previous == 'ARMED_WAIT_GEOMETRY':
            target = 'ARMED_WAIT_GEOMETRY'
        else:
            target = 'INITIAL_FIT'
        # transition(INITIAL_FIT) clears transient budgets; retain lap closure budget.
        closing = self.closing_start_time, self.closing_travel
        heading_budget = (self.heading_pending_since, self.heading_pending_travel,
                          self.heading_pending_stopped)
        lap = (self.confirmed_corner_count, self.signed_corner_yaw, self.lap_start_pose,
               self.start_xy, self.completion_armed)
        self.transition(target, now)
        (self.confirmed_corner_count, self.signed_corner_yaw, self.lap_start_pose,
         self.start_xy, self.completion_armed) = lap
        if closing[0] is not None:
            self.closing_start_time = closing[0] + now-self.pause_since
            self.closing_travel = closing[1]
            self.closing_last_xy = None
        if heading_budget[0] is not None:
            self.heading_pending_since = heading_budget[0] + now-self.pause_since
            self.heading_pending_travel = heading_budget[1]
            self.heading_pending_stopped = heading_budget[2]
            self.heading_pending_last_xy = None
        self.invalidate_observation(now)
        self.recovery_edge_count = 0
        self.processed_scan = self.last_scan
        return True

    def abort(self, reason):
        self.transition('ABORTED', self.since)
        self.reason = reason
        return 0., 0.

    def update_scan(self, observation):
        if (observation.stamp <= max(self.last_scan, self.observation_floor_stamp)
                or observation.generation is not None and observation.generation != self.observation_generation):
            return False
        if self.state == 'NEW_FACE_FIT' and not self.new_face_scan_ready(observation.stamp, observation.received):
            return False
        self.observation = observation
        observation.generation = self.observation_generation
        self.last_scan = observation.stamp
        return True

    def _stopped(self, pose, now):
        if abs(pose.v) > self.cfg.stopped_v or abs(pose.w) > self.cfg.stopped_w:
            self.stop_since = None
            return False
        if self.stop_since is None:
            self.stop_since = now
        return now-self.stop_since >= self.cfg.stop_dwell

    def _fit_after_stop(self, pose, now, allow_lateral_plan=False):
        if not self._stopped(pose, now):
            return None
        o = self.observation
        if o is None or o.stamp <= self.entry_scan or o.received <= self.stop_since+self.cfg.stop_dwell:
            return None
        if not o.lateral_valid:
            return None
        if not o.heading_valid:
            if not allow_lateral_plan:
                return None
            # Development adjustment fallback: current scan-aligned odom yaw is
            # the provisional parallel direction, never an old face/EDGE heading.
            self.warn('distance_adjust_using_odom_heading', now)
            return Fit(o.distance, 0., np.array([0., 1.]), np.empty((0, 2)),
                       0., 0., 0., heading_valid=False)
        if o.fit is not None and not o.fit.heading_valid and self.state != 'EDGE_STOP':
            return None
        return o.fit

    def _enter_follow(self, fit, pose_at_scan, now):
        # Each new observation permits only a small relative correction.
        self.reference = pose_at_scan.yaw
        self.follow_heading_stamp = 0
        self.follow_target = pose_at_scan.yaw
        if self.lap_start_pose is None:
            self.lap_start_pose = Pose(pose_at_scan.x, pose_at_scan.y, pose_at_scan.yaw)
            self.start_xy = np.array([pose_at_scan.x, pose_at_scan.y])
            self.confirmed_corner_count = 0
            self.signed_corner_yaw = 0.
            self.lap_generation += 1
        self.distance_outside_count = 0
        self.distance_last_stamp = 0
        self.adjust_edge_endpoint = None
        self.attempts = 0
        self.clear_edge()
        self.processed_scan = self.last_scan
        self.transition('FOLLOW', now)
        self.invalidate_observation(now)

    def _fit_result(self, fit, pose_at_scan, now):
        if self.state == 'NEW_FACE_FIT' and self.pending_corner:
            self.confirmed_corner_count += 1
            self.signed_corner_yaw += self.arc_yaw_this_corner
            self.pending_corner = False
            self.arc_yaw_this_corner = 0.
            self.completion_armed = self.confirmed_corner_count == 4
        if self.cfg.band_min <= fit.distance <= self.cfg.band_max:
            self._enter_follow(fit, pose_at_scan, now)
        elif self.attempts >= self.cfg.max_adjust_attempts:
            self.abort('distance_adjust_retries_exhausted')
        else:
            self.transition('ADJUST_STOP', now)

    def _plan_adjust(self, fit, scan_pose, pose, now):
        endpoint = self.adjust_edge_endpoint
        if endpoint is None and fit.endpoint is not None:
            endpoint = scan_pose.world(fit.endpoint + np.array([self.cfg.lidar_x, self.cfg.lidar_y]))
        if endpoint is not None:
            direction = scan_pose.yaw+fit.tangent
            available = float((endpoint-np.array([pose.x, pose.y])) @ np.array([math.cos(direction), math.sin(direction)]))
            if available < self.cfg.adjust_forward+self.cfg.edge_adjust_clearance:
                return self.abort('edge_adjust_insufficient_clearance')
        delta = fit.distance - self.cfg.target
        alpha = math.atan2(abs(delta), self.cfg.adjust_forward)
        if abs(delta) > self.cfg.max_adjust_delta or alpha > self.cfg.max_adjust_angle:
            return self.abort('adjust_geometry_out_of_bounds')
        self.attempts += 1
        self.face_heading = wrap(scan_pose.yaw + fit.tangent)
        self.move_heading = wrap(self.face_heading + math.copysign(alpha, delta))
        self.move_distance = math.hypot(self.cfg.adjust_forward, delta)
        self.adjust_plan_generation += 1
        self.adjust_plan = AdjustPlan(
            self.adjust_plan_generation, self.face_heading, self.move_heading,
            self.move_distance, self.last_scan, pose, delta, math.copysign(alpha, delta),
            'SURFACE' if fit.heading_valid else 'ODOM FALLBACK')
        self.transition('TURN', now)
        return 0., 0.

    def _turn(self, target, pose, next_state, now):
        error = wrap(target-pose.yaw)
        if abs(error) <= self.cfg.turn_tolerance:
            self.transition(next_state, now)
            if next_state == 'MOVE':
                self.move_start = np.array([pose.x, pose.y])
            return 0., 0.
        return 0., clip(self.cfg.heading_gain*error, -self.cfg.max_omega, self.cfg.max_omega)

    def _heading_cmd(self, target, pose, speed):
        error = wrap(target-pose.yaw)
        return speed, clip(self.cfg.heading_gain*error, -self.cfg.max_omega, self.cfg.max_omega)

    def _distance_safe_heading_cmd(self, target, pose, speed, distance):
        v, w = self._heading_cmd(target, pose, speed)
        if ((distance <= self.cfg.band_min+self.cfg.heading_distance_guard_m and w > 0)
                or (distance >= self.cfg.band_max-self.cfg.heading_distance_guard_m and w < 0)):
            w = 0.
        return v, w

    def _edge_world(self, obs):
        if not obs.edge_valid or obs.fit is None or obs.fit.endpoint is None:
            return None
        return obs.pose.world(obs.fit.endpoint + np.array([self.cfg.lidar_x, self.cfg.lidar_y]))

    def _edge_update(self, obs, now):
        if (self.cfg.development_mode and self.state == 'FOLLOW'
                and (not obs.heading_valid
                     or obs.fit is None or (not obs.fit.heading_frozen
                                           and obs.fit.heading_age > self.cfg.heading_freshness_s))):
            return
        if self.completion_armed or self.confirmed_corner_count >= 4:
            return  # The fourth successful face arms closure, never a fifth corner.
        endpoint = self._edge_world(obs)
        if endpoint is None or obs.fit.endpoint[0] <= self.cfg.edge_forward_min:
            self.candidate = None
            self.candidate_count = 0
            if self.state != 'FOLLOW':
                self.clear_edge()
                self.transition('FOLLOW', now)
                self.follow_target = None
                self.follow_heading_stamp = 0
                self.invalidate_observation(now, obs.stamp)
            return
        heading = wrap(obs.pose.yaw + obs.fit.tangent)
        if (self.candidate is None or np.linalg.norm(endpoint-self.candidate) > self.cfg.edge_world_tolerance
                or abs(wrap(heading-self.candidate_heading)) > math.radians(8)):
            self.candidate = endpoint
            self.candidate_heading = heading
            self.candidate_start = np.array([obs.pose.x, obs.pose.y])
            self.candidate_count = 1
        else:
            self.candidate_count += 1
        if self.state != 'EDGE_CANDIDATE':
            self.transition('EDGE_CANDIDATE', now)
        advance = float((np.array([obs.pose.x, obs.pose.y])-self.candidate_start)
                        @ np.array([math.cos(heading), math.sin(heading)]))
        if self.candidate_count >= self.cfg.edge_frames and advance >= self.cfg.edge_min_advance:
            self.endpoint = self.candidate.copy()  # freeze world location
            self.edge_heading = self.candidate_heading
            self.transition('EDGE_CONFIRMED', now)

    def _arc_entry(self, pose, now):
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
            return self.abort('arc_odom_invalid')
        if self.endpoint is None or not np.all(np.isfinite(self.endpoint)):
            return self.abort('arc_endpoint_invalid')
        p = np.array([pose.x, pose.y])
        forward = np.array([math.cos(pose.yaw), math.sin(pose.yaw)])
        left = np.array([-forward[1], forward[0]])
        relative = self.endpoint-p
        if abs(float(relative @ forward)) > self._edge_entry_tolerance()+1e-9:
            if self.cfg.development_mode:
                self.warn('edge_requires_approach', now)
                self.transition('APPROACH_EDGE', now)
                return 0., 0.
            return self.abort('arc_endpoint_not_aligned')
        d_edge = float(relative @ left)-self.cfg.lidar_y
        if not self._corner_distance_ok(d_edge):
            return self.abort('edge_aligned_distance_out_of_band')
        if not self.cfg.band_min <= d_edge <= self.cfg.band_max:
            self.warn('lateral_slightly_out_of_band', now)
        self.arc_radius = d_edge+self.cfg.lidar_y
        self.arc_d_edge = d_edge
        self.arc_center = pose.world([0., self.arc_radius])
        self.arc_start = p
        self.arc_start_yaw = pose.yaw
        self.arc_last_yaw = pose.yaw
        self.arc_start_polar = math.atan2(p[1]-self.arc_center[1], p[0]-self.arc_center[0])
        self.arc_progress = 0.
        self.arc_yaw_this_corner = 0.
        self.pending_corner = False
        self.transition('CORNER_ARC', now)
        return 0., 0.

    def _distance_outside(self, obs):
        if obs.stamp != self.distance_last_stamp:
            self.distance_last_stamp = obs.stamp
            d = obs.distance
            outside = obs.lateral_valid and (d < self.cfg.distance_trigger_min_m or d > self.cfg.distance_trigger_max_m)
            self.distance_outside_count = self.distance_outside_count+1 if outside else 0
        return self.distance_outside_count >= self.cfg.distance_trigger_scans

    def _adjust_before_edge(self, pose, now):
        direction = np.array([math.cos(self.edge_heading), math.sin(self.edge_heading)])
        available = float((self.endpoint-np.array([pose.x, pose.y])) @ direction)
        if available < self.cfg.adjust_forward+self.cfg.edge_adjust_clearance:
            if self.cfg.development_mode and self.observation and self._corner_distance_ok(self.observation.distance):
                self.warn('lateral_slightly_out_of_band', now)
                if self.state != 'APPROACH_EDGE':
                    self.transition('APPROACH_EDGE', now)
                return 0., 0.
            return self.abort('edge_adjust_insufficient_clearance')
        self.adjust_edge_endpoint = self.endpoint.copy()
        self.endpoint = self.candidate = None
        self.candidate_count = 0
        self.transition('ADJUST_STOP', now)
        return 0., 0.

    def _lap_complete(self, pose):
        yaw_tol = self.cfg.development_finish_corner_yaw_tolerance if self.cfg.development_mode else self.cfg.finish_corner_yaw_tolerance
        position_tol = self.cfg.development_finish_position_tolerance if self.cfg.development_mode else self.cfg.finish_position_tolerance
        return (self.confirmed_corner_count == 4 and self.start_xy is not None
                and abs(self.signed_corner_yaw-2*math.pi) <= yaw_tol+1e-9
                and np.linalg.norm(np.array([pose.x, pose.y])-self.start_xy) <= position_tol+1e-9)

    def step(self, pose, now, safety_reason='', ros_stamp_ns=None):
        if self.state in ('IDLE', 'ABORTED', 'COMPLETED', 'WAIT_RECOVERY'):
            return 0., 0.
        def stop_input(reason):
            if self.cfg.development_mode and reason in ('scan_stale', 'lidar_collision'):
                self.pause(now)
                self.reason = reason
                return 0., 0.
            return self.abort(reason)
        if safety_reason:
            return stop_input(safety_reason)
        o = self.observation
        if o is None and self.state == 'FOLLOW' and now-self.observation_invalidated_at <= self.cfg.scan_timeout:
            return 0., 0.  # A state boundary always waits for one genuinely newer scan.
        if self.state == 'RECOVERY_EDGE':
            self.waiting_reason = 'recovering_geometry'
            if not self._stopped(pose, now):
                self.recovery_edge_count = 0
                return 0., 0.
            if o is None or o.stamp <= self.processed_scan:
                return 0., 0.
            self.processed_scan = o.stamp
            endpoint = self._edge_world(o)
            valid = (o.valid and not o.collision and o.lateral_valid and o.heading_valid
                     and o.fit is not None and endpoint is not None
                     and 0 <= now-o.received <= self.cfg.scan_timeout
                     and o.received > self.stop_since+self.cfg.stop_dwell
                     and abs(line_heading(o.pose.yaw+o.fit.tangent-pose.yaw)) <= self.cfg.heading_deadband
                     and self._corner_distance_ok(o.distance))
            if not valid:
                self.recovery_edge_count = 0
                self.candidate = None
                return 0., 0.
            same = self.candidate is not None and np.linalg.norm(endpoint-self.candidate) <= self.cfg.edge_world_tolerance
            self.recovery_edge_count = self.recovery_edge_count+1 if same else 1
            self.candidate = endpoint
            if self.recovery_edge_count >= self.cfg.edge_frames:
                self.endpoint = endpoint.copy()
                self.edge_heading = wrap(o.pose.yaw+o.fit.tangent)
                self.transition('EDGE_STOP', now)
            return 0., 0.
        if self.state in ('INITIAL_FIT', 'NEW_FACE_FIT') and o is None:
            self._stopped(pose, now)
            if now-self.since > self.cfg.fit_timeout:
                return self.abort('new_face_scan_timeout' if self.state == 'NEW_FACE_FIT' else 'initial_fit_scan_timeout')
            return 0., 0.
        if o is None or now-o.received > self.cfg.scan_timeout:
            return stop_input('scan_stale')
        if not o.valid or o.collision:
            return stop_input('scan_invalid' if not o.valid else 'lidar_collision')
        self.waiting_reason = ''
        cfg = self.cfg
        age = now-self.since
        if (self.state == 'FOLLOW' or cfg.development_mode and self.completion_armed) and self._lap_complete(pose):
            self.transition('COMPLETED', now)
            self.reason = 'four_corners_closed_loop'
            return 0., 0.
        if cfg.development_mode and self.completion_armed:
            stop = self._closing_guard(pose, now)
            if stop is not None:
                return stop
        if self.state in self.STOP_STATES:
            if cfg.development_mode and self.state in ('INITIAL_FIT', 'FIT_BEFORE', 'FIT_VERIFY'):
                self.waiting_reason = ('waiting_for_settle' if not self._stopped(pose, now)
                                       else 'waiting_for_post_stop_scan')
            if self.state in ('INITIAL_FIT', 'NEW_FACE_FIT') and cfg.development_mode:
                stopped_fresh = (self._stopped(pose, now) and o.stamp > self.entry_scan
                                 and o.received > self.stop_since+cfg.stop_dwell)
                surface_ok = stopped_fresh and o.lateral_valid
                if self.state == 'NEW_FACE_FIT':
                    if o.stamp != self.new_face_last_stamp:
                        self.new_face_last_stamp = o.stamp
                        self.new_face_good_scans = (self.new_face_good_scans+1 if surface_ok
                                                   and o.segment_span >= cfg.new_face_min_span_m else 0)
                    surface_ok = self.new_face_good_scans >= cfg.new_face_confirm_scans
                    self.waiting_reason = ('waiting_for_settle' if not stopped_fresh else 'new_face_surface')
                if surface_ok:
                    if self.state == 'NEW_FACE_FIT' and self.pending_corner:
                        self.confirmed_corner_count += 1
                        self.signed_corner_yaw += self.arc_yaw_this_corner
                        self.pending_corner = False
                        self.arc_yaw_this_corner = 0.
                        self.completion_armed = self.confirmed_corner_count == 4
                        if self.completion_armed:
                            self.closing_start_time = now
                            self.closing_last_xy = np.array([pose.x, pose.y])
                            self.closing_travel = 0.
                    if not o.heading_valid:
                        self.warn('heading_invalid', now)
                    self._enter_follow(o.fit, o.pose, now)
                    return 0., 0.
                if self.state == 'NEW_FACE_FIT':
                    return 0., 0.  # Fresh but insufficient surface remains recoverable.
            if age > cfg.fit_timeout:
                if cfg.development_mode and self.state == 'EDGE_STOP' and o.lateral_valid:
                    self.warn('edge_reconfirmation_required', now)
                    self._enter_follow(None, o.pose, now)
                    return 0., 0.
                if cfg.development_mode and self.state in ('INITIAL_FIT', 'FIT_BEFORE', 'FIT_VERIFY') and o.lateral_valid:
                    self.warn('geometry_fit_wait', now)
                else:
                    return self.abort('stop_or_fit_timeout:' + self.state)
            if self.state == 'EDGE_STOP':
                fit = self._fit_after_stop(pose, now)
                if fit is None:
                    return 0., 0.
                observed = self._edge_world(o)
                tolerance = cfg.edge_revalidate_tolerance_m if cfg.development_mode else cfg.edge_world_tolerance
                drift = float(np.linalg.norm(observed-self.endpoint)) if observed is not None else math.inf
                if observed is None or drift > tolerance+1e-9:
                    if cfg.development_mode:
                        self.warn('edge_reconfirmation_required', now)
                    self._enter_follow(fit, o.pose, now)
                    return 0., 0.
                if not self._corner_distance_ok(o.distance):
                    return self.abort('edge_aligned_distance_out_of_band')
                if cfg.development_mode and drift > 1e-6:
                    self.warn('edge_revalidated_with_drift=%.3fm' % drift, now)
                # Freeze the fresh, stopped corner measurement after confirming
                # it still agrees with the endpoint used for the approach.
                self.endpoint = observed.copy()
                return self._arc_entry(pose, now)
            if self.state in ('ADJUST_STOP', 'ADJUST_STOP_AFTER'):
                if self._stopped(pose, now):
                    self.transition('FIT_BEFORE' if self.state == 'ADJUST_STOP' else 'FIT_VERIFY', now)
                return 0., 0.
            fit = self._fit_after_stop(pose, now, allow_lateral_plan=(cfg.development_mode and self.state in ('FIT_BEFORE', 'FIT_VERIFY')))
            if fit is None:
                return 0., 0.
            if self.state == 'FIT_BEFORE':
                if cfg.band_min <= fit.distance <= cfg.band_max:
                    self._enter_follow(fit, o.pose, now)
                else:
                    return self._plan_adjust(fit, o.pose, pose, now)
            else:
                self._fit_result(fit, o.pose, now)
            return 0., 0.
        if self.state in ('TURN', 'MOVE', 'TURN_BACK'):
            if age > cfg.action_timeout:
                return self.abort('action_timeout:' + self.state)
            plan = self.adjust_plan
            if plan is None or plan.generation != self.adjust_plan_generation:
                return self.abort('adjust_plan_invalid')
            if self.state == 'TURN':
                return self._turn(plan.move_heading, pose, 'MOVE', now)
            if self.state == 'TURN_BACK':
                return self._turn(plan.face_heading, pose, 'ADJUST_STOP_AFTER', now)
            t = np.array([math.cos(plan.move_heading), math.sin(plan.move_heading)])
            displacement = np.array([pose.x, pose.y])-self.move_start
            along = float(displacement@t)
            cross = float(displacement@np.array([-t[1], t[0]]))
            if abs(cross) > cfg.cross_track_limit or along < -.02:
                return self.abort('move_tracking_error')
            remaining = plan.move_distance-along
            if remaining <= cfg.move_tolerance:
                self.transition('TURN_BACK', now)
                return 0., 0.
            return self._heading_cmd(plan.move_heading, pose, min(cfg.move_speed, remaining*.5))
        if self.state == 'CORNER_ARC':
            if age > cfg.arc_timeout:
                return self.abort('arc_timeout')
            dyaw = wrap(pose.yaw-self.arc_last_yaw)
            self.arc_last_yaw = pose.yaw
            if dyaw < -.02:
                return self.abort('arc_wrong_direction')
            self.arc_progress += dyaw  # signed, not abs: CCW only
            self.arc_yaw_this_corner = self.arc_progress
            rel = np.array([pose.x, pose.y])-self.arc_center
            polar = math.atan2(rel[1], rel[0])
            expected_polar = self.arc_start_polar+self.arc_progress
            if (abs(np.linalg.norm(rel)-self.arc_radius) > cfg.arc_tracking_tolerance
                    or abs(wrap(polar-expected_polar))*self.arc_radius > cfg.arc_tracking_tolerance):
                return self.abort('arc_center_tracking_error')
            if self.arc_progress >= cfg.arc_angle-cfg.arc_yaw_tolerance:
                self.pending_corner = True
                self.corner_stop_time = now
                self.corner_stop_scan_stamp = max(self.last_scan, ros_stamp_ns or self.last_scan)
                self.transition('NEW_FACE_FIT', now)
                return 0., 0.
            # Constant curvature. Time never establishes completion.
            v = min(cfg.arc_speed, max(.003, (cfg.arc_angle-self.arc_progress)*self.arc_radius*.5))
            return v, v/self.arc_radius
        if self.state == 'EDGE_CONFIRMED':
            if self.confirmed_corner_count >= 4:
                return self.abort('loop_not_closed_after_four_corners')
            if o.fit is None:
                if cfg.development_mode and o.lateral_valid:
                    self.warn('edge_support_reconfirmation', now)
                    self._enter_follow(None, o.pose, now)
                    return 0., 0.
                return self.abort('edge_support_lost')
            if not cfg.band_min <= o.fit.distance <= cfg.band_max:
                if cfg.development_mode and self._corner_distance_ok(o.distance):
                    self.warn('lateral_slightly_out_of_band', now)
                else:
                    return self._adjust_before_edge(pose, now)
            self.transition('APPROACH_EDGE', now)
            return 0., 0.
        if self.state == 'APPROACH_EDGE':
            if age > cfg.edge_timeout:
                return self.abort('approach_edge_timeout')
            t = np.array([math.cos(self.edge_heading), math.sin(self.edge_heading)])
            error = float((self.endpoint-np.array([pose.x, pose.y]))@t)
            if error < -self._edge_entry_tolerance()-1e-9:
                return self.abort('edge_overshoot')
            if abs(error) <= self._edge_entry_tolerance()+1e-9:
                self.transition('EDGE_STOP', now)
                return 0., 0.
            if self.last_scan != getattr(self, 'processed_scan', 0):
                self.processed_scan = self.last_scan
                observed = self._edge_world(o)
                if o.fit is None:
                    if cfg.development_mode and o.lateral_valid:
                        self.warn('edge_support_reconfirmation', now)
                        self._enter_follow(None, o.pose, now)
                        return 0., 0.
                    return self.abort('edge_support_lost')
                tolerance = cfg.edge_revalidate_tolerance_m if cfg.development_mode else cfg.edge_world_tolerance
                if observed is None or np.linalg.norm(observed-self.endpoint) > tolerance:
                    self._enter_follow(o.fit, o.pose, now)
                    return 0., 0.
                if not cfg.band_min <= o.fit.distance <= cfg.band_max:
                    if cfg.development_mode and self._corner_distance_ok(o.distance):
                        self.warn('lateral_slightly_out_of_band', now)
                    else:
                        return self._adjust_before_edge(pose, now)
            return self._distance_safe_heading_cmd(self.edge_heading, pose, min(cfg.follow_speed, error*.5), o.distance)
        if self.state in ('FOLLOW', 'EDGE_CANDIDATE'):
            if self.state == 'EDGE_CANDIDATE' and age > cfg.edge_timeout:
                return self.abort('edge_candidate_timeout')
            if not o.lateral_valid:
                if cfg.development_mode and self.state == 'FOLLOW':
                    self.distance_outside_count = 0
                    self.waiting_reason = 'lateral'
                    return 0., 0.
                if not (cfg.development_mode and self.state == 'EDGE_CANDIDATE' and o.fit is not None):
                    return self.abort('lateral_unavailable')
            if self.state == 'EDGE_CANDIDATE' and cfg.development_mode:
                self.reset_distance_debounce()
            elif self._distance_outside(o):
                # A visible terminal limits the safe forward travel of the adjustment.
                if self.candidate is not None:
                    self.adjust_edge_endpoint = self.candidate.copy()
                elif o.fit is not None and o.fit.endpoint is not None:
                    self.adjust_edge_endpoint = self._edge_world(o)
                self.transition('ADJUST_STOP', now)
                return 0., 0.
            if o.reacquire_pending:
                if cfg.development_mode:
                    return self._pending_heading_command(pose, now)
                return 0., 0.
            if o.fit is None or not o.heading_valid:
                if cfg.development_mode:
                    return self._pending_heading_command(pose, now)
                if self.heading_wait_since is None:
                    self.heading_wait_since = now
                if now-self.heading_wait_since > cfg.fit_timeout:
                    return self.abort('heading_unavailable')
                return 0., 0.
            self.heading_wait_since = None
            if self.last_scan != getattr(self, 'processed_scan', 0):
                self.processed_scan = self.last_scan
                self._edge_update(o, now)
                if self.state == 'EDGE_CONFIRMED':
                    return 0., 0.
            tangent_world = wrap(o.pose.yaw+o.fit.tangent)
            error = line_heading(tangent_world-pose.yaw)
            heading_age = o.fit.heading_age+(max(0., now-o.received) if cfg.development_mode else 0.)
            if not o.fit.heading_frozen and heading_age > cfg.heading_freshness_s:
                if cfg.development_mode:
                    return self._pending_heading_command(pose, now)
                return self.abort('local_heading_stale')
            if not o.fit.heading_valid or abs(error) <= cfg.heading_deadband+1e-12:
                self.clear_heading_pending()
                return cfg.follow_speed, 0.
            self.clear_heading_pending()
            heading_stamp = o.fit.heading_stamp or o.stamp
            if heading_stamp != self.follow_heading_stamp:
                self.follow_heading_stamp = heading_stamp
                step = math.copysign(min(cfg.heading_step, abs(error)-cfg.heading_deadband), error)
                self.follow_target = wrap(pose.yaw+step)
            # No distance error term anywhere in this branch.
            return self._distance_safe_heading_cmd(self.follow_target, pose, cfg.follow_speed,
                                                   o.distance if o.lateral_valid else o.fit.distance)
        return self.abort('unknown_state')
