"""Estimate wheel centers and standoff stop poses from tagged map clouds."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

NamedPose = Tuple[str, float, float, float]

WHEEL_TAG = 3
PLATE_TAG = 2
DEFAULT_BODY_TAGS = (1, 2, 4, 5, 6, 7)
SLOT_ORDER = ('FL', 'RL', 'RR', 'FR')  # CCW from front-left


@dataclass
class WheelStopConfig:
    wheel_tag: int = WHEEL_TAG
    body_tags: tuple[int, ...] = DEFAULT_BODY_TAGS
    plate_tag: int = PLATE_TAG
    z_min_m: float = 0.05
    z_max_m: float = 0.45
    cluster_eps_m: float = 0.25
    cluster_min_points: int = 8
    density_bins: int = 12
    standoff_m: float = 0.3
    default_wheelbase_m: float = 2.6
    default_track_m: float = 1.6
    min_body_points: int = 30
    min_observed_wheels: int = 2
    max_slot_assign_m: float = 1.2
    min_cluster_points: int = 5
    body_size_percentile_lo: float = 2.0
    body_size_percentile_hi: float = 98.0


@dataclass
class WheelCandidate:
    name: str
    wheel_xy: np.ndarray
    stop_xy: np.ndarray
    yaw: float
    score: float
    observed: bool
    point_count: int = 0


@dataclass
class WheelStopResult:
    ok: bool
    reason: str
    stops: List[NamedPose] = field(default_factory=list)
    wheels: List[WheelCandidate] = field(default_factory=list)
    vehicle_center: Optional[np.ndarray] = None
    vehicle_yaw: float = 0.0
    wheelbase_m: float = 0.0
    track_m: float = 0.0
    body_length_m: float = 0.0
    body_width_m: float = 0.0


def localize_wheel_stops(
    points_map: np.ndarray,
    tags: np.ndarray,
    config: Optional[WheelStopConfig] = None,
) -> WheelStopResult:
    """Run wheel localization on map-frame tagged points (Nx3, tags N)."""
    cfg = config or WheelStopConfig()
    points = np.asarray(points_map, dtype=np.float64)
    tag_values = np.asarray(tags, dtype=np.int32).reshape(-1)
    if points.ndim != 2 or points.shape[1] != 3:
        return WheelStopResult(ok=False, reason='invalid_points_shape')
    if len(points) != len(tag_values):
        return WheelStopResult(ok=False, reason='points_tags_mismatch')
    if len(points) == 0:
        return WheelStopResult(ok=False, reason='empty_cloud')

    finite = np.isfinite(points).all(axis=1)
    points = points[finite]
    tag_values = tag_values[finite]

    height_mask = (points[:, 2] >= cfg.z_min_m) & (points[:, 2] <= cfg.z_max_m)
    wheel_pts = points[(tag_values == cfg.wheel_tag) & height_mask]
    body_mask = np.isin(tag_values, cfg.body_tags) & height_mask
    # Body prior can use a slightly taller band for doors/windows.
    body_loose = np.isin(tag_values, cfg.body_tags) & (
        points[:, 2] >= cfg.z_min_m
    ) & (points[:, 2] <= max(cfg.z_max_m, 1.8))
    body_pts = points[body_loose if body_loose.sum() >= cfg.min_body_points else body_mask]
    plate_pts = points[(tag_values == cfg.plate_tag) & body_loose]

    if len(body_pts) < cfg.min_body_points and len(wheel_pts) < cfg.cluster_min_points:
        return WheelStopResult(ok=False, reason='insufficient_body_and_wheel_points')

    vehicle = _estimate_vehicle_frame(body_pts, plate_pts, wheel_pts, cfg)
    if vehicle is None:
        return WheelStopResult(ok=False, reason='vehicle_frame_failed')

    center, yaw, length_m, width_m = vehicle
    wheelbase = float(np.clip(length_m * 0.55, 1.8, 3.4)) if length_m > 1.0 else cfg.default_wheelbase_m
    track = float(np.clip(width_m * 0.85, 1.2, 2.0)) if width_m > 0.8 else cfg.default_track_m
    if length_m < 1.0:
        wheelbase = cfg.default_wheelbase_m
    if width_m < 0.8:
        track = cfg.default_track_m

    clusters = _cluster_xy(wheel_pts[:, :2], cfg.cluster_eps_m, cfg.cluster_min_points)
    if len(clusters) < 2:
        clusters = _cluster_xy(
            wheel_pts[:, :2],
            cfg.cluster_eps_m * 1.5,
            max(3, cfg.cluster_min_points // 2),
        )

    candidates: List[Tuple[np.ndarray, float, int]] = []
    for cluster_xy in clusters:
        if len(cluster_xy) < cfg.min_cluster_points:
            continue
        peak, score = _density_peak_xy(cluster_xy, cfg.density_bins)
        candidates.append((peak, score, len(cluster_xy)))

    slots = _slot_positions(center, yaw, wheelbase, track)
    assigned = _assign_clusters_to_slots(candidates, slots, cfg.max_slot_assign_m)
    filled = _fill_missing_slots(assigned, slots)

    observed_count = sum(1 for item in filled.values() if item['observed'])
    if observed_count < cfg.min_observed_wheels:
        return WheelStopResult(
            ok=False,
            reason='too_few_observed_wheels:%d' % observed_count,
            vehicle_center=center,
            vehicle_yaw=yaw,
            wheelbase_m=wheelbase,
            track_m=track,
            body_length_m=float(length_m),
            body_width_m=float(width_m),
        )

    ux = np.array([math.cos(yaw), math.sin(yaw)], dtype=np.float64)
    # Left-hand lateral axis (CCW from forward): toward vehicle left.
    vx = np.array([-math.sin(yaw), math.cos(yaw)], dtype=np.float64)

    wheels: List[WheelCandidate] = []
    stops: List[NamedPose] = []
    for name in SLOT_ORDER:
        data = filled[name]
        wheel_xy = np.asarray(data['xy'], dtype=np.float64)
        # Left side (FL/RL): outward is +vx; right (FR/RR): outward is -vx.
        if name in ('FL', 'RL'):
            n_out = vx
        else:
            n_out = -vx
        stop_xy = wheel_xy + n_out * float(cfg.standoff_m)
        direction = wheel_xy - stop_xy
        yaw_stop = math.atan2(float(direction[1]), float(direction[0]))
        candidate = WheelCandidate(
            name=name,
            wheel_xy=wheel_xy,
            stop_xy=stop_xy,
            yaw=yaw_stop,
            score=float(data['score']),
            observed=bool(data['observed']),
            point_count=int(data['point_count']),
        )
        wheels.append(candidate)
        stops.append(
            ('wheel_%s' % name, float(stop_xy[0]), float(stop_xy[1]), float(yaw_stop))
        )

    return WheelStopResult(
        ok=True,
        reason='ok',
        stops=stops,
        wheels=wheels,
        vehicle_center=center,
        vehicle_yaw=yaw,
        wheelbase_m=wheelbase,
        track_m=track,
        body_length_m=float(length_m),
        body_width_m=float(width_m),
    )


def _percentile_span(values: np.ndarray, lo: float, hi: float) -> float:
    """Robust 1D extent using percentiles; falls back to min/max."""
    arr = np.asarray(values, dtype=np.float64).reshape(-1)
    if len(arr) == 0:
        return 0.0
    if len(arr) < 4:
        return float(arr.max() - arr.min())
    lo_v = float(np.percentile(arr, lo))
    hi_v = float(np.percentile(arr, hi))
    return max(0.0, hi_v - lo_v)


def _estimate_vehicle_frame(
    body_pts: np.ndarray,
    plate_pts: np.ndarray,
    wheel_pts: np.ndarray,
    cfg: WheelStopConfig,
) -> Optional[Tuple[np.ndarray, float, float, float]]:
    prior = body_pts
    if len(prior) < 8:
        prior = wheel_pts
    if len(prior) < 4:
        return None
    xy = prior[:, :2]
    center = xy.mean(axis=0)
    centered = xy - center
    if len(centered) < 2:
        return None
    cov = np.cov(centered.T)
    if cov.shape != (2, 2) or not np.isfinite(cov).all():
        return None
    eigvals, eigvecs = np.linalg.eigh(cov)
    long_axis = eigvecs[:, int(np.argmax(eigvals))]
    yaw = math.atan2(float(long_axis[1]), float(long_axis[0]))

    # Orient yaw so plate is toward +forward when available.
    if len(plate_pts) >= 3:
        plate_c = plate_pts[:, :2].mean(axis=0)
        to_plate = plate_c - center
        forward = np.array([math.cos(yaw), math.sin(yaw)], dtype=np.float64)
        if float(np.dot(to_plate, forward)) < 0.0:
            yaw = _normalize_angle(yaw + math.pi)

    local = _to_vehicle(xy, center, yaw)
    if len(local) == 0:
        length_m = cfg.default_wheelbase_m
        width_m = cfg.default_track_m
    else:
        length_m = _percentile_span(
            local[:, 0],
            cfg.body_size_percentile_lo,
            cfg.body_size_percentile_hi,
        )
        width_m = _percentile_span(
            local[:, 1],
            cfg.body_size_percentile_lo,
            cfg.body_size_percentile_hi,
        )
        if length_m <= 0.0:
            length_m = float(local[:, 0].max() - local[:, 0].min())
        if width_m <= 0.0:
            width_m = float(local[:, 1].max() - local[:, 1].min())
    return center, yaw, float(length_m), float(width_m)


def _to_vehicle(xy: np.ndarray, center: np.ndarray, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    d = xy - center
    lon = d[:, 0] * c + d[:, 1] * s
    lat = -d[:, 0] * s + d[:, 1] * c
    return np.column_stack([lon, lat])


def _slot_positions(
    center: np.ndarray,
    yaw: float,
    wheelbase: float,
    track: float,
) -> Dict[str, np.ndarray]:
    ux = np.array([math.cos(yaw), math.sin(yaw)], dtype=np.float64)
    vx = np.array([-math.sin(yaw), math.cos(yaw)], dtype=np.float64)
    half_wb = 0.5 * wheelbase
    half_tr = 0.5 * track
    return {
        'FL': center + ux * half_wb + vx * half_tr,
        'FR': center + ux * half_wb - vx * half_tr,
        'RL': center - ux * half_wb + vx * half_tr,
        'RR': center - ux * half_wb - vx * half_tr,
    }


def _assign_clusters_to_slots(
    candidates: Sequence[Tuple[np.ndarray, float, int]],
    slots: Dict[str, np.ndarray],
    max_dist: float,
) -> Dict[str, dict]:
    remaining = list(candidates)
    assigned: Dict[str, dict] = {
        name: {
            'xy': np.asarray(pos, dtype=np.float64),
            'score': 0.0,
            'observed': False,
            'point_count': 0,
        }
        for name, pos in slots.items()
    }
    # Greedy: highest-score cluster first, nearest free slot.
    remaining.sort(key=lambda item: item[1], reverse=True)
    used_slots: set[str] = set()
    for peak, score, count in remaining:
        best_name = None
        best_dist = float('inf')
        for name, pos in slots.items():
            if name in used_slots:
                continue
            dist = float(np.linalg.norm(peak - pos))
            if dist < best_dist:
                best_dist = dist
                best_name = name
        if best_name is None or best_dist > max_dist:
            continue
        used_slots.add(best_name)
        assigned[best_name] = {
            'xy': np.asarray(peak, dtype=np.float64),
            'score': float(score),
            'observed': True,
            'point_count': int(count),
        }
    return assigned


def _fill_missing_slots(
    assigned: Dict[str, dict],
    slots: Dict[str, np.ndarray],
) -> Dict[str, dict]:
    filled = {name: dict(data) for name, data in assigned.items()}
    mirrors = {
        'FL': ('FR', 'RL', 'RR'),
        'FR': ('FL', 'RR', 'RL'),
        'RL': ('RR', 'FL', 'FR'),
        'RR': ('RL', 'FR', 'FL'),
    }
    for name in SLOT_ORDER:
        if filled[name]['observed']:
            continue
        left_right, same_side, diagonal = mirrors[name]
        # Prefer left-right mirror of observed sibling, else same-side, else diagonal.
        source = None
        for candidate in (left_right, same_side, diagonal):
            if filled[candidate]['observed']:
                source = candidate
                break
        if source is None:
            filled[name] = {
                'xy': np.asarray(slots[name], dtype=np.float64),
                'score': 0.0,
                'observed': False,
                'point_count': 0,
            }
            continue
        # Reflect source across vehicle center using slot geometry.
        src = np.asarray(filled[source]['xy'], dtype=np.float64)
        # Vector from source slot nominal to source observation; apply to target slot.
        delta = src - slots[source]
        filled[name] = {
            'xy': np.asarray(slots[name], dtype=np.float64) + delta,
            'score': float(filled[source]['score']) * 0.5,
            'observed': False,
            'point_count': 0,
        }
    return filled


def _density_peak_xy(xy: np.ndarray, bins: int) -> Tuple[np.ndarray, float]:
    """Peak along principal axis; returns (xy, sharpness score)."""
    pts = np.asarray(xy, dtype=np.float64)
    if len(pts) == 1:
        return pts[0], 1.0
    center = pts.mean(axis=0)
    centered = pts - center
    cov = np.cov(centered.T)
    if not np.isfinite(cov).all():
        return center, float(len(pts))
    eigvals, eigvecs = np.linalg.eigh(cov)
    axis = eigvecs[:, int(np.argmax(eigvals))]
    proj = centered @ axis
    hist_bins = max(4, int(bins))
    counts, edges = np.histogram(proj, bins=hist_bins)
    peak_idx = int(np.argmax(counts))
    lo = edges[peak_idx]
    hi = edges[peak_idx + 1]
    in_peak = (proj >= lo) & (proj <= hi)
    if not np.any(in_peak):
        peak_xy = center
    else:
        peak_xy = pts[in_peak].mean(axis=0)
    peak_count = float(counts[peak_idx])
    total = float(max(1, counts.sum()))
    sharpness = peak_count / total
    score = float(len(pts)) * (0.5 + 0.5 * sharpness)
    return peak_xy, score


def _cluster_xy(
    xy: np.ndarray,
    eps: float,
    min_points: int,
) -> List[np.ndarray]:
    """Simple grid+BFS Euclidean clustering (numpy-only DBSCAN-like)."""
    pts = np.asarray(xy, dtype=np.float64)
    if len(pts) == 0:
        return []
    n = len(pts)
    cell = float(eps)
    grid: Dict[Tuple[int, int], List[int]] = {}
    for index, point in enumerate(pts):
        key = (int(math.floor(point[0] / cell)), int(math.floor(point[1] / cell)))
        grid.setdefault(key, []).append(index)

    visited = np.zeros(n, dtype=bool)
    clusters: List[np.ndarray] = []

    def neighbors(idx: int) -> List[int]:
        px, py = pts[idx]
        cx = int(math.floor(px / cell))
        cy = int(math.floor(py / cell))
        found: List[int] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for other in grid.get((cx + dx, cy + dy), []):
                    if visited[other]:
                        continue
                    if float(np.linalg.norm(pts[other] - pts[idx])) <= eps:
                        found.append(other)
        return found

    for seed in range(n):
        if visited[seed]:
            continue
        # Expand only if seed has enough density nearby.
        seed_nb = neighbors(seed)
        if len(seed_nb) + 1 < min_points:
            visited[seed] = True
            continue
        queue = [seed]
        visited[seed] = True
        members = [seed]
        while queue:
            current = queue.pop()
            for nb in neighbors(current):
                if visited[nb]:
                    continue
                visited[nb] = True
                members.append(nb)
                queue.append(nb)
        if len(members) >= min_points:
            clusters.append(pts[np.asarray(members, dtype=int)])
    return clusters


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def result_to_dict(result: WheelStopResult) -> dict:
    payload = {
        'ok': bool(result.ok),
        'reason': result.reason,
        'vehicle_yaw': float(result.vehicle_yaw),
        'wheelbase_m': float(result.wheelbase_m),
        'track_m': float(result.track_m),
        'body_length_m': float(result.body_length_m),
        'body_width_m': float(result.body_width_m),
        'stops': [
            {'name': name, 'x': x, 'y': y, 'yaw': yaw}
            for name, x, y, yaw in result.stops
        ],
        'wheels': [
            {
                'name': wheel.name,
                'wheel_x': float(wheel.wheel_xy[0]),
                'wheel_y': float(wheel.wheel_xy[1]),
                'stop_x': float(wheel.stop_xy[0]),
                'stop_y': float(wheel.stop_xy[1]),
                'yaw': float(wheel.yaw),
                'score': float(wheel.score),
                'observed': bool(wheel.observed),
                'point_count': int(wheel.point_count),
            }
            for wheel in result.wheels
        ],
    }
    if result.vehicle_center is not None:
        payload['vehicle_center'] = [
            float(result.vehicle_center[0]),
            float(result.vehicle_center[1]),
        ]
    return payload
