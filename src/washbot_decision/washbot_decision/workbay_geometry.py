"""ROS-independent geometry helpers for autonomous workbay mapping.

The module deliberately contains no ROS imports.  It accepts observations and
occupancy data in small dataclasses so that the decision node can keep all
motion and middleware policy outside the geometry implementation.

Angles in :class:`GeometryConfig` are expressed in degrees.  Coordinates and
distances use the map's linear unit (normally metres).
"""

from collections import deque
from dataclasses import asdict, dataclass, field, fields
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np


Point2 = Tuple[float, float]


@dataclass(frozen=True)
class GeometryConfig:
    """Tunable extraction, validation, goal, and stability parameters."""

    ransac_distance_threshold: float = 0.06
    ransac_iterations: int = 400
    ransac_min_inliers: int = 12
    minimum_segment_points: int = 8
    minimum_segment_length: float = 0.35
    segment_split_gap: float = 0.35
    wall_merge_distance: float = 0.45
    wall_angle_tolerance: float = 15.0
    parallel_angle_tolerance: float = 15.0
    perpendicular_angle_tolerance: float = 20.0
    corner_tolerance: float = 0.45
    entrance_closure_tolerance: float = 0.45
    entrance_closure_minimum_coverage: float = 0.70
    maximum_candidate_lines: int = 8
    minimum_bay_width: float = 1.0
    minimum_wall_length: float = 1.0
    minimum_observation_count: int = 3
    minimum_observer_position_count: int = 2
    minimum_observer_separation: float = 0.25
    coverage_bin_size: float = 0.25
    minimum_wall_coverage: float = 0.65
    minimum_wall_confidence: float = 0.55
    maximum_line_residual: float = 0.10
    wall_follow_distance: float = 0.65
    corner_clearance: float = 0.60
    entrance_clearance: float = 0.60
    goal_spacing: float = 0.90
    robot_radius: float = 0.22
    inflation_margin: float = 0.18
    occupancy_free_threshold: int = 20
    occupancy_unknown_value: int = -1
    path_check_step: float = 0.05
    minimum_goal_separation: float = 0.30
    stability_required_updates: int = 3
    stability_position_tolerance: float = 0.08
    stability_angle_tolerance: float = 2.0
    random_seed: int = 7

    @classmethod
    def from_mapping(cls, values: Optional[Mapping[str, Any]]) -> "GeometryConfig":
        """Construct a config from YAML-like values, rejecting unknown keys.

        ``*_radians`` aliases are accepted for the three angle tolerances and
        converted to the public degree representation.
        """

        if values is None:
            return cls()
        data = dict(values)
        aliases = {
            "wall_angle_tolerance_radians": "wall_angle_tolerance",
            "parallel_angle_tolerance_radians": "parallel_angle_tolerance",
            "perpendicular_angle_tolerance_radians": (
                "perpendicular_angle_tolerance"
            ),
            "stability_angle_tolerance_radians": "stability_angle_tolerance",
        }
        for alias, target in aliases.items():
            if alias in data:
                if target in data:
                    raise ValueError(
                        "both %s and %s were provided" % (alias, target)
                    )
                data[target] = math.degrees(float(data.pop(alias)))
        valid = {item.name for item in fields(cls)}
        unknown = sorted(set(data) - valid)
        if unknown:
            raise ValueError("unknown geometry config keys: %s" % unknown)
        return cls(**data)

    def __post_init__(self) -> None:
        positive = (
            "ransac_distance_threshold",
            "ransac_iterations",
            "ransac_min_inliers",
            "minimum_segment_points",
            "minimum_segment_length",
            "segment_split_gap",
            "wall_merge_distance",
            "wall_angle_tolerance",
            "parallel_angle_tolerance",
            "perpendicular_angle_tolerance",
            "corner_tolerance",
            "entrance_closure_tolerance",
            "maximum_candidate_lines",
            "minimum_bay_width",
            "minimum_wall_length",
            "minimum_observation_count",
            "minimum_observer_position_count",
            "minimum_observer_separation",
            "maximum_line_residual",
            "coverage_bin_size",
            "wall_follow_distance",
            "corner_clearance",
            "entrance_clearance",
            "goal_spacing",
            "robot_radius",
            "path_check_step",
            "minimum_goal_separation",
            "stability_required_updates",
            "stability_position_tolerance",
            "stability_angle_tolerance",
        )
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError("%s must be positive" % name)
        ratios = (
            "entrance_closure_minimum_coverage",
            "minimum_wall_coverage",
            "minimum_wall_confidence",
        )
        for name in ratios:
            value = float(getattr(self, name))
            if value < 0.0 or value > 1.0:
                raise ValueError("%s must be in [0, 1]" % name)
        if self.inflation_margin < 0.0:
            raise ValueError("inflation_margin must not be negative")


@dataclass(frozen=True)
class ObservationPoint:
    """One measured point and the frame/pose from which it was observed."""

    x: float
    y: float
    observation_id: Any
    observer_x: float = math.nan
    observer_y: float = math.nan


@dataclass(frozen=True)
class WallLine:
    """A fitted finite wall line with observation evidence."""

    start: Point2
    end: Point2
    confidence: float
    observation_count: int
    observer_position_count: int
    coverage: float
    inlier_count: int
    rmse: float
    observation_ids: Tuple[Any, ...] = field(default_factory=tuple)
    _point_indices: Tuple[int, ...] = field(
        default_factory=tuple, repr=False, compare=False
    )

    @property
    def length(self) -> float:
        return _distance(self.start, self.end)

    @property
    def angle(self) -> float:
        delta = np.asarray(self.end) - np.asarray(self.start)
        return math.atan2(float(delta[1]), float(delta[0]))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "start": [float(value) for value in self.start],
            "end": [float(value) for value in self.end],
            "length": float(self.length),
            "confidence": float(self.confidence),
            "observation_count": int(self.observation_count),
            "observer_position_count": int(self.observer_position_count),
            "coverage": float(self.coverage),
            "inlier_count": int(self.inlier_count),
            "rmse": float(self.rmse),
        }


@dataclass(frozen=True)
class WorkbayGeometry:
    """Three-wall workbay model, viewed inward from the open entrance."""

    left_wall: WallLine
    rear_wall: WallLine
    right_wall: WallLine
    rear_left_corner: Point2
    rear_right_corner: Point2
    entrance_left: Point2
    entrance_right: Point2
    entrance_direction: Point2
    bay_polygon: Tuple[Point2, ...]
    confidence: float
    validation: Mapping[str, Any] = field(default_factory=dict)

    @property
    def walls(self) -> Tuple[WallLine, WallLine, WallLine]:
        return self.left_wall, self.rear_wall, self.right_wall

    @property
    def is_complete(self) -> bool:
        return bool(self.validation.get("accepted", False))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "frame_id": "map",
            "left_wall": self.left_wall.to_dict(),
            "rear_wall": self.rear_wall.to_dict(),
            "right_wall": self.right_wall.to_dict(),
            "rear_left_corner": list(self.rear_left_corner),
            "rear_right_corner": list(self.rear_right_corner),
            "entrance_left": list(self.entrance_left),
            "entrance_right": list(self.entrance_right),
            "entrance_direction": list(self.entrance_direction),
            "bay_polygon": [list(point) for point in self.bay_polygon],
            "confidence": float(self.confidence),
            "validation": dict(self.validation),
        }


@dataclass(frozen=True)
class DetectionResult:
    """Result of U-shape detection, including a non-log-only reason."""

    geometry: Optional[WorkbayGeometry]
    accepted: bool
    reason: str
    diagnostics: Mapping[str, Any] = field(default_factory=dict)

    def __iter__(self):
        """Allow ``geometry, reason = detect_workbay(...)`` convenience."""

        yield self.geometry
        yield self.reason


@dataclass(frozen=True)
class OccupancyGridData:
    """Minimal, axis-independent equivalent of OccupancyGrid metadata/data."""

    data: Any
    width: int
    height: int
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_yaw: float = 0.0

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.resolution <= 0.0:
            raise ValueError("grid dimensions and resolution must be positive")
        array = np.asarray(self.data)
        if array.size != self.width * self.height:
            raise ValueError("grid data size does not match width * height")

    @property
    def array(self) -> np.ndarray:
        return np.asarray(self.data).reshape((self.height, self.width))

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)
        dx = x - self.origin_x
        dy = y - self.origin_y
        local_x = cos_yaw * dx + sin_yaw * dy
        local_y = -sin_yaw * dx + cos_yaw * dy
        return (
            int(math.floor(local_x / self.resolution)),
            int(math.floor(local_y / self.resolution)),
        )

    def cell_to_world(self, column: int, row: int) -> Point2:
        local_x = (column + 0.5) * self.resolution
        local_y = (row + 0.5) * self.resolution
        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)
        return (
            self.origin_x + cos_yaw * local_x - sin_yaw * local_y,
            self.origin_y + sin_yaw * local_x + cos_yaw * local_y,
        )


@dataclass(frozen=True)
class GoalCandidate:
    """A proposed wall-observation pose plus deterministic map checks."""

    x: float
    y: float
    yaw: float
    wall_name: str
    sequence_index: int
    safe: bool
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class StabilityStatus:
    stable: bool
    consecutive_updates: int
    required_updates: int
    maximum_position_change: float
    maximum_angle_change: float
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


class GeometryStabilityTracker:
    """Track consecutive complete geometries below configured drift limits."""

    def __init__(self, config: GeometryConfig):
        self._config = config
        self._history = deque(maxlen=config.stability_required_updates)
        self._consecutive = 0

    def reset(self) -> None:
        self._history.clear()
        self._consecutive = 0

    def update(
        self, geometry: Optional[WorkbayGeometry]
    ) -> StabilityStatus:
        if geometry is None:
            self.reset()
            return StabilityStatus(
                False,
                0,
                self._config.stability_required_updates,
                math.inf,
                math.inf,
                "geometry_missing",
            )
        if not geometry.is_complete:
            self.reset()
            return StabilityStatus(
                False,
                0,
                self._config.stability_required_updates,
                math.inf,
                math.inf,
                "geometry_not_complete",
            )

        position_change = 0.0
        angle_change = 0.0
        if self._history:
            position_change, angle_change = _geometry_change(
                self._history[-1], geometry
            )
            position_ok = (
                position_change
                <= self._config.stability_position_tolerance
            )
            angle_ok = (
                angle_change
                <= math.radians(self._config.stability_angle_tolerance)
            )
            self._consecutive = self._consecutive + 1 if position_ok and angle_ok else 1
        else:
            self._consecutive = 1
        self._history.append(geometry)
        stable = self._consecutive >= self._config.stability_required_updates
        return StabilityStatus(
            stable,
            self._consecutive,
            self._config.stability_required_updates,
            position_change,
            math.degrees(angle_change),
            "stable" if stable else "collecting_stable_updates",
        )


@dataclass(frozen=True)
class _ObservationTable:
    points: np.ndarray
    observation_ids: Tuple[Any, ...]
    observer_positions: np.ndarray


def detect_workbay(
    observations: Any,
    config: GeometryConfig,
) -> DetectionResult:
    """Extract and validate a three-wall, open-entrance workbay.

    A geometrically valid candidate can be returned with ``accepted=False`` so
    callers may visualize incomplete evidence without treating it as saveable.
    A missing U shape or a detected fourth closing wall returns no geometry.
    """

    try:
        table = _normalise_observations(observations)
    except (TypeError, ValueError) as error:
        return DetectionResult(None, False, "invalid_observations", {
            "error": str(error),
        })
    if len(table.points) < config.ransac_min_inliers * 3:
        return DetectionResult(None, False, "insufficient_points", {
            "point_count": len(table.points),
        })

    segments = _extract_segments(table, config)
    diagnostics: Dict[str, Any] = {
        "point_count": len(table.points),
        "line_segment_count": len(segments),
        "segments": [segment.to_dict() for segment in segments],
    }
    if len(segments) < 3:
        return DetectionResult(None, False, "three_walls_not_found", diagnostics)

    candidates: List[Tuple[float, WorkbayGeometry]] = []
    closed_candidates = 0
    for first in range(len(segments)):
        for second in range(first + 1, len(segments)):
            for rear_index in range(len(segments)):
                if rear_index in (first, second):
                    continue
                candidate = _u_candidate(
                    segments[first],
                    segments[second],
                    segments[rear_index],
                    config,
                )
                if candidate is None:
                    continue
                geometry, score = candidate
                selected = {first, second, rear_index}
                remaining = [
                    segment for index, segment in enumerate(segments)
                    if index not in selected
                ]
                if _has_closing_wall(geometry, remaining, config):
                    closed_candidates += 1
                    continue
                candidates.append((score, geometry))

    diagnostics["candidate_count"] = len(candidates)
    diagnostics["closed_candidate_count"] = closed_candidates
    if not candidates:
        reason = "closed_bay_detected" if closed_candidates else "u_shape_not_found"
        return DetectionResult(None, False, reason, diagnostics)

    geometry = max(candidates, key=lambda item: item[0])[1]
    accepted, reason, validation = _validate_geometry(geometry, config)
    geometry = WorkbayGeometry(
        left_wall=geometry.left_wall,
        rear_wall=geometry.rear_wall,
        right_wall=geometry.right_wall,
        rear_left_corner=geometry.rear_left_corner,
        rear_right_corner=geometry.rear_right_corner,
        entrance_left=geometry.entrance_left,
        entrance_right=geometry.entrance_right,
        entrance_direction=geometry.entrance_direction,
        bay_polygon=geometry.bay_polygon,
        confidence=geometry.confidence,
        validation=validation,
    )
    diagnostics["selected_geometry"] = geometry.to_dict()
    return DetectionResult(geometry, accepted, reason, diagnostics)


def generate_wall_goals(
    geometry: WorkbayGeometry,
    grid: OccupancyGridData,
    current_pose: Sequence[float],
    config: GeometryConfig,
) -> List[GoalCandidate]:
    """Generate ordered wall goals and label every map safety rejection.

    Checks cover known-free centre cells, footprint plus inflation clearance,
    and a swept path from the previous accepted goal.  Nav2 reachability is
    intentionally left to the manager's standard planner/action interfaces.
    """

    if len(current_pose) < 2:
        raise ValueError("current_pose must contain x and y")
    current = (float(current_pose[0]), float(current_pose[1]))
    interior = _polygon_centroid(geometry.bay_polygon)
    route = (
        (
            "left_wall",
            geometry.left_wall,
            geometry.entrance_left,
            geometry.rear_left_corner,
            config.entrance_clearance,
            config.corner_clearance,
        ),
        (
            "rear_wall",
            geometry.rear_wall,
            geometry.rear_left_corner,
            geometry.rear_right_corner,
            config.corner_clearance,
            config.corner_clearance,
        ),
        (
            "right_wall",
            geometry.right_wall,
            geometry.rear_right_corner,
            geometry.entrance_right,
            config.corner_clearance,
            config.entrance_clearance,
        ),
    )

    candidates: List[GoalCandidate] = []
    previous = current
    accepted_points: List[Point2] = []
    for wall_name, wall, route_start, route_end, start_gap, end_gap in route:
        samples = _sample_segment(
            route_start,
            route_end,
            start_gap,
            end_gap,
            config.goal_spacing,
        )
        direction = _unit(np.asarray(route_end) - np.asarray(route_start))
        yaw = math.atan2(float(direction[1]), float(direction[0]))
        wall_midpoint = 0.5 * (
            np.asarray(wall.start) + np.asarray(wall.end)
        )
        normal = _unit(np.asarray(interior) - wall_midpoint)
        for sample in samples:
            point_array = np.asarray(sample) + normal * config.wall_follow_distance
            point = (float(point_array[0]), float(point_array[1]))
            reason = _clearance_reason(point, grid, config)
            if reason is None:
                reason = _path_reason(previous, point, grid, config)
            if reason is None and any(
                _distance(point, existing) < config.minimum_goal_separation
                for existing in accepted_points
            ):
                reason = "duplicate_goal"
            safe = reason is None
            if safe:
                accepted_points.append(point)
                previous = point
            candidates.append(GoalCandidate(
                point[0],
                point[1],
                yaw,
                wall_name,
                len(candidates),
                safe,
                "safe" if safe else str(reason),
            ))
    return candidates


def provisional_geometry_is_usable(
    result: DetectionResult,
    config: GeometryConfig,
) -> bool:
    """Return whether incomplete evidence is safe enough to seed exploration.

    Multi-position observations and stability are deliberately final-save
    gates, not prerequisites for generating the first map-checked targets.
    """

    if result.geometry is None:
        return False
    allowed_reasons = {
        "accepted",
        "insufficient_observations",
        "insufficient_observer_positions",
        "insufficient_wall_coverage",
        "insufficient_wall_confidence",
    }
    if result.reason not in allowed_reasons:
        return False
    geometry = result.geometry
    rear_width = _distance(
        geometry.rear_left_corner, geometry.rear_right_corner
    )
    entrance_width = _distance(
        geometry.entrance_left, geometry.entrance_right
    )
    return bool(
        len(geometry.walls) == 3
        and all(
            wall.length >= config.minimum_wall_length
            and wall.rmse <= config.maximum_line_residual
            for wall in geometry.walls
        )
        and rear_width >= config.minimum_bay_width
        and entrance_width >= config.minimum_bay_width
    )


def _normalise_observations(observations: Any) -> _ObservationTable:
    if isinstance(observations, np.ndarray):
        array = np.asarray(observations)
        if array.ndim != 2 or array.shape[1] not in (2, 3, 5):
            raise ValueError("numpy observations must have shape N x 2, 3, or 5")
        points = np.asarray(array[:, :2], dtype=float)
        if array.shape[1] >= 3:
            identifiers = tuple(array[:, 2].tolist())
        else:
            identifiers = tuple(range(len(array)))
        if array.shape[1] == 5:
            observer_positions = np.asarray(array[:, 3:5], dtype=float)
        else:
            observer_positions = np.full((len(array), 2), np.nan)
    else:
        point_rows: List[Point2] = []
        identifiers_list: List[Any] = []
        observer_rows: List[Point2] = []
        for index, item in enumerate(observations):
            if isinstance(item, ObservationPoint):
                row = item
            elif isinstance(item, Mapping):
                row = ObservationPoint(
                    float(item["x"]),
                    float(item["y"]),
                    item.get("observation_id", index),
                    float(item.get("observer_x", math.nan)),
                    float(item.get("observer_y", math.nan)),
                )
            elif isinstance(item, Sequence) and len(item) in (2, 3, 5):
                row = ObservationPoint(
                    float(item[0]),
                    float(item[1]),
                    item[2] if len(item) >= 3 else index,
                    float(item[3]) if len(item) == 5 else math.nan,
                    float(item[4]) if len(item) == 5 else math.nan,
                )
            else:
                raise TypeError("unsupported observation at index %d" % index)
            point_rows.append((float(row.x), float(row.y)))
            identifiers_list.append(row.observation_id)
            observer_rows.append((float(row.observer_x), float(row.observer_y)))
        points = np.asarray(point_rows, dtype=float)
        identifiers = tuple(identifiers_list)
        observer_positions = np.asarray(observer_rows, dtype=float)

    if len(points) == 0:
        raise ValueError("observations are empty")
    if not np.isfinite(points).all():
        raise ValueError("point coordinates must be finite")
    return _ObservationTable(points, identifiers, observer_positions)


def _extract_segments(
    table: _ObservationTable,
    config: GeometryConfig,
) -> List[WallLine]:
    rng = np.random.default_rng(config.random_seed)
    remaining = np.arange(len(table.points), dtype=int)
    segments: List[WallLine] = []
    minimum = max(config.ransac_min_inliers, config.minimum_segment_points)

    while len(remaining) >= minimum:
        local_points = table.points[remaining]
        best_mask: Optional[np.ndarray] = None
        best_score = (-1, -1.0)
        for _ in range(config.ransac_iterations):
            chosen = rng.choice(len(local_points), size=2, replace=False)
            first = local_points[chosen[0]]
            second = local_points[chosen[1]]
            delta = second - first
            norm = float(np.linalg.norm(delta))
            if norm <= np.finfo(float).eps:
                continue
            direction = delta / norm
            distances = np.abs(_cross_2d(local_points - first, direction))
            mask = distances <= config.ransac_distance_threshold
            count = int(mask.sum())
            if count < minimum:
                continue
            projections = (local_points[mask] - first) @ direction
            span = float(np.ptp(projections))
            score = (count, span)
            if score > best_score:
                best_score = score
                best_mask = mask
        if best_mask is None:
            break

        line_indices = remaining[best_mask]
        refined = _fit_line(table.points[line_indices])
        distances = _line_distances(
            table.points[remaining], refined[0], refined[1]
        )
        refined_mask = distances <= config.ransac_distance_threshold
        line_indices = remaining[refined_mask]
        origin, direction = _fit_line(table.points[line_indices])
        projections = (table.points[line_indices] - origin) @ direction
        order = np.argsort(projections)
        ordered_indices = line_indices[order]
        ordered_projections = projections[order]
        boundaries = np.flatnonzero(
            np.diff(ordered_projections) > config.segment_split_gap
        ) + 1
        for chunk in np.split(ordered_indices, boundaries):
            # Keep short subsegments from a well-supported RANSAC line so the
            # merge stage can reconnect small occlusion/gap fragments.  The
            # parent line already met ``minimum_segment_points``.
            if len(chunk) < 2:
                continue
            segment = _make_wall_line(chunk, table, config)
            if segment.length >= config.minimum_segment_length:
                segments.append(segment)
        remaining = remaining[~refined_mask]

    return _merge_segments(segments, table, config)


def _make_wall_line(
    point_indices: Iterable[int],
    table: _ObservationTable,
    config: GeometryConfig,
) -> WallLine:
    indices = np.asarray(sorted(set(int(item) for item in point_indices)), dtype=int)
    points = table.points[indices]
    origin, direction = _fit_line(points)
    projections = (points - origin) @ direction
    start_array = origin + direction * float(projections.min())
    end_array = origin + direction * float(projections.max())
    distances = _line_distances(points, origin, direction)
    rmse = float(np.sqrt(np.mean(np.square(distances))))
    length = float(np.ptp(projections))
    observation_ids = tuple(
        sorted(
            {table.observation_ids[index] for index in indices},
            key=str,
        )
    )
    observer_count = _observer_position_count(indices, table, config)
    coverage = _line_coverage(projections, length, config.coverage_bin_size)
    fit_score = max(
        0.0,
        1.0 - rmse / max(config.ransac_distance_threshold, 1.0e-9),
    )
    observation_score = min(
        1.0, len(observation_ids) / config.minimum_observation_count
    )
    observer_score = min(
        1.0,
        observer_count / config.minimum_observer_position_count,
    )
    length_score = min(1.0, length / config.minimum_wall_length)
    confidence = float(np.mean((
        fit_score,
        coverage,
        observation_score,
        observer_score,
        length_score,
    )))
    return WallLine(
        _point(start_array),
        _point(end_array),
        confidence,
        len(observation_ids),
        observer_count,
        coverage,
        len(indices),
        rmse,
        observation_ids,
        tuple(indices.tolist()),
    )


def _merge_segments(
    segments: List[WallLine],
    table: _ObservationTable,
    config: GeometryConfig,
) -> List[WallLine]:
    merged = list(segments)
    changed = True
    while changed:
        changed = False
        for first_index in range(len(merged)):
            for second_index in range(first_index + 1, len(merged)):
                first = merged[first_index]
                second = merged[second_index]
                if not _segments_mergeable(first, second, config):
                    continue
                indices = first._point_indices + second._point_indices
                replacement = _make_wall_line(indices, table, config)
                merged = [
                    item for index, item in enumerate(merged)
                    if index not in (first_index, second_index)
                ]
                merged.append(replacement)
                changed = True
                break
            if changed:
                break
    ordered = sorted(merged, key=lambda segment: segment.length, reverse=True)
    return ordered[:config.maximum_candidate_lines]


def _segments_mergeable(
    first: WallLine,
    second: WallLine,
    config: GeometryConfig,
) -> bool:
    first_direction = _wall_direction(first)
    second_direction = _wall_direction(second)
    if _undirected_angle(first_direction, second_direction) > math.radians(
        config.wall_angle_tolerance
    ):
        return False
    first_start = np.asarray(first.start)
    normal = np.asarray((-first_direction[1], first_direction[0]))
    separation = max(
        abs(float(np.dot(np.asarray(second.start) - first_start, normal))),
        abs(float(np.dot(np.asarray(second.end) - first_start, normal))),
    )
    if separation > config.wall_merge_distance:
        return False
    first_interval = sorted((
        0.0,
        float(np.dot(np.asarray(first.end) - first_start, first_direction)),
    ))
    second_interval = sorted((
        float(np.dot(np.asarray(second.start) - first_start, first_direction)),
        float(np.dot(np.asarray(second.end) - first_start, first_direction)),
    ))
    gap = max(
        first_interval[0] - second_interval[1],
        second_interval[0] - first_interval[1],
        0.0,
    )
    return gap <= config.wall_merge_distance


def _u_candidate(
    first_side: WallLine,
    second_side: WallLine,
    rear: WallLine,
    config: GeometryConfig,
) -> Optional[Tuple[WorkbayGeometry, float]]:
    first_direction = _wall_direction(first_side)
    second_direction = _wall_direction(second_side)
    rear_direction = _wall_direction(rear)
    parallel_error = _undirected_angle(first_direction, second_direction)
    if parallel_error > math.radians(config.parallel_angle_tolerance):
        return None
    perpendicular_errors = (
        abs(math.pi / 2.0 - _undirected_angle(first_direction, rear_direction)),
        abs(math.pi / 2.0 - _undirected_angle(second_direction, rear_direction)),
    )
    if max(perpendicular_errors) > math.radians(
        config.perpendicular_angle_tolerance
    ):
        return None

    first_corner = _line_intersection(first_side, rear)
    second_corner = _line_intersection(second_side, rear)
    if first_corner is None or second_corner is None:
        return None
    corner_errors = (
        _nearest_endpoint_distance(first_side, first_corner),
        _nearest_endpoint_distance(second_side, second_corner),
        _nearest_endpoint_distance(rear, first_corner),
        _nearest_endpoint_distance(rear, second_corner),
    )
    if max(corner_errors) > config.corner_tolerance:
        return None
    if _distance(first_corner, second_corner) < config.minimum_bay_width:
        return None

    first_entrance = _far_endpoint(first_side, first_corner)
    second_entrance = _far_endpoint(second_side, second_corner)
    first_outward = _unit(np.asarray(first_entrance) - np.asarray(first_corner))
    second_outward = _unit(np.asarray(second_entrance) - np.asarray(second_corner))
    if float(np.dot(first_outward, second_outward)) <= 0.0:
        return None
    outward = _unit(first_outward + second_outward)
    if np.linalg.norm(outward) <= np.finfo(float).eps:
        return None

    rear_midpoint = 0.5 * (
        np.asarray(first_corner) + np.asarray(second_corner)
    )
    first_relative = np.asarray(first_corner) - rear_midpoint
    inward = -outward
    first_is_left = _cross_scalar(inward, first_relative) > 0.0
    if first_is_left:
        left_source, right_source = first_side, second_side
        left_corner, right_corner = first_corner, second_corner
        entrance_left, entrance_right = first_entrance, second_entrance
    else:
        left_source, right_source = second_side, first_side
        left_corner, right_corner = second_corner, first_corner
        entrance_left, entrance_right = second_entrance, first_entrance

    left_wall = _replace_endpoints(left_source, left_corner, entrance_left)
    rear_wall = _replace_endpoints(rear, left_corner, right_corner)
    right_wall = _replace_endpoints(right_source, right_corner, entrance_right)
    confidence = float(np.mean((
        left_wall.confidence,
        rear_wall.confidence,
        right_wall.confidence,
    )))
    angular_score = 1.0 - min(
        1.0,
        (
            parallel_error
            + perpendicular_errors[0]
            + perpendicular_errors[1]
        )
        / max(
            math.radians(
                config.parallel_angle_tolerance
                + 2.0 * config.perpendicular_angle_tolerance
            ),
            1.0e-9,
        ),
    )
    corner_score = 1.0 - min(
        1.0,
        max(corner_errors) / config.corner_tolerance,
    )
    score = float(np.mean((confidence, angular_score, corner_score)))
    geometry = WorkbayGeometry(
        left_wall,
        rear_wall,
        right_wall,
        _point(left_corner),
        _point(right_corner),
        _point(entrance_left),
        _point(entrance_right),
        _point(outward),
        (
            _point(entrance_left),
            _point(left_corner),
            _point(right_corner),
            _point(entrance_right),
        ),
        confidence,
        {},
    )
    return geometry, score


def _has_closing_wall(
    geometry: WorkbayGeometry,
    remaining: Iterable[WallLine],
    config: GeometryConfig,
) -> bool:
    rear_direction = _wall_direction(geometry.rear_wall)
    entrance_left = np.asarray(geometry.entrance_left)
    entrance_right = np.asarray(geometry.entrance_right)
    entrance_axis = _unit(entrance_right - entrance_left)
    entrance_width = float(np.linalg.norm(entrance_right - entrance_left))
    if entrance_width <= np.finfo(float).eps:
        return True
    intervals = []
    for segment in remaining:
        if _undirected_angle(_wall_direction(segment), rear_direction) > math.radians(
            config.wall_angle_tolerance
        ):
            continue
        line_origin = np.asarray(segment.start)
        line_direction = _wall_direction(segment)
        normal = np.asarray((-line_direction[1], line_direction[0]))
        entrance_points = (entrance_left, entrance_right)
        distances = [
            abs(float(np.dot(point - line_origin, normal)))
            for point in entrance_points
        ]
        if max(distances) > config.entrance_closure_tolerance:
            continue
        projections = sorted((
            float(np.dot(np.asarray(segment.start) - entrance_left, entrance_axis)),
            float(np.dot(np.asarray(segment.end) - entrance_left, entrance_axis)),
        ))
        lower = max(0.0, projections[0])
        upper = min(entrance_width, projections[1])
        if upper > lower:
            intervals.append((lower, upper))
    if not intervals:
        return False
    intervals.sort()
    merged = [list(intervals[0])]
    for lower, upper in intervals[1:]:
        if lower <= merged[-1][1] + config.entrance_closure_tolerance:
            merged[-1][1] = max(merged[-1][1], upper)
        else:
            merged.append([lower, upper])
    covered = sum(upper - lower for lower, upper in merged)
    spans_entrance = (
        merged[0][0] <= config.entrance_closure_tolerance
        and merged[-1][1]
        >= entrance_width - config.entrance_closure_tolerance
    )
    return bool(
        spans_entrance
        and covered / entrance_width
        >= config.entrance_closure_minimum_coverage
    )


def _validate_geometry(
    geometry: WorkbayGeometry,
    config: GeometryConfig,
) -> Tuple[bool, str, Mapping[str, Any]]:
    walls = geometry.walls
    checks = {
        "three_stable_walls": len(walls) == 3,
        "minimum_wall_length": all(
            wall.length >= config.minimum_wall_length for wall in walls
        ),
        "minimum_observation_count": all(
            wall.observation_count >= config.minimum_observation_count
            for wall in walls
        ),
        "minimum_observer_position_count": all(
            wall.observer_position_count
            >= config.minimum_observer_position_count
            for wall in walls
        ),
        "minimum_wall_coverage": all(
            wall.coverage >= config.minimum_wall_coverage for wall in walls
        ),
        "minimum_wall_confidence": all(
            wall.confidence >= config.minimum_wall_confidence for wall in walls
        ),
        "maximum_line_residual": all(
            wall.rmse <= config.maximum_line_residual for wall in walls
        ),
        "rear_corners_present": (
            _distance(geometry.rear_left_corner, geometry.rear_right_corner)
            >= config.minimum_segment_length
        ),
        "open_entrance_present": (
            _distance(geometry.entrance_left, geometry.entrance_right)
            >= config.minimum_segment_length
        ),
    }
    reason_order = (
        ("minimum_wall_length", "wall_too_short"),
        ("minimum_observation_count", "insufficient_observations"),
        (
            "minimum_observer_position_count",
            "insufficient_observer_positions",
        ),
        ("minimum_wall_coverage", "insufficient_wall_coverage"),
        ("minimum_wall_confidence", "insufficient_wall_confidence"),
        ("maximum_line_residual", "excessive_line_residual"),
        ("rear_corners_present", "rear_corners_unstable"),
        ("open_entrance_present", "open_entrance_not_found"),
    )
    accepted = all(checks.values())
    reason = "accepted"
    for check, failure_reason in reason_order:
        if not checks[check]:
            reason = failure_reason
            break
    validation: Dict[str, Any] = dict(checks)
    validation["accepted"] = accepted
    validation["reason"] = reason
    validation["wall_observation_counts"] = {
        "left": geometry.left_wall.observation_count,
        "rear": geometry.rear_wall.observation_count,
        "right": geometry.right_wall.observation_count,
    }
    validation["wall_observer_position_counts"] = {
        "left": geometry.left_wall.observer_position_count,
        "rear": geometry.rear_wall.observer_position_count,
        "right": geometry.right_wall.observer_position_count,
    }
    validation["wall_coverages"] = {
        "left": geometry.left_wall.coverage,
        "rear": geometry.rear_wall.coverage,
        "right": geometry.right_wall.coverage,
    }
    return accepted, reason, validation


def _fit_line(points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    origin = np.mean(points, axis=0)
    _, _, vectors = np.linalg.svd(points - origin, full_matrices=False)
    direction = vectors[0]
    if direction[0] < 0.0 or (
        abs(float(direction[0])) < 1.0e-12 and direction[1] < 0.0
    ):
        direction = -direction
    return origin, _unit(direction)


def _line_distances(
    points: np.ndarray,
    origin: np.ndarray,
    direction: np.ndarray,
) -> np.ndarray:
    return np.abs(_cross_2d(points - origin, direction))


def _line_coverage(
    projections: np.ndarray,
    length: float,
    bin_size: float,
) -> float:
    if length <= np.finfo(float).eps:
        return 0.0
    bin_count = max(1, int(math.ceil(length / bin_size)))
    relative = projections - float(projections.min())
    occupied = np.unique(
        np.minimum((relative / bin_size).astype(int), bin_count - 1)
    )
    return min(1.0, len(occupied) / bin_count)


def _observer_position_count(
    indices: np.ndarray,
    table: _ObservationTable,
    config: GeometryConfig,
) -> int:
    by_observation: Dict[Any, List[np.ndarray]] = {}
    for index in indices:
        position = table.observer_positions[index]
        if np.isfinite(position).all():
            by_observation.setdefault(
                table.observation_ids[index], []
            ).append(position)
    if not by_observation:
        return len({table.observation_ids[index] for index in indices})
    positions = [
        np.mean(np.asarray(group), axis=0)
        for group in by_observation.values()
    ]
    clusters: List[np.ndarray] = []
    for position in positions:
        if all(
            float(np.linalg.norm(position - existing))
            >= config.minimum_observer_separation
            for existing in clusters
        ):
            clusters.append(position)
    return len(clusters)


def _line_intersection(
    first: WallLine,
    second: WallLine,
) -> Optional[Point2]:
    first_point = np.asarray(first.start)
    second_point = np.asarray(second.start)
    first_direction = _wall_direction(first)
    second_direction = _wall_direction(second)
    denominator = _cross_scalar(first_direction, second_direction)
    if abs(denominator) <= 1.0e-9:
        return None
    distance = _cross_scalar(
        second_point - first_point,
        second_direction,
    ) / denominator
    return _point(first_point + distance * first_direction)


def _nearest_endpoint_distance(wall: WallLine, point: Point2) -> float:
    return min(_distance(wall.start, point), _distance(wall.end, point))


def _far_endpoint(wall: WallLine, point: Point2) -> Point2:
    if _distance(wall.start, point) >= _distance(wall.end, point):
        return wall.start
    return wall.end


def _replace_endpoints(
    source: WallLine,
    start: Point2,
    end: Point2,
) -> WallLine:
    return WallLine(
        _point(start),
        _point(end),
        source.confidence,
        source.observation_count,
        source.observer_position_count,
        source.coverage,
        source.inlier_count,
        source.rmse,
        source.observation_ids,
        source._point_indices,
    )


def _sample_segment(
    start: Point2,
    end: Point2,
    start_clearance: float,
    end_clearance: float,
    spacing: float,
) -> List[Point2]:
    delta = np.asarray(end) - np.asarray(start)
    length = float(np.linalg.norm(delta))
    usable = length - start_clearance - end_clearance
    if usable < 0.0:
        return []
    direction = _unit(delta)
    count = max(1, int(math.floor(usable / spacing)) + 1)
    distances = np.linspace(start_clearance, length - end_clearance, count)
    return [_point(np.asarray(start) + direction * value) for value in distances]


def _clearance_reason(
    point: Point2,
    grid: OccupancyGridData,
    config: GeometryConfig,
) -> Optional[str]:
    column, row = grid.world_to_cell(*point)
    if not (0 <= column < grid.width and 0 <= row < grid.height):
        return "out_of_bounds"
    value = int(grid.array[row, column])
    if value == config.occupancy_unknown_value:
        return "unknown_space"
    if value > config.occupancy_free_threshold:
        return "occupied_space"

    radius = config.robot_radius + config.inflation_margin
    cells = int(math.ceil(radius / grid.resolution))
    for candidate_row in range(row - cells, row + cells + 1):
        for candidate_column in range(column - cells, column + cells + 1):
            if not (
                0 <= candidate_column < grid.width
                and 0 <= candidate_row < grid.height
            ):
                return "clearance_out_of_bounds"
            cell_point = grid.cell_to_world(candidate_column, candidate_row)
            if _distance(point, cell_point) > radius + grid.resolution * 0.71:
                continue
            candidate_value = int(grid.array[candidate_row, candidate_column])
            if candidate_value == config.occupancy_unknown_value:
                return "clearance_unknown_space"
            if candidate_value > config.occupancy_free_threshold:
                return "insufficient_obstacle_clearance"
    return None


def _path_reason(
    start: Point2,
    end: Point2,
    grid: OccupancyGridData,
    config: GeometryConfig,
) -> Optional[str]:
    distance = _distance(start, end)
    step = min(config.path_check_step, grid.resolution * 0.5)
    sample_count = max(1, int(math.ceil(distance / step)))
    for fraction in np.linspace(0.0, 1.0, sample_count + 1):
        point = (
            start[0] + (end[0] - start[0]) * float(fraction),
            start[1] + (end[1] - start[1]) * float(fraction),
        )
        reason = _clearance_reason(point, grid, config)
        if reason is not None:
            return "path_%s" % reason
    return None


def _geometry_change(
    previous: WorkbayGeometry,
    current: WorkbayGeometry,
) -> Tuple[float, float]:
    position_changes: List[float] = []
    angle_changes: List[float] = []
    for previous_wall, current_wall in zip(previous.walls, current.walls):
        direct = max(
            _distance(previous_wall.start, current_wall.start),
            _distance(previous_wall.end, current_wall.end),
        )
        reverse = max(
            _distance(previous_wall.start, current_wall.end),
            _distance(previous_wall.end, current_wall.start),
        )
        position_changes.append(min(direct, reverse))
        angle_changes.append(_undirected_angle(
            _wall_direction(previous_wall),
            _wall_direction(current_wall),
        ))
    for previous_point, current_point in zip(
        (
            previous.rear_left_corner,
            previous.rear_right_corner,
            previous.entrance_left,
            previous.entrance_right,
        ),
        (
            current.rear_left_corner,
            current.rear_right_corner,
            current.entrance_left,
            current.entrance_right,
        ),
    ):
        position_changes.append(_distance(previous_point, current_point))
    return max(position_changes), max(angle_changes)


def _polygon_centroid(points: Sequence[Point2]) -> Point2:
    return _point(np.mean(np.asarray(points, dtype=float), axis=0))


def _wall_direction(wall: WallLine) -> np.ndarray:
    return _unit(np.asarray(wall.end) - np.asarray(wall.start))


def _unit(vector: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm <= np.finfo(float).eps:
        return np.zeros(2, dtype=float)
    return np.asarray(vector, dtype=float) / norm


def _undirected_angle(first: np.ndarray, second: np.ndarray) -> float:
    cosine = min(1.0, max(-1.0, abs(float(np.dot(first, second)))))
    return math.acos(cosine)


def _cross_2d(vectors: np.ndarray, direction: np.ndarray) -> np.ndarray:
    return vectors[..., 0] * direction[1] - vectors[..., 1] * direction[0]


def _cross_scalar(first: np.ndarray, second: np.ndarray) -> float:
    return float(first[0] * second[1] - first[1] * second[0])


def _distance(first: Sequence[float], second: Sequence[float]) -> float:
    return float(np.linalg.norm(np.asarray(first) - np.asarray(second)))


def _point(value: Sequence[float]) -> Point2:
    return float(value[0]), float(value[1])


__all__ = [
    "DetectionResult",
    "GeometryConfig",
    "GeometryStabilityTracker",
    "GoalCandidate",
    "ObservationPoint",
    "OccupancyGridData",
    "StabilityStatus",
    "WallLine",
    "WorkbayGeometry",
    "detect_workbay",
    "generate_wall_goals",
]
