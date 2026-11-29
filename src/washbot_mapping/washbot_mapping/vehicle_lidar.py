"""Register new scan returns to the empty map and fit the visible faces of one parked body.

Inputs use metres in map. Each scan is projected with the map<-laser transform
at its acquisition time. Empty ranges, when supplied, are measured from the
same station and bearing indices. A geometric candidate has no visual class.
"""

from dataclasses import dataclass
from itertools import product
import math

import cv2
import numpy as np

from .envelope_polygon import envelope_corners


def _points(scan):
    p = np.asarray(scan["points_m"], dtype=float).reshape(-1, 2)
    if not np.isfinite(p).all():
        raise ValueError("projected hits must be finite map XY points")
    return p


def new_returns(observation, grid):
    """Return changed known-free hit XY and their zero-based scan indices.

    The pairing threshold covers two map cells and scan quantization. Without
    a measured empty scan, exclude an expanded raster wall band for map/TF
    registration error. Unknown map cells have no empty-scene evidence.
    """
    if observation["frame_id"] != "map":
        raise ValueError("laser endpoints require frame_id=map")
    changed, sources = [], []
    spacing = grid.resolution
    wall_distance = None
    for index, scan in enumerate(observation["scans"]):
        points = _points(scan)
        uv = np.floor(grid.map_to_pixel(points) + 0.5).astype(int)
        u, v = uv.T
        keep = (u >= 0) & (u < grid.width) & (v >= 0) & (v < grid.height)
        on_map = np.flatnonzero(keep)
        keep[on_map] &= grid.data[v[on_map], u[on_map]] == 0
        if scan.get("empty_ranges_m") is None:
            if wall_distance is None:
                wall_distance = (
                    cv2.distanceTransform(
                        (grid.data != 100).astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE
                    )
                    * spacing
                )
            keep[on_map] &= wall_distance[v[on_map], u[on_map]] > 2.5 * spacing
        else:
            indices = np.asarray(scan["beam_indices"], dtype=int)
            empty = np.asarray(scan["empty_ranges_m"], dtype=float)
            now = np.asarray(scan["ranges_m"], dtype=float)
            if (
                now.ndim != 1
                or now.shape != empty.shape
                or indices.shape != (len(points),)
                or np.any(indices < 0)
                or np.any(indices >= len(now))
            ):
                raise ValueError("paired rays and projected beam indices do not match")
            empty_origin = scan.get("empty_origin_m")
            if empty_origin is not None:
                station_drift = np.linalg.norm(np.subtract(empty_origin, scan["origin_m"]))
                if not np.isfinite(station_drift) or station_drift > spacing:
                    raise ValueError("paired empty scan requires the same stationary sensor origin")
            if "empty_map_from_laser" in scan:
                previous = np.asarray(scan["empty_map_from_laser"]["quaternion_xyzw"])
                current = np.asarray(scan["map_from_laser"]["quaternion_xyzw"])
                cosine = abs(float(previous @ current))
                if not np.isfinite(cosine) or 2 * math.acos(min(1.0, cosine)) > 0.01:
                    raise ValueError("Paired empty scan requires the same sensor bearing")
            # null in the finite JSON scan denotes no hit up to maximum range.
            background = np.where(np.isfinite(empty), empty, np.inf)[indices]
            keep &= background - now[indices] > 2 * spacing
        changed.append(points[keep])
        sources.append(np.full(int(keep.sum()), index, dtype=int))
    if not changed:
        return np.empty((0, 2)), np.empty(0, dtype=int)
    return np.concatenate(changed), np.concatenate(sources)


@dataclass
class Line:
    points: np.ndarray
    scan: int
    tangent: np.ndarray
    span: float


def _scan_lines(points, sources, origins, spacing):
    """Split azimuth-ordered returns at gaps and at visible rectangle corners."""
    lines = []
    for scan in np.unique(sources):
        q = points[sources == scan]
        if len(q) < 4:
            continue
        rel = q - origins[scan]
        ordered = q[np.argsort(np.arctan2(rel[:, 1], rel[:, 0]))]
        gaps = np.linalg.norm(ordered - np.roll(ordered, 1, axis=0), axis=1)
        ordered = np.roll(ordered, -int(np.argmax(gaps)), axis=0)
        breaks = np.linalg.norm(np.diff(ordered, axis=0), axis=1) > max(0.28, 7 * spacing)
        for run in np.split(ordered, np.flatnonzero(breaks) + 1):
            if len(run) < 4:
                continue
            vertices = cv2.approxPolyDP(run.astype("float32"), spacing * 0.8, False).reshape(-1, 2)
            cuts = [int(np.argmin(np.linalg.norm(run - v, axis=1))) for v in vertices]
            for first, last in zip(cuts, cuts[1:]):
                hits = run[first : last + 1]
                if len(hits) < 4:
                    continue
                tx, ty, x, y = cv2.fitLine(hits, cv2.DIST_L2, 0, 0.001, 0.001).ravel()
                tangent = np.array([tx, ty], dtype=float)
                span = float(np.ptp(hits @ tangent))
                residual = np.abs((hits - [x, y]) @ [-ty, tx])
                if span >= max(0.22, 4 * spacing) and residual.mean() <= spacing:
                    lines.append(Line(hits, int(scan), tangent, span))
    return lines


def _axis_heading(lines, bay_yaw):
    # The fourth angular harmonic identifies orthogonal faces without having
    # to label a segment as a bumper or a side. A short independent box has
    # less influence than a long run on a vehicle.
    angles = np.array([math.atan2(*line.tangent[::-1]) for line in lines])
    weights = np.array([line.span**2 for line in lines])
    agreement = np.cos(4 * (angles[:, None] - angles)) >= math.cos(math.radians(4 * 10))
    support = agreement[np.argmax(agreement @ weights)]
    folded = np.angle(np.sum(weights[support] * np.exp(4j * angles[support]))) / 4
    return folded + round((bay_yaw - folded) / (math.pi / 2)) * math.pi / 2


def _runs(values, gap):
    """Merge 1-D observed intervals, retaining gaps at the map scale."""
    intervals = []
    for lo, hi in sorted(values):
        if intervals and lo <= intervals[-1][1] + gap:
            intervals[-1][1] = max(hi, intervals[-1][1])
        else:
            intervals.append([lo, hi])
    return intervals


@dataclass
class Face:
    coordinate: float
    spans: list
    hits: np.ndarray
    scan_ids: list
    brackets: tuple


def _face_groups(lines, axes, origins, scans, spacing):
    local_origins = origins @ axes
    local_scans = [scan @ axes for scan in scans]
    groups = [[] for _ in range(4)]
    for line in lines:
        cosine = line.tangent @ axes
        tangent = int(np.argmax(np.abs(cosine)))
        if abs(cosine[tangent]) < math.cos(math.radians(10)):
            continue
        normal = 1 - tangent
        hits = line.points @ axes
        coordinate = np.median(hits[:, normal])
        # First returns belong to faces whose exterior half-plane contains
        # their sensor. A single visible side uniquely selects which direction
        # to extrapolate the missing parallel face.
        side = int(local_origins[line.scan, normal] > coordinate)
        groups[2 * normal + side].append((coordinate, hits, line.scan))
    result = []
    for slot, rows in enumerate(groups):
        normal, positive = divmod(slot, 2)
        tangent = 1 - normal
        rows.sort(key=lambda v: v[0])
        clusters = []
        for row in rows:
            if not clusters or row[0] - clusters[-1][0][0] > 2.5 * spacing:
                clusters.append([])
            clusters[-1].append(row)
        faces = []
        for cluster in clusters:
            hit = np.concatenate([r[1] for r in cluster])
            coord = float(np.median(hit[:, normal]))
            spans = _runs(
                [(r[1][:, tangent].min(), r[1][:, tangent].max()) for r in cluster], spacing
            )
            free = []
            # Rays that cross the same surface plane and continue at least
            # two cells *in depth* beyond it give an upper bound on a corner.
            # Limiting this to observing stations prevents backside rays from
            # implying a visible front edge.
            ids = sorted({r[2] for r in cluster})
            for scan in ids:
                delta = local_scans[scan] - local_origins[scan]
                depth = coord - local_origins[scan, normal]
                crosses = (delta[:, normal] - depth) * (1 if positive else -1) < -2 * spacing
                if not np.any(crosses):
                    continue
                t = depth / delta[crosses, normal]
                free.extend((local_origins[scan, tangent] + t * delta[crosses, tangent]).tolist())
            free = np.asarray(free)
            brackets = []
            for sign, tip in [(-1, spans[0][0]), (1, spans[-1][1])]:
                gap = sign * (free - tip)
                close = gap[(gap >= 0) & (gap <= max(0.30, 6 * spacing))]
                brackets.append(float(tip + sign * close.min() / 2) if len(close) else None)
            faces.append(Face(coord, spans, hit, ids, brackets))
        faces.sort(key=lambda f: sum(hi - lo for lo, hi in f.spans), reverse=True)
        result.append([None, *faces[:2]])
    return result


def _dimension(low, high, cross, expected, spacing):
    bounds = [low.coordinate if low else None, high.coordinate if high else None]
    original = list(bounds)
    cross = [s for s in cross if s is not None]
    if cross:
        span = [min(f.spans[0][0] for f in cross), max(f.spans[-1][1] for f in cross)]
        for side in (0, 1):
            if bounds[side] is None:
                bracketed = [f.brackets[side] for f in cross if f.brackets[side] is not None]
                if bracketed:
                    candidate = (min if side == 0 else max)(bracketed)
                    if abs(candidate - span[side]) <= max(0.30, spacing * 6):
                        bounds[side] = candidate
    elif low is None and high is None:
        return None
    else:
        span = None
    if None not in bounds:
        source = "opposing_scan_faces" if None not in original else "scan_and_ray_bracket"
    elif bounds == [None, None]:
        middle = sum(span) / 2
        width = max(expected, span[1] - span[0])
        bounds = [middle - width / 2, middle + width / 2]
        source = "size_prior_about_visible_span"
    else:
        missing = int(bounds[1] is None)
        anchor = bounds[1 - missing]
        minimum = abs(span[missing] - anchor) if span else 0.0
        bounds[missing] = anchor + (1 if missing else -1) * max(expected, minimum)
        source = "size_prior_from_visible_face"
    # The selected perpendicular faces must actually be on this rectangle.
    if span and (span[0] < bounds[0] - 3 * spacing or span[1] > bounds[1] + 3 * spacing):
        return None
    return bounds, source


def _canonical(yaw):
    return float((yaw + math.pi / 2) % math.pi - math.pi / 2)


def fit_vehicle(observation, bay, grid, prior):
    """Fit an undirected, scan-supported parked-body rectangle in one bay.

    prior contains fixed length_m and width_m in metres. Only unobserved
    dimensions use these values. Weak single-face orientation hypotheses
    also use the bay long axis to resolve the ninety-degree ambiguity.
    Returns None if no vehicle-scale surface can be associated with the bay.
    """
    sizes = np.array([prior["length_m"], prior["width_m"]], dtype=float)
    if not np.isfinite(sizes).all() or not sizes[0] > sizes[1] > 0:
        raise ValueError("size prior needs length_m > width_m > 0")
    if observation.get("map_id", bay["map_id"]) != bay["map_id"]:
        raise ValueError("laser observation belongs to a different bay map")
    spacing = grid.resolution
    points, sources = new_returns(observation, grid)
    polygon = np.asarray(bay["polygon"], dtype=np.float32)
    selected = np.array(
        [cv2.pointPolygonTest(polygon, tuple(p), True) >= -spacing for p in points], dtype=bool
    )
    points, sources = points[selected], sources[selected]
    origins = np.array([s["origin_m"] for s in observation["scans"]], dtype=float).reshape(-1, 2)
    if not np.isfinite(origins).all():
        raise ValueError("sensor origins must be finite map XY coordinates")
    scans = [_points(s) for s in observation["scans"]]
    lines = _scan_lines(points, sources, origins, spacing)
    if not lines:
        return None
    heading = _axis_heading(lines, bay["yaw"])
    best_score, best = -math.inf, None
    # One observation of a vehicle end and one observation of its flank may
    # have similar spans. Compare both axis assignments against the evidence.
    for yaw in [_canonical(heading), _canonical(heading + math.pi / 2)]:
        c, s = math.cos(yaw), math.sin(yaw)
        axes = np.array([[c, -s], [s, c]])
        choices = _face_groups(lines, axes, origins, scans, spacing)
        for sides in product(*choices):
            if not any(sides):
                continue
            spans = [sum(hi - lo for lo, hi in f.spans) if f else 0.0 for f in sides]
            # Require at least a vehicle-scale contiguous surface before
            # suggesting a body from the empty-map difference alone.
            if max(spans[:2]) < sizes[1] * 0.55 and max(spans[2:]) < sizes[0] * 0.35:
                continue
            dim = [
                _dimension(*sides[:2], sides[2:], sizes[0], spacing),
                _dimension(*sides[2:], sides[:2], sizes[1], spacing),
            ]
            if None in dim:
                continue
            bounds = np.array([d[0] for d in dim])
            length, width = bounds[:, 1] - bounds[:, 0]
            if not (
                length > width
                and sizes[0] * 0.55 <= length <= sizes[0] * 1.5
                and sizes[1] * 0.55 <= width <= sizes[1] * 1.5
            ):
                continue
            center = bounds.mean(axis=1) @ axes.T
            if cv2.pointPolygonTest(polygon, tuple(center), False) < 0:
                continue
            # Count supported perimeter metres once regardless of repeated
            # scans. Geometric evidence takes precedence over orientation or
            # size priors; tiny terms resolve equally supported alternatives.
            axis_agreement = abs(math.cos(yaw - bay["yaw"]))
            size_difference = np.abs(np.log([length, width]) - np.log(sizes)).sum()
            score = sum(spans) + spacing * (axis_agreement - size_difference)
            if score > best_score:
                best_score = score
                best = (yaw, axes, sides, bounds, [d[1] for d in dim], center, length, width)
    if best is None:
        return None
    yaw, axes, sides, bounds, dims, center, length, width = best
    faces, hits, errors = [], [], []
    for slot, face in enumerate(sides):
        normal, positive = divmod(slot, 2)
        tangent = 1 - normal

        def segment(lo, hi):
            local = np.empty((2, 2))
            local[:, normal] = bounds[normal, positive]
            local[:, tangent] = (lo, hi)
            return (local @ axes.T).tolist()

        face_info = dict(
            id=("x-", "x+", "y-", "y+")[slot],
            segment_m=segment(*bounds[tangent]),
            status="estimated",
            observed_segments_m=[],
            estimated_segments_m=[],
            support_points=0,
            support_span_m=0.0,
            scan_indices=[],
        )
        # Gaps between supported strips stay estimated even when another
        # part of the same face was measured at this height.
        extent_min, extent_max = bounds[tangent]
        cursor = extent_min
        if face:
            observed = []
            for lo, hi in face.spans:
                lo, hi = max(lo, extent_min), min(hi, extent_max)
                if hi <= lo:
                    continue
                if lo > cursor:
                    face_info["estimated_segments_m"].append(segment(cursor, lo))
                observed.append((lo, hi))
                cursor = hi
            face_info.update(
                status="observed",
                observed_segments_m=[segment(*ab) for ab in observed],
                support_points=len(face.hits),
                support_span_m=sum(float(hi - lo) for lo, hi in observed),
                scan_indices=face.scan_ids,
            )
            hits.extend(face.hits @ axes.T)
            errors.extend(np.abs(face.hits[:, normal] - bounds[normal, positive]))
        if cursor < extent_max:
            face_info["estimated_segments_m"].append(segment(cursor, extent_max))
        faces.append(face_info)
    faces_seen = sum(bool(f) for f in sides)
    uses_prior = any("prior" in d for d in dims)
    return dict(
        vehicle_id="vehicle_" + bay["id"],
        bay_id=bay["id"],
        map_id=bay["map_id"],
        algorithm_version="empty_map_vehicle_faces_v1",
        frame_id="map",
        stamp_ns=int(observation["stamp_ns"]),
        observation_id=observation["observation_id"],
        source="map_differenced_laserscan",
        semantic_class_status="unconfirmed_geometry_candidate",
        center_m=center.tolist(),
        yaw_rad=yaw,
        length_m=float(length),
        width_m=float(width),
        corners_m=[list(p) for p in envelope_corners(*center, yaw, length, width)],
        axis_convention="undirected_long_axis_mod_pi",
        faces=faces,
        dimension_sources=dict(length_m=dims[0], width_m=dims[1]),
        size_prior_m=dict(length_m=float(sizes[0]), width_m=float(sizes[1])),
        observed_points_m=np.round(hits, 6).tolist(),
        fit_residual_m=float(np.sqrt(np.mean(np.square(errors)))),
        fit_quality=dict(
            observed_faces=faces_seen,
            total_faces=4,
            visible_perimeter_ratio=min(
                1.0, sum(f["support_span_m"] for f in faces) / (2 * (length + width))
            ),
            uses_size_prior=uses_prior,
            p95_normal_error_m=float(np.percentile(errors, 95)),
            ray_supported_dimensions=2 - sum("prior" in d for d in dims),
            uncertainty=(
                "unseen_extent_prior_dependent"
                if uses_prior
                else "scan_sampling_and_map_registration"
            ),
        ),
    )


def independent_obstacles(observation, vehicle, grid):
    """Measured changed cells outside the fitted body, grouped by 8-connectivity.

    An isolated return is preserved if repeated on different scan stamps.
    No unseen rear surface of a separate obstacle is reconstructed.
    """
    hits, ids = new_returns(observation, grid)
    if vehicle is not None:
        corners = np.asarray(vehicle["corners_m"], dtype=np.float32)
        keep = [cv2.pointPolygonTest(corners, tuple(p), True) < -2 * grid.resolution for p in hits]
        hits, ids = hits[np.array(keep, dtype=bool)], ids[np.array(keep, dtype=bool)]
    if not len(hits):
        return []
    uv = np.floor(grid.map_to_pixel(hits) + 0.5).astype(int)
    raster = np.zeros_like(grid.data, dtype=np.uint8)
    raster[uv[:, 1], uv[:, 0]] = 1
    _, groups, stats, _ = cv2.connectedComponentsWithStats(raster, connectivity=8)
    members = {}
    for (u, v), scan in zip(uv, ids):
        members.setdefault((int(u), int(v)), []).append(int(scan))
    cells = []
    for (u, v), scan_indices in sorted(members.items()):
        group = int(groups[v, u])
        scans_seen = sorted(set(scan_indices))
        measurements = {
            (observation["scans"][i].get("clock_session"), observation["scans"][i]["stamp_ns"])
            for i in scans_seen
        }
        if stats[group, cv2.CC_STAT_AREA] < 2 and len(measurements) < 2:
            continue
        polygon = grid.pixel_to_map(
            np.array(
                [[u - 0.5, v - 0.5], [u + 0.5, v - 0.5], [u + 0.5, v + 0.5], [u - 0.5, v + 0.5]]
            )
        ).tolist()
        cells.append(
            dict(
                id=f"scan_cell_{u}_{v}",
                cluster_id=f"scan_object_{group}",
                corners_m=polygon,
                source="scan_return_cell",
                support_points=len(scan_indices),
                scan_indices=scans_seen,
            )
        )
    return cells
