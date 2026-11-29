"""Six independent stationary base poses for a map-frame vehicle and a tool mount.

All XY coordinates and distances are metres. Yaws are radians. S1/S2 address
the two wheels on the +Y side, S3/S4 those on the -Y side. E1/E2 address +X/-X.
+X is the representative of the undirected long axis in [-pi/2, pi/2).
"""

import hashlib
import json
import math
import os
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from time import perf_counter

import numpy as np
import yaml

from .semantic_bays import load_confirmed_bays


ALGORITHM = "vehicle_workpoints/1"
# (Menu 6 feature name, site point ID, wheel slot if present).
FEATURES = {
    "inner_left_wheel": ("S1", "W1"),
    "entrance_left_wheel": ("S2", "W2"),
    "inner_right_wheel": ("S3", "W3"),
    "entrance_right_wheel": ("S4", "W4"),
    "entrance_end": ("E1", None),
    "inner_end": ("E2", None),
}
SLOT_SIGNS = {"W1": (-1, 1), "W2": (1, 1), "W3": (-1, -1), "W4": (1, -1)}
CONTEXT_KEYS = (
    "map_id",
    "frame_id",
    "map_checksums",
    "bay_id",
    "bay_revision",
    "bay_source",
    "bay_sha256",
    "observation_id",
    "stamp_ns",
)
# Floating point comparisons only, in map metres or dimensionless fractions.
EPS = 1e-9


class NoValidWorkpoint(ValueError):
    """No sampled pose passes the existing checks on the requested face."""


def workpoint_summary(rows):
    return {
        "generated_count": len(rows),
        **{
            s + "_count": sum(r["status"] == s for r in rows)
            for s in ("valid", "blocked", "unknown")
        },
    }


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_config(repo_root):
    """Resolve the checked-in tool reference and the existing site costmap footprint."""
    root = Path(repo_root)
    source = "src/carwash_sim/config/vehicle_workpoints.yaml"
    cfg = yaml.safe_load((root / source).read_text())
    nav = root / cfg["nav2_params"]
    profiles = yaml.safe_load(nav.read_text())
    foot = [
        yaml.safe_load(profiles[name][name]["ros__parameters"]["footprint"])
        for name in ("local_costmap", "global_costmap")
    ]
    if foot[0] != foot[1]:
        raise ValueError("Site local and global Nav2 footprints differ")
    mount = cfg["tool"]
    offset = np.asarray(mount["offset_base_m"], dtype=float)
    if (
        not math.isfinite(mount["working_distance_m"])
        or mount["working_distance_m"] <= 0
        or not math.isfinite(mount["axis_yaw_base_rad"])
        or offset.shape != (2,)
        or not np.isfinite(offset).all()
    ):
        raise ValueError("Tool calibration requires finite XY, yaw and a positive distance")
    return {
        **cfg,
        "footprint_m": foot[0],
        "parameter_sources": {source: _sha(root / source), cfg["nav2_params"]: _sha(nav)},
    }


def _rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def _inside(points, rings):
    """Point-in-ring parity, broadcast across independent query polygons."""
    a = rings
    b = np.roll(rings, -1, axis=-2)
    dy = b[..., 1] - a[..., 1]
    x, y = points[..., 0, None], points[..., 1, None]
    at_x = a[..., 0] + (y - a[..., 1]) * (b[..., 0] - a[..., 0]) / np.where(dy, dy, 1)
    return np.sum(((a[..., 1] > y) != (b[..., 1] > y)) & (x < at_x), axis=-1) % 2 == 1


def _vertex_distances(points, starts, edges):
    offset = points - starts
    comp = np.sum(offset * edges, axis=-1) / np.sum(edges * edges, axis=-1)
    closest = offset - np.clip(comp, 0, 1)[..., None] * edges
    return np.sum(closest * closest, axis=-1)


def _polygon_gaps(poly, others):
    """Euclidean polygon distance, zero for touching, containment and edge crossings."""
    # Pair every footprint edge with every obstacle edge, batch over equal-sized rings.
    p, q = poly[None, :, None, :], others[:, None, :, :]
    a = (np.roll(poly, -1, axis=0) - poly)[None, :, None, :]
    b = (np.roll(others, -1, axis=1) - others)[:, None, :, :]
    denominator = _cross(a, b)
    nonparallel = denominator != 0
    denom = np.where(nonparallel, denominator, 1)
    t, u = _cross(q - p, b) / denom, _cross(q - p, a) / denom
    crosses = np.any(nonparallel & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1), axis=(1, 2))
    inside = _inside(poly[0], others) | _inside(others[:, 0], poly)
    nearest = np.minimum(_vertex_distances(p, q, b), _vertex_distances(q, p, a))
    return np.where(crosses | inside, 0, np.sqrt(np.min(nearest, axis=(1, 2))))


class _Obstacles:
    def __init__(self, grid, vehicle, dynamic):
        self.grid = grid
        self.body = np.asarray(vehicle["corners_m"], dtype=float)
        rows, cols = np.where(grid.data == 100)
        self.uv = np.column_stack((cols, rows))
        self.centers = grid.pixel_to_map(self.uv)
        groups = {}
        for i, item in enumerate(dynamic):
            name = item["id"] if isinstance(item, dict) else f"dynamic_{i + 1}"
            ring = np.asarray(item["corners_m"] if isinstance(item, dict) else item, dtype=float)
            if ring.ndim != 2 or ring.shape[1] != 2 or len(ring) < 3 or not np.isfinite(ring).all():
                raise ValueError(f"Invalid map-frame obstacle polygon: {name}")
            if np.any(np.linalg.norm(np.roll(ring, -1, axis=0) - ring, axis=1) == 0):
                raise ValueError(f"Repeated consecutive obstacle vertices: {name}")
            groups.setdefault(len(ring), []).append((name, ring))
        self.dynamic = []
        for items in groups.values():
            names, rings = zip(*items)
            self.dynamic.append((names, np.stack(rings)))

    def clearances(self, foot):
        distances = {
            "vehicle": float(_polygon_gaps(foot, self.body[None, ...])[0]),
            "static": None,
            "dynamic": None,
        }
        nearest_static, nearest_dynamic = None, None
        if len(self.uv):
            mid = foot.mean(axis=0)
            r = np.linalg.norm(foot - mid, axis=1).max() + self.grid.resolution / math.sqrt(2)
            center_d = np.linalg.norm(self.centers - mid, axis=1)
            # A cell past the best upper bound cannot produce the minimum gap.
            uv = self.uv[center_d <= center_d.min() + 2 * r + EPS]
            half = np.array([[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]])
            cells = self.grid.pixel_to_map(uv[:, None, :] + half)
            gaps = _polygon_gaps(foot, cells)
            i = int(np.argmin(gaps))
            distances["static"], nearest_static = float(gaps[i]), uv[i].tolist()
        for names, rings in self.dynamic:
            gaps = _polygon_gaps(foot, rings)
            i = int(np.argmin(gaps))
            gap = float(gaps[i])
            if distances["dynamic"] is None or gap < distances["dynamic"]:
                distances["dynamic"], nearest_dynamic = gap, names[i]
        return distances, nearest_static, nearest_dynamic


def _parts(vehicle, yaw):
    # Reuse the actual site/robot implementations from this source checkout.
    from src.washbot_decision.washbot_decision.rectangle_wheel_stops import rectangle_to_wheel_stops
    from src.washbot_debug_control.washbot_debug_control.dual_bay_core import service_targets

    center = np.asarray(vehicle["center_m"], dtype=float)
    length, width = vehicle["length_m"], vehicle["width_m"]
    rot = _rotation(yaw)
    profile = vehicle.get("axle_geometry")
    if profile is None:
        reference = rectangle_to_wheel_stops(*center, yaw, length, width)
        if not reference.ok:
            raise ValueError(reference.reason)
        wb, track = reference.wheelbase_m, reference.track_m
        axle_x = np.array([-wb / 2, wb / 2])
        provenance = "contour_size_prior:rectangle_to_wheel_stops"
    else:
        provenance = profile["source"]
        wb, track = profile["wheelbase_m"], profile["track_m"]
        axle_x = np.sort(np.asarray(profile.get("axle_x_m", [-wb / 2, wb / 2]), dtype=float))
        if (
            axle_x.shape != (2,)
            or not np.isfinite(axle_x).all()
            or not math.isfinite(wb)
            or wb <= 0
            or abs(axle_x[1] - axle_x[0] - wb) > 1e-6
            or np.max(np.abs(axle_x)) > length / 2
            or not 0 < track <= width
        ):
            raise ValueError("Axle coordinates, wheelbase, track and body dimensions disagree")
    ambiguous = False
    if not math.isclose(-axle_x[0], axle_x[1], abs_tol=EPS):
        orientation = profile.get("axis_yaw_rad")
        if orientation is None:
            ambiguous = True
        else:
            if not math.isfinite(orientation):
                raise ValueError("Axle-profile X direction must be finite")
            alignment = math.cos(orientation - yaw)
            if abs(alignment) <= EPS:
                raise ValueError("Axle-profile X direction is perpendicular to the vehicle axis")
            if alignment < 0:
                axle_x = -axle_x[::-1]
    names = {slot: legacy for legacy, (_, slot) in FEATURES.items() if slot}
    evidence = {}
    for item in vehicle.get("wheel_observations", []):
        p = np.asarray(item["position_m"], dtype=float)
        if p.shape != (2,) or not np.isfinite(p).all() or not item["source"]:
            raise ValueError("Observed wheel requires a finite map XY and a source")
        x, y = (p - center) @ rot
        signs = (int(np.sign(x)), int(np.sign(y)))
        slot = next((k for k, v in SLOT_SIGNS.items() if v == signs), None)
        if slot is None or slot in evidence:
            raise ValueError("Wheel observation has no unique vehicle quadrant")
        evidence[slot] = item
    wheels, positions = {}, {}
    for slot, (sx, sy) in SLOT_SIGNS.items():
        i = int(sx > 0)
        xy = (center + rot @ [axle_x[i], sy * track / 2]).tolist()
        row = dict(id=slot, position_m=xy, status="estimated", source=provenance)
        if slot in evidence:
            row.update(
                position_m=list(evidence[slot]["position_m"]),
                status="observed",
                source=evidence[slot]["source"],
            )
        elif ambiguous:
            mirror = (center + rot @ [-axle_x[1 - i], sy * track / 2]).tolist()
            row.update(
                position_m=None,
                status="unknown",
                reason="asymmetric_axle_direction_unknown",
                hypotheses_m=[xy, mirror],
            )
        positions[names[slot]] = xy if row["position_m"] is None else row["position_m"]
        wheels[slot] = row
    # At margin=0, menu 6 returns each wheel's axial projection on the outside skin
    # and the two end face centres. Its established six physical names remain in output.
    parts = service_targets(
        (*center, yaw), length, width, wb, track, source=provenance, wheels=positions, margin=0.0
    )
    dims = dict(wheelbase_m=float(wb), track_m=float(track), source=provenance)
    return parts, wheels, dims


def _surface_evidence(vehicle, point_id, slot, wheel):
    """Propagate unsupported vehicle extents into the status of dependent target poses."""
    if slot:
        face = "y+" if SLOT_SIGNS[slot][1] > 0 else "y-"
        dimension = "width_m"
    else:
        face = "x+" if point_id == "E1" else "x-"
        dimension = "length_m"
    sources = vehicle.get("dimension_sources", {})
    faces = {f["id"]: f["status"] for f in vehicle.get("faces", [])}
    source = sources.get(dimension, vehicle["source"])
    reasons = []
    if "prior" in source and faces.get(face) != "observed":
        reasons.append("target_face_depends_on_size_prior")
    if slot and wheel["status"] == "estimated" and "prior" in sources.get("length_m", ""):
        reasons.append("axle_location_depends_on_unseen_extent")
    return dict(
        face=face, face_status=faces.get(face, "supplied_geometry"), dimension_source=source
    ), reasons


def _base_pose(nozzle, aim, tool):
    tool_bearing = math.atan2(aim[1], aim[0])
    base_yaw = math.remainder(tool_bearing - tool["axis_yaw_base_rad"], 2 * math.pi)
    base = nozzle - _rotation(base_yaw) @ np.asarray(tool["offset_base_m"], dtype=float)
    return base, base_yaw


def _workpoint_tool(cfg, feature):
    parallel = feature == "wheel" and "parallel_side_tool" in cfg
    return cfg["parallel_side_tool" if parallel else "tool"], parallel


def _aims_along_face_normal(cfg, point_id, parallel):
    return parallel or (point_id == "E2" and cfg.get("straight_rear_approach", False))


def _working_distances(cfg, feature, tool):
    nominal = float(tool["working_distance_m"])
    minimum = cfg.get("nozzle_min_distances_m", {}).get(feature, nominal)
    return minimum, nominal


def _point(point_id, slot, feature_xy, surface, normal, wheel, cfg, obstacles, *, pose=None):
    feature = "wheel" if slot else "end"
    tool, parallel = _workpoint_tool(cfg, feature)
    minimum, desired = _working_distances(cfg, feature, tool)
    distance = minimum if parallel else desired
    base, base_yaw = (
        _base_pose(surface + normal * distance, -normal, tool) if pose is None else pose
    )
    rot = _rotation(base_yaw)
    offset = np.asarray(tool["offset_base_m"], dtype=float)
    foot = np.asarray(cfg["footprint_m"]) @ rot.T + base
    # Back-project from the resulting base pose so the checks include the installed mount.
    projected_nozzle = base + rot @ offset
    ray_to_feature = np.asarray(feature_xy) - projected_nozzle
    face_normal = _aims_along_face_normal(cfg, point_id, parallel)
    aim = -normal if face_normal else ray_to_feature
    bearing = base_yaw + tool["axis_yaw_base_rad"]
    heading_error = abs(math.remainder(math.atan2(*aim[::-1]) - bearing, 2 * math.pi))
    nozzle_delta = projected_nozzle - surface
    working = float(nozzle_delta @ normal)
    outside_target = face_normal and (
        abs(_cross(normal, nozzle_delta)) > cfg["nozzle_tangent_limits_m"][feature] + EPS
    )
    distances, voxel, dynamic_name = obstacles.clearances(foot)
    coverage = obstacles.grid.coverage(foot)
    blocked, unknown = [], []
    for k, v in distances.items():
        if v is not None and v <= EPS:
            blocked.append("footprint_touches_" + k)
    if coverage["outside_map_ratio"] > EPS:
        unknown.append("footprint_outside_map")
    if coverage["unknown_ratio"] - coverage["outside_map_ratio"] > EPS:
        unknown.append("footprint_in_unknown")
    if wheel and wheel["status"] == "unknown":
        unknown.append(wheel["reason"])
    if not minimum - EPS <= working <= desired + EPS or heading_error > EPS or outside_target:
        blocked.append("tool_distance_or_alignment")
    reasons = blocked + unknown
    status = "blocked" if blocked else ("unknown" if unknown else "valid")
    return dict(
        id=point_id,
        feature=feature,
        wheel_id=slot,
        feature_position_m=list(feature_xy),
        body_surface_m=surface.tolist(),
        normal_m=normal.tolist(),
        nozzle_position_m=projected_nozzle.tolist(),
        target_pose=dict(x=float(base[0]), y=float(base[1]), yaw=base_yaw),
        footprint_m=foot.tolist(),
        working_distance_m=working,
        feature_distance_m=float(np.linalg.norm(ray_to_feature)),
        heading_error_rad=heading_error,
        clearance_m=min(v for v in distances.values() if v is not None),
        clearances_m=distances,
        nearest_static_pixel_uv=voxel,
        nearest_dynamic_id=dynamic_name,
        coverage=coverage,
        status=status,
        reason=reasons[0] if reasons else "known_free",
        reasons=reasons,
    )


def generate_workpoints(vehicle, grid, context, config, obstacles=()):
    """Generate/evaluate six local poses; an empty vehicle observation produces no poses.

    Independent obstacles are map XY perimeter rings, optionally dictionaries with
    id and corners_m. Unknown map contributes to coverage, never to physical clearance.
    The source checkout supplies the menu-6 and rectangle geometry used by generation.
    """
    start = perf_counter()
    out = {k: context[k] for k in CONTEXT_KEYS}
    if out["frame_id"] != "map":
        raise ValueError("Workpoints require the map frame")
    if out["bay_source"] not in {"simulation_fixture", "human_confirmed", "human_preview"}:
        raise ValueError("Workpoints require a confirmed bay, manual preview or simulation fixture")
    out.update(
        schema_version=1,
        algorithm_version=ALGORITHM,
        vehicle=None,
        vehicle_id=None,
        workpoints=[],
        parameters=config,
        generated_at=datetime.now(timezone.utc).isoformat(),
    )
    if vehicle is not None:
        if vehicle["bay_id"] != out["bay_id"]:
            raise ValueError("Vehicle and selected bay disagree")
        for key in ("map_id", "frame_id", "observation_id", "stamp_ns", "map_checksums"):
            if key in vehicle and vehicle[key] != out[key]:
                raise ValueError(f"Vehicle and bound observation disagree on {key}")
        yaw = (float(vehicle["yaw_rad"]) + math.pi / 2) % math.pi - math.pi / 2
        parts, wheels, dims = _parts(vehicle, yaw)
        output_vehicle = {
            **vehicle,
            "yaw_rad": yaw,
            "wheel_model": dims,
            "wheel_source": sorted({w["source"] for w in wheels.values()}),
            "wheels": list(wheels.values()),
        }
        out.update(vehicle=output_vehicle, vehicle_id=vehicle["vehicle_id"])
        solids = _Obstacles(grid, vehicle, obstacles)
        axes = _rotation(yaw)
        for part in parts:
            point_id, slot = FEATURES[part["name"]]
            wheel = wheels.get(slot)
            normal = (
                SLOT_SIGNS[slot][1] * axes[:, 1]
                if slot
                else (1 if point_id == "E1" else -1) * axes[:, 0]
            )
            surface = np.asarray(part["dock"][:2], dtype=float)
            row = _point(point_id, slot, part["part"], surface, normal, wheel, config, solids)
            row.update(
                legacy_name=part["name"], source=wheel["source"] if wheel else vehicle["source"]
            )
            evidence, uncertain = _surface_evidence(vehicle, point_id, slot, wheel)
            row["surface_evidence"] = evidence
            row["reasons"].extend(uncertain)
            if uncertain and row["status"] == "valid":
                row.update(status="unknown", reason=uncertain[0])
            if wheel and wheel["status"] == "unknown":
                delta = np.subtract(*wheel["hypotheses_m"][::-1])
                alternate = _point(
                    point_id,
                    slot,
                    wheel["hypotheses_m"][1],
                    surface + delta,
                    normal,
                    wheel,
                    config,
                    solids,
                )
                row["hypotheses"] = [
                    {
                        k: candidate[k]
                        for k in ("feature_position_m", "target_pose", "status", "reasons")
                    }
                    for candidate in (row, alternate)
                ]
                row.update(
                    target_pose=None,
                    feature_position_m=None,
                    footprint_m=[],
                    body_surface_m=None,
                    nozzle_position_m=None,
                    working_distance_m=None,
                    feature_distance_m=None,
                    clearance_m=None,
                    clearances_m=None,
                    nearest_static_pixel_uv=None,
                    nearest_dynamic_id=None,
                    coverage=None,
                    heading_error_rad=None,
                    status="unknown",
                    reason="asymmetric_axle_direction_unknown",
                    reasons=["asymmetric_axle_direction_unknown"],
                )
            out["workpoints"].append(row)
        out["workpoints"].sort(key=lambda r: (r["id"][0] == "E", r["id"]))
    out["summary"] = workpoint_summary(out["workpoints"])
    out["generation_ms"] = (perf_counter() - start) * 1000
    return out


def relocate_workpoint(document, grid, point_id, target_m, *, manual=True, fallback_to_nominal=False):
    """Snap a map XY to the nearest sampled valid pose on the same vehicle face."""
    target = np.asarray(target_m, dtype=float)
    if target.shape != (2,) or not np.isfinite(target).all():
        raise ValueError("作业点坐标必须是有限的地图 X、Y 值")
    rows = document["workpoints"]
    index = next((i for i, row in enumerate(rows) if row["id"] == point_id), None)
    if index is None:
        raise ValueError("所选作业点不存在")
    row = rows[index]
    vehicle = document["vehicle"]
    slot = row["wheel_id"]
    wheel = next((w for w in vehicle["wheels"] if w["id"] == slot), None)
    _, uncertain = _surface_evidence(vehicle, point_id, slot, wheel)
    if row["target_pose"] is None or uncertain:
        raise ValueError(f"{point_id} 的车身面或轮位观测不足，无法确定有效落点")

    cfg = document["parameters"]
    tool, parallel = _workpoint_tool(cfg, row["feature"])
    face_normal = _aims_along_face_normal(cfg, point_id, parallel)
    surface = np.asarray(row["body_surface_m"])
    feature = np.asarray(row["feature_position_m"])
    normal = np.asarray(row["normal_m"])
    tangent = np.array([-normal[1], normal[0]])
    solids = _Obstacles(grid, vehicle, document["independent_obstacles"])
    face = (solids.body - surface) @ tangent
    low, high = float(face.min()), float(face.max())
    limit = cfg.get("nozzle_tangent_limits_m", {}).get(row["feature"])
    if limit is not None:
        low, high = max(low, -limit), min(high, limit)
    minimum, desired = _working_distances(cfg, row["feature"], tool)
    nominal = surface + normal * desired
    base, _ = _base_pose(nominal, -normal, tool)
    requested = target - base
    preferred = float(np.clip(requested @ tangent, low, high))
    current = float((np.asarray(row["nozzle_position_m"]) - nominal) @ tangent)
    # Search along the face at half a map cell, including the cursor projection and current pose.
    tangent_steps = math.ceil((high - low) / (grid.resolution / 2))
    shifts = np.unique(np.r_[np.linspace(low, high, tangent_steps + 1), preferred,
                             np.clip([current, 0.0], low, high)])
    normal_steps = math.ceil((desired - minimum) / (grid.resolution / 2))
    distances = np.unique(np.r_[np.linspace(minimum, desired, normal_steps + 1), np.clip(
        [row["working_distance_m"], desired + requested @ normal], minimum, desired,
    )])
    poses = []
    for distance in distances[::-1]:
        for shift in shifts:
            nozzle = surface + normal * distance + tangent * shift
            pose = _base_pose(nozzle, -normal if face_normal else feature - nozzle, tool)
            proximity = math.dist(target, pose[0])
            if parallel:
                rank = (distance, proximity)
            else:
                rank = (proximity, -distance) if manual else (-distance, proximity)
            poses.append((rank, pose))
    for _, pose in sorted(poses, key=lambda candidate: candidate[0]):
        candidate = _point(point_id, slot, feature, surface, normal, wheel, cfg, solids, pose=pose)
        if candidate["status"] == "valid":
            previous = row["target_pose"]
            if row["status"] == "valid" and all(
                abs(candidate["target_pose"][key] - previous[key]) <= EPS for key in ("x", "y", "yaw")
            ):
                return document
            break
    else:
        if not fallback_to_nominal:
            raise NoValidWorkpoint(f"{point_id} 在对应车身面未找到通过净空检查的落点")
        candidate = _point(point_id, slot, feature, surface, normal, wheel, cfg, solids)
        manual = False
    updated = list(rows)
    updated[index] = {
        **row, **candidate, "manually_adjusted": manual,
        "adjusted_to_clearance": candidate["status"] == "valid",
    }
    return {**document, "workpoints": updated, "summary": workpoint_summary(updated)}


def save_workpoints(path, document):
    """Atomically publish a JSON document (also valid YAML) on the same filesystem."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False).encode() + b"\n"
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        name = Path(f.name)
        try:
            f.write(payload)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            name.unlink(missing_ok=True)
            raise
    try:
        os.replace(name, path)
    finally:
        name.unlink(missing_ok=True)


def load_workpoints(path, map_yaml, bays_path, *, allow_simulation_fixture=False,
                    allow_manual_layout=False):
    """Read a stationarity snapshot only if its map, bay revision and file hashes match.

    Production callers use the default. Pass allow_simulation_fixture=True only for
    files explicitly tagged simulation_fixture both in the bay source and workpoints.
    """
    doc = json.loads(Path(path).read_bytes())
    if doc["schema_version"] != 1 or doc["frame_id"] != "map":
        raise ValueError("Unsupported workpoint schema or frame")
    if doc.get("layout") is not None and not allow_manual_layout:
        raise ValueError("A manual parking layout requires explicit opt-in")
    source = doc["bay_source"]
    bay_path = Path(bays_path)
    if source == "simulation_fixture" and not allow_simulation_fixture:
        raise ValueError("Simulation fixture requires explicit opt-in")
    if _sha(bay_path) != doc["bay_sha256"]:
        raise ValueError("Workpoint bay file hash mismatch")
    bays = yaml.safe_load(bay_path.read_bytes())
    if (
        bays.get("schema_version") != 1
        or bays["revision"] != doc["bay_revision"]
        or bays["map_id"] != doc["map_id"]
        or bays["frame_id"] != doc["frame_id"]
    ):
        raise ValueError("Workpoint bay revision, map ID or frame mismatch")
    if source == "simulation_fixture":
        if bays.get("scope") != source or bays["confirmation_status"] != source:
            raise ValueError("Invalid simulation fixture scope")
        ids = {b["id"] for b in bays["bays"] if b["status"] == source}
    elif source == "human_confirmed":
        ids = load_confirmed_bays(bay_path, map_yaml)
    else:
        raise ValueError("Unknown workpoint bay source")
    if doc["bay_id"] not in ids:
        raise ValueError("Selected bay does not exist in the bound semantic file")
    map_yaml = Path(map_yaml)
    image = map_yaml.parent / yaml.safe_load(map_yaml.read_bytes())["image"]
    for key, file in [("occupancy/map.yaml", map_yaml), ("occupancy/map.pgm", image)]:
        checksum = _sha(file)
        if doc["map_checksums"][key] != checksum or bays["map_checksums"][key] != checksum:
            raise ValueError("Workpoint map checksum mismatch: " + key)
    rows = doc["workpoints"]
    ids_expected = {a[0] for a in FEATURES.values()} if doc["vehicle"] is not None else set()
    if len(rows) != len(ids_expected) or {r["id"] for r in rows} != ids_expected:
        raise ValueError("Missing or duplicate workpoint identities")
    if doc["vehicle"] is not None and (
        doc["vehicle_id"] != doc["vehicle"]["vehicle_id"]
        or doc["bay_id"] != doc["vehicle"]["bay_id"]
    ):
        raise ValueError("Vehicle identities do not match the workpoint snapshot")
    for row in rows:
        pose = row["target_pose"]
        if row["status"] not in {"valid", "blocked", "unknown"}:
            raise ValueError("Unknown workpoint status")
        if pose is None:
            if row["status"] != "unknown" or not row.get("hypotheses"):
                raise ValueError("Missing target pose without documented wheel hypotheses")
        elif not all(math.isfinite(pose[k]) for k in ("x", "y", "yaw")):
            raise ValueError("Workpoint target pose must be finite")
    if doc["summary"] != workpoint_summary(rows):
        raise ValueError("Workpoint summary differs from individual statuses")
    return doc
