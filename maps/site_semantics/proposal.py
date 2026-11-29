"""Strict output contract and independent metric checks for WashBot bay proposals."""

import itertools
import math

import numpy as np

from maps.site_geometry.grid import polygon_iou, quad_metrics


STATUSES = ["unchanged", "corrected", "insufficient_evidence", "unidentifiable"]


def obj(properties):
    return {
        "type": "object",
        "properties": properties,
        "required": list(properties),
        "additionalProperties": False,
    }


def string(choices=None):
    return {"type": "string", **({"enum": list(choices)} if choices is not None else {})}


def array(items):
    return {"type": "array", "items": items}


def validate_json(value, schema, path="$"):
    """Check the same closed JSON Schema subset sent in Responses text.format."""
    types = {
        "object": (dict,),
        "array": (list,),
        "string": (str,),
        "boolean": (bool,),
        "number": (float, int),
        "integer": (int,),
    }
    kind = schema["type"]
    if type(value) not in types[kind] or ("enum" in schema and value not in schema["enum"]):
        raise ValueError(f"{path}: unexpected {kind} value")
    if kind == "number" and not math.isfinite(value):
        raise ValueError(f"{path}: non-finite number")
    if kind == "object":
        if set(value) != set(schema["required"]):
            raise ValueError(f"{path}: missing or additional fields")
        for name, child in schema["properties"].items():
            validate_json(value[name], child, f"{path}.{name}")
    if kind == "array":
        for index, item in enumerate(value):
            validate_json(item, schema["items"], f"{path}[{index}]")


def metric_change(before, corners, metrics, coverage):
    p = np.asarray(corners)
    old = np.asarray(before["corners_m"])
    # Edge fitting carries the candidate's canonical corner indices through.
    yaw_delta = (metrics["yaw_rad"] - before["yaw_rad"] + math.pi / 2) % math.pi - math.pi / 2
    return {
        "iou": polygon_iou(old, p),
        "center_displacement_m": float(
            np.linalg.norm(np.asarray(metrics["center_m"]) - before["center_m"])
        ),
        "corner_displacements_m": np.linalg.norm(p - old, axis=1).tolist(),
        "yaw_delta_rad": yaw_delta,
        "length_delta_m": metrics["length_m"] - before["length_m"],
        "width_delta_m": metrics["width_m"] - before["width_m"],
        "coverage_delta": {key: coverage[key] - before["coverage"][key] for key in coverage},
        "coverage_before": before["coverage"],
        "coverage_after": coverage,
    }


def distance_to_edge(points, start, end):
    direction = end - start
    weight = np.clip((points - start) @ direction / (direction @ direction), 0, 1)
    return np.linalg.norm(points - start - weight[:, None] * direction, axis=1)


def evidence_points(item, sources, grid, scale):
    source = sources[item["source_id"]]
    points = np.array([[q["x"], q["y"]] for q in item["points_px"]]).reshape(-1, 2)
    xy = source.points_in_map(points, grid, scale) if len(points) else np.zeros((0, 2))
    observed = source.observed(points) & np.isfinite(xy).all(axis=1)
    return {
        **item,
        "points_m": [p.tolist() if np.isfinite(p).all() else None for p in xy],
        "observed": observed.tolist(),
    }


def align_edge(original, positioned, resolution):
    indexed = [
        (e["edge_index"], p)
        for e in positioned
        if 0 <= e["edge_index"] < 4
        for p, ok in zip(e["points_m"], e["observed"])
        if ok
    ]
    if len(indexed) < 2 or len({i for i, _ in indexed}) != 1:
        raise ValueError("align_edge 需要模型指定同一条边的两个已观测地面点")
    index = indexed[0][0]
    marks = np.array([p for _, p in indexed])
    center = marks.mean(axis=0)
    _, _, axes = np.linalg.svd(marks - center, full_matrices=False)
    direction, normal = axes
    along = (marks - center) @ direction
    residual = (marks - center) @ normal
    if np.ptp(along) < max(0.30, 6 * resolution):
        raise ValueError("标线观测跨度不足 0.30 m 或六个栅格")
    if np.max(np.abs(residual)) > max(0.15, 3 * resolution):
        raise ValueError("指定观测点不能支持同一条标线")
    a, b = original[index], original[(index + 1) % 4]
    old_axis = (b - a) / np.linalg.norm(b - a)
    direction *= 1 if old_axis @ direction >= 0 else -1
    c, s = old_axis @ direction, np.cross(old_axis, direction)
    rotation = np.array([[c, -s], [s, c]])
    pivot = (a + b) * 0.5
    anchor = center + ((pivot - center) @ direction) * direction
    return (original - pivot) @ rotation.T + anchor, {
        "edge_index": index,
        "span_m": float(np.ptp(along)),
        "max_line_residual_m": float(np.max(np.abs(residual))),
        "rotation_rad": math.atan2(s, c),
        "edge_midpoint_delta_m": (anchor - pivot).tolist(),
    }


def align_selected_edges(original, positioned, resolution):
    """Fit a rectangular proposal to model-identified boundary observations."""
    groups = {
        i: [e for e in positioned if e["edge_index"] == i]
        for i in range(4)
        if any(e["edge_index"] == i for e in positioned)
    }
    if not groups:
        raise ValueError("模型未指明可定位的实际边")
    fits = {i: align_edge(original, group, resolution) for i, group in groups.items()}
    if len(fits) == 1:
        return next(iter(fits.values()))
    # Directionless line angles are averaged on the double-angle circle.
    votes = sum(fit["span_m"] * np.exp(2j * fit["rotation_rad"]) for _, fit in fits.values())
    yaw = 0.5 * float(np.angle(votes))
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    center = original.mean(axis=0)
    candidate = (original - center) @ rotation.T + center
    u = candidate[1] - candidate[0]
    u /= np.linalg.norm(u)
    v = np.array([-u[1], u[0]])
    v *= 1 if (candidate[3] - candidate[0]) @ v > 0 else -1
    basis = np.array([u, v])
    local = candidate @ basis.T
    for axis, edges in [(0, (3, 1)), (1, (0, 2))]:
        delta = {}
        for index in edges:
            if index in groups:
                marks = np.array(
                    [p for e in groups[index] for p, ok in zip(e["points_m"], e["observed"]) if ok]
                )
                delta[index] = np.mean(marks @ basis[axis]) - local[index, axis]
        if len(delta) == 1:
            local[:, axis] += next(iter(delta.values()))
        elif len(delta) == 2:
            for i, shift in delta.items():
                local[[i, (i + 1) % 4], axis] += shift
    return local @ basis, {"edge_fits": [v[1] for v in fits.values()], "rotation_rad": yaw}


def review_one(proposal, before, sources, grid, scale):
    errors = []
    status = proposal["status"]
    positioned = [evidence_points(e, sources, grid, scale) for e in proposal["evidence"]]
    summary = {
        **{
            k: proposal[k]
            for k in ["id", "status", "method", "confidence", "uncertainties", "same_bay_as"]
        },
        "evidence": [f"{e['source_id']} · {e['description']}" for e in positioned],
        "localized_evidence": positioned,
        "requires_manual_confirmation": True,
        "usable": False,
        "corners_m": [],
        "proposed_corners_m": [],
        "comparison": None,
        "validation_errors": errors,
    }
    if not 0 <= proposal["confidence"] <= 1 or not proposal["requires_manual_confirmation"]:
        errors.append("模型置信范围或人工确认标记错误")
    if proposal["same_bay_as"] == proposal["id"]:
        errors.append("候选不能与自身重复")
    if any(e["edge_index"] not in range(-1, 4) for e in positioned):
        errors.append("证据边索引超出范围")
    if status in ["insufficient_evidence", "unidentifiable"]:
        return summary
    if not positioned:
        errors.append("缺少视觉依据")
    if proposal["same_bay_as"]:
        errors.append("模型认为可能存在重复工位，需人工判断")
    if status == "unchanged":
        proposed = np.asarray(before["corners_m"], dtype=float)
    else:
        try:
            proposed, summary["edge_fit"] = align_selected_edges(
                np.asarray(before["corners_m"]), positioned, grid.resolution
            )
        except ValueError as exc:
            errors.append(str(exc))
            return summary
    summary["proposed_corners_m"] = proposed.tolist()
    try:
        metrics = quad_metrics(proposed)
        coverage = grid.coverage(proposed)
    except ValueError as exc:
        errors.append(str(exc))
        return summary
    summary.update(
        metrics, coverage=coverage, comparison=metric_change(before, proposed, metrics, coverage)
    )
    support = [[] for _ in range(4)]
    support_sources = set()
    tolerance = max(0.15, 3 * grid.resolution)
    for e in positioned:
        index = e["edge_index"]
        if not 0 <= index < 4:
            continue
        points = np.array([p for p, ok in zip(e["points_m"], e["observed"]) if ok]).reshape(-1, 2)
        distances = distance_to_edge(points, proposed[index], proposed[(index + 1) % 4])
        close = points[distances <= tolerance]
        support[index].extend(close.tolist())
        if len(close):
            support_sources.add(e["source_id"])
    supported = [
        i
        for i, marks in enumerate(support)
        if any(
            np.linalg.norm(np.subtract(a, b)) >= tolerance
            for a, b in itertools.combinations(marks, 2)
        )
    ]
    summary["observed_edge_indices"] = supported
    summary["boundary_support_sources"] = sorted(support_sources)
    if status == "corrected":
        edges = np.roll(proposed, -1, axis=0) - proposed
        reverse_turn = np.cross(edges, np.roll(edges, 1, axis=0))
        if not (np.all(reverse_turn > 0) or np.all(reverse_turn < 0)):
            errors.append("提议为凹四边形，偏离矩形工位")
        # Extremely oblique corners flag a projection mistake while allowing
        # hand adjustment and nonstandard bay sizes in the editing layer.
        unit = edges / np.linalg.norm(edges, axis=1)[:, None]
        if np.max(np.abs(np.sum(unit * np.roll(unit, 1, axis=0), axis=1))) > math.cos(
            math.radians(45)
        ):
            errors.append("角点偏离直角超过 45°，请核对投影")
        for dim in ["length_m", "width_m"]:
            if not 0.5 <= metrics[dim] / before[dim] <= 2.0:
                errors.append("长或宽相对几何初值变化超出二倍范围，需人工核对")
                break
        if coverage["occupied_ratio"] > 0.10:
            errors.append("已知占据区域超过提议面积的 10%")
        # Edge support is measured only in independently observed pixels.
        # Two separated points on the same edge localize a line, one point
        # cannot establish its orientation. Never snap returned coordinates.
        selected = {e["edge_index"] for e in positioned if e["edge_index"] >= 0}
        if not selected.issubset(supported):
            errors.append(
                "校正边缺少两处相隔至少 0.15 m、距同一边不超过三格或 0.15 m 的实测视觉锚点"
            )
    elif not supported:
        errors.append("未改变边界的判断也缺少可定位的视觉证据")
    summary["usable"] = not errors
    if summary["usable"]:
        summary["corners_m"] = proposed.tolist()
    return summary


def review(proposals, bays, sources, grid, scale):
    by_id = {b["id"]: b for b in bays}
    ids = [p["id"] for p in proposals]
    if sorted(ids) != sorted(by_id):
        raise ValueError("Missing or duplicate geometry candidate ID in model response")
    by_source = {s.name: s for s in sources}
    results = [review_one(p, by_id[p["id"]], by_source, grid, scale) for p in proposals]
    # Test corrected footprints against other corrected proposals or their
    # original geometry if the model abstained on the other candidate.
    for a, b in itertools.combinations(results, 2):
        if not (a["usable"] or b["usable"]):
            continue
        pa = a["corners_m"] or by_id[a["id"]]["corners_m"]
        pb = b["corners_m"] or by_id[b["id"]]["corners_m"]
        iou = polygon_iou(pa, pb)
        for first, other in [(a, b), (b, a)]:
            first.setdefault("other_bay_iou", {})[other["id"]] = iou
            if iou > 0.25 and first["usable"]:
                first["validation_errors"].append(
                    f"与 {other['id']} 重叠 IoU={iou:.3f}，需核对是否同一工位"
                )
                first["usable"] = False
                first["corners_m"] = []
    return results
