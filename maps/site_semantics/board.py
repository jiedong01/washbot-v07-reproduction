"""A single localized evidence sheet; model-selected line IDs map to real source pixels."""

import cv2
import numpy as np

from .inputs import image_segments, label, map_to_atlas
from .proposal import array, obj, string, STATUSES


def nearest_edge(line, polygon):
    start = np.asarray(polygon)
    edge = np.roll(start, -1, axis=0) - start
    norm = np.linalg.norm(edge, axis=1)
    axis = edge / norm[:, None]
    mid = line.mean(axis=0)
    projected = np.clip(np.sum((mid - start) * axis, axis=1), 0, norm)
    distance = np.linalg.norm(mid - start - projected[:, None] * axis, axis=1)
    if len(line) == 1:
        return int(np.argmin(distance))
    direction = line[1] - line[0]
    direction /= np.linalg.norm(direction)
    # Perpendicular direction costs one metre per radian for ranking only.
    error = np.arccos(np.clip(np.abs(axis @ direction), 0, 1))
    return int(np.argmin(distance + error))


def annotated_sheet(sources, guide, grid, scale, bays):
    atlas = sources[0]
    base = atlas.image.copy()
    outside = atlas.mask == 0
    base[outside] = np.uint8(0.45 * guide[outside])
    for b in bays:
        uv = map_to_atlas(grid, scale, b["corners_m"]).round().astype("int32")
        for i, (a, c) in enumerate(zip(uv, np.roll(uv, -1, axis=0))):
            cv2.line(base, a, c, (58, 182, 245), 2, cv2.LINE_AA)
            label(base, f"E{i}", (a + c) / 2, (58, 182, 245))
    catalog = {}
    crops = []
    colors = [(60, 235, 140), (238, 198, 90), (190, 110, 255)]
    # The atlas contains registration ghosts. Prefer independently captured RGB
    # evidence, and include a few atlas locators for markings outside the crops.
    for sindex, src in enumerate([*sources[1:], atlas]):
        segments = image_segments(src)
        cap = 2 if src is not atlas else 3
        ranked = []
        for px in segments:
            xy = src.points_in_map(px, grid, scale)
            if np.linalg.norm(xy[1] - xy[0]) < 0.25:
                continue
            values = np.linspace(px[0], px[1], 20).round().astype(int)
            tone = np.mean(src.image[values[:, 1], values[:, 0]]) / 255.0
            ranked.append((tone, px, xy))
        # Include a bright edge and a long structural edge when they differ.
        ranked.sort(key=lambda t: -t[0])
        picks = []
        if ranked:
            picks.append(ranked.pop(0))
        ranked.sort(key=lambda t: -np.linalg.norm(t[2][1] - t[2][0]))
        picks.extend(ranked[: cap - len(picks)])
        crop = src.image.copy()
        tie = src.info.get("registration_tie")
        if tie:
            uv = tie["crop_pixel"]
            xy = src.points_in_map([uv], grid, scale)
            code = "P1"
            catalog[code] = {
                "source_id": src.name,
                "points_px": [uv],
                "points_m": xy.tolist(),
                "nearest_geometry_edge": {b["id"]: nearest_edge(xy, b["corners_m"]) for b in bays},
                "repeated_mark": tie,
            }
            for panel, pt in [(crop, uv), (base, map_to_atlas(grid, scale, xy[0]))]:
                pos = np.int32(np.rint(pt))
                cv2.drawMarker(panel, pos, (25, 225, 255), cv2.MARKER_CROSS, 13, 2)
                label(panel, code, pos + [5, 18], (25, 225, 255))
        for _, px, xy in picks:
            code = f"L{1+sum(k.startswith('L') for k in catalog)}"
            nearest = {b["id"]: nearest_edge(xy, b["corners_m"]) for b in bays}
            catalog[code] = {
                "source_id": src.name,
                "points_px": px,
                "points_m": xy.tolist(),
                "nearest_geometry_edge": nearest,
            }
            color = colors[sindex % len(colors)]
            targets = [(base, map_to_atlas(grid, scale, xy))]
            if src is not atlas:
                targets.append((crop, np.array(px)))
            for panel, positions in targets:
                a, b = np.rint(positions).astype("int32")
                for p in [a, b]:
                    cv2.circle(panel, p, 4, color, 1, cv2.LINE_AA)
                label(panel, code, (a + b) / 2 + [0, -5], color)
        if src is not atlas:
            crops.append((src.name, crop))

    # Preserve the photo content between the endpoint circles; overlay only
    # the feature ID and leave the gradient itself visible.
    def panel(title, image, width, height):
        sx = min(width / image.shape[1], (height - 26) / image.shape[0])
        viewed = cv2.resize(image, None, fx=sx, fy=sx, interpolation=cv2.INTER_AREA)
        block = np.full((height, width, 3), (32, 30, 27), np.uint8)
        block[26 : 26 + viewed.shape[0], : viewed.shape[1]] = viewed
        label(block, title, (5, 18))
        return block

    left = panel("Observed floor + geometry E0..E3", base, 480, 440)
    tiles = [panel(name, crop, 400, 220) for name, crop in crops]
    if len(tiles) < 2:
        tiles.append(panel("Occupancy / geometry", guide, 400, 220))
    if len(tiles) < 2:
        tiles.append(np.zeros_like(tiles[0]))
    return np.hstack([left, np.vstack(tiles)]), catalog


def answer_schema(image_id, bay_ids, feature_ids):
    evidence = obj(
        {
            "feature": string(["overview", *feature_ids]),
            "description": string(),
            "boundary_edge": {"type": "integer"},
        }
    )
    bay = obj(
        {
            "id": string(bay_ids),
            "status": string(STATUSES),
            "evidence": array(evidence),
            "confidence": {"type": "number"},
            "uncertainties": array(string()),
            "same_bay_as": string(["", *bay_ids]),
            "requires_manual_confirmation": {"type": "boolean"},
        }
    )
    return obj({"image_id": string([image_id]), "bays": array(bay)})


def evidence_prompt(image_id, bays, catalog, consistency):
    refs = {code: [f["source_id"], f["nearest_geometry_edge"]] for code, f in catalog.items()}
    tie_note = ""
    if "P1" in catalog:
        mark = catalog["P1"]["repeated_mark"]
        ids = [o["id"] for o in mark["observations"]]
        tie_note = (
            f"P1 是在原帧 {ids} 独立点选的同一处地面纹理，两次配准位置有 "
            f"{mark['map_xy_difference_m']:.3f} m 差异。它是一个位置，不能单独确定一条边的方向。"
        )
    return (
        f"现场工位照片。用中文作简短语义判断，程序负责计算坐标。图像ID {image_id}，"
        f"候选 {[b['id'] for b in bays]}。左侧正射金色 E0–E3 是几何初值，右侧是仅含相关真实地面的照片。"
        f"同色圆点间的 L 编号标出图像梯度。以下为来源及几何上最近的候选边：{refs}。"
        f"正射一致性 {consistency['status']}，P95 {consistency['p95_m']} m。{tie_note}"
        "判断哪些是真正限定工位的漆线，哪些是排水篦、地坪接缝或方向未知的标识。无需估算坐标。"
        "每项 evidence 填 feature 编号、所见特征及 boundary_edge。仅当确信该线限定某条边时填0到3，"
        "其余填 -1。overview 表示无对应线段的整体观察。选择 corrected 时，程序用你指定的边和线段"
        "平移/旋转；若相对两条边都可见，还可调整尺寸。unchanged 表示有观察支持原边。"
        "不能把看见排水沟或一小片白线等同于确认完整工位；无法建立对应关系可直接选 insufficient_evidence"
        " 或 unidentifiable。无需穷举线段，写一到三条实际观察及主要缺失边。约 3×6m 为先验。"
        "confidence 是模型自评；requires_manual_confirmation=true。没有重复工位时 same_bay_as 为空串。"
    )


def expand_decision(document, catalog):
    expanded = []
    for bay in document["bays"]:
        observations = []
        for item in bay["evidence"]:
            if item["feature"] == "overview":
                src, points = "orthomosaic", []
            else:
                line = catalog[item["feature"]]
                src, points = line["source_id"], line["points_px"]
            observations.append(
                {
                    "source_id": src,
                    "edge_index": item["boundary_edge"],
                    "description": item["description"],
                    "feature": item["feature"],
                    "points_px": [{"x": a, "y": b} for a, b in points],
                }
            )
        expanded.append(
            {
                **bay,
                "evidence": observations,
                "method": "align_edges" if bay["status"] == "corrected" else "none",
            }
        )
    return expanded
