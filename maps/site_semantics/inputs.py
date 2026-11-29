"""Build a co-registered atlas and limited, ground-only evidence crops on the XPS."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


def read_json(path):
    return json.loads(Path(path).read_bytes())


def load_image(path, flags):
    image = cv2.imread(str(path), flags)
    if image is None:
        raise ValueError(f"Cannot read {path}")
    return image


def encode_png(image):
    ok, buffer = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("Could not encode evidence PNG")
    return buffer.tobytes()


def digest(data):
    return hashlib.sha256(data).hexdigest()


def label(image, text, point, color=(245, 245, 245)):
    x, y = np.int32(point)
    x = max(2, min(image.shape[1] - 35, int(x)))
    y = max(14, min(image.shape[0] - 4, int(y)))
    for ink, width in [((18, 18, 18), 3), (color, 1)]:
        cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, ink, width, cv2.LINE_AA)


def draw_outline(image, points, color, name):
    p = np.int32(np.rint(points))
    cv2.polylines(image, [p], True, color, 2, cv2.LINE_AA)
    for i, xy in enumerate(p):
        cv2.circle(image, xy, 4, color, -1, cv2.LINE_AA)
        label(image, f"{name}.{i}", xy + [5, -5], color)


def map_to_atlas(grid, scale, points):
    return (grid.map_to_pixel(points) + 0.5) * scale - 0.5


def atlas_to_map(grid, scale, points):
    return grid.pixel_to_map((np.asarray(points) + 0.5) / scale - 0.5)


def floor_xy(uv, K, map_from_optical, plane):
    """Intersect calibrated optical rays with the observed map-frame floor."""
    uv = np.asarray(uv, dtype=float)
    rays = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(K).T
    T = np.asarray(map_from_optical)
    direction = rays @ T[:3, :3].T
    normal = np.asarray(plane[:3])
    denom = direction @ normal
    t = np.divide(
        -(T[:3, 3] @ normal + plane[3]),
        denom,
        out=np.full(len(uv), np.nan),
        where=np.abs(denom) > 1.0e-6,
    )
    t[t <= 0] = np.nan
    return T[:2, 3] + direction[:, :2] * t[:, None]


@dataclass
class ImageSource:
    name: str
    image: np.ndarray
    mask: np.ndarray
    info: dict

    def points_in_map(self, points, grid, scale):
        if self.info["type"] == "orthomosaic":
            return atlas_to_map(grid, scale, points)
        original = np.asarray(points) + self.info["crop_origin_px"]
        return floor_xy(
            original, self.info["K"], self.info["map_from_optical"], self.info["ground_plane"]
        )

    def observed(self, points):
        coords = np.rint(points).astype(int)
        h, w = self.mask.shape
        result = np.zeros(len(coords), dtype=bool)
        valid = (coords[:, 0] >= 0) & (coords[:, 0] < w) & (coords[:, 1] >= 0) & (coords[:, 1] < h)
        x, y = coords[valid].T
        result[valid] = self.mask[y, x] > 0
        return result


def select_frames(vision_dir, frames, grid, bays):
    """One informative observation per candidate, maximum two distinct views."""
    if not frames:
        return []
    selected = []
    masks = {f["id"]: load_image(vision_dir / f["ground_mask"], 0) > 0 for f in frames}
    # Rank views by new observed area near the predicted perimeter. Interior
    # texture remains useful when every edge lies beyond camera coverage.
    margin_px = max(1, int(round(0.35 / grid.resolution)))
    qualities = np.asarray([f["sharpness"] for f in frames], dtype=float)
    # For one candidate, use a second nonredundant view if it supplies new
    # ground evidence. The other camera views remain local.
    for bay in (bays * 2)[:2]:
        poly = grid.map_to_pixel(bay["corners_m"]).round().astype("int32")
        interior = cv2.fillPoly(np.zeros_like(grid.data, "uint8"), [poly], 1)
        perimeter = cv2.polylines(np.zeros_like(interior), [poly], True, 1, 2 * margin_px)
        region = (perimeter | interior).astype(bool)
        previous = np.zeros_like(region)
        for f in selected:
            previous |= masks[f["id"]]
        choices = []
        for f in frames:
            mask = masks[f["id"]] & region
            if not mask.any() or any(p["id"] == f["id"] for p in selected):
                continue
            new = mask & ~previous
            if np.count_nonzero(new) < np.count_nonzero(mask) * 0.15:
                continue
            sharp_rank = np.mean(qualities <= f["sharpness"])
            score = (np.count_nonzero(new) + 3 * np.count_nonzero(new & (perimeter > 0))) * (
                0.5 + sharp_rank
            )
            choices.append((score, f))
        if choices:
            selected.append(max(choices, key=lambda c: c[0])[1])
    return selected


def image_segments(source):
    """Long image gradients are locators for the VLM; none is a bay label."""
    h, w = source.mask.shape
    # Dark exposed pixels still contain real gradients; use an exposure-normalized
    # working image for locating segments. Keep colors identical in the evidence.
    valid = source.mask > 0
    if not valid.any():
        return []
    display_area = cv2.morphologyEx(
        valid.astype("uint8"),
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (23, 23)),
    )
    interior = cv2.erode(display_area, np.ones((5, 5), "uint8"))
    gray = cv2.cvtColor(source.image, cv2.COLOR_BGR2GRAY)
    low, high = np.percentile(gray[valid], [2, 98])
    normalized = np.uint8(np.clip((gray.astype(float) - low) * 255 / max(1.0, high - low), 0, 255))
    edges = cv2.Canny(cv2.GaussianBlur(normalized, (3, 3), 0), 25, 65) * interior
    raw = cv2.HoughLinesP(
        edges, 1, np.pi / 180, 24, minLineLength=max(26, min(h, w) // 9), maxLineGap=10
    )
    if raw is None:
        return []
    ranked = []
    for line in raw[:, 0].reshape(-1, 2, 2):
        uv = np.linspace(*line, num=31).round().astype(int)
        ok = source.observed(uv)
        if np.count_nonzero(ok) < 9:
            continue
        accepted = uv[ok]
        a, b = accepted[0], accepted[-1]
        length = np.linalg.norm(b - a)
        if length < 25:
            continue
        # A locally bright rim deserves consideration as well as the longest
        # drain edge. The VLM alone decides if it is a real workbay marking.
        vec = (b - a) / length
        normal = np.array([-vec[1], vec[0]])
        samples = []
        for offset in [-6, 0, 6]:
            shifted = np.rint(accepted + offset * normal).astype(int)
            shifted[:, 0] = np.clip(shifted[:, 0], 0, w - 1)
            shifted[:, 1] = np.clip(shifted[:, 1], 0, h - 1)
            samples.append(float(np.mean(normalized[shifted[:, 1], shifted[:, 0]])))
        contrast = max(samples) - min(samples)
        rank = length * (0.5 + max(samples) / 255.0) * (0.5 + contrast / 100.0)
        ranked.append((rank, max(samples), length, (a, b), vec))
    # Retain both a bright observed edge and long structural edges.
    ranked.sort(key=lambda t: -t[0])
    bright = sorted(ranked, key=lambda t: -((t[1] / 255.0) ** 4) * t[2])[:2]
    chosen = []
    for _, _, _, (a, b), vec in bright + ranked:
        center = (a + b) * 0.5
        if any(
            abs(vec @ direction) > 0.98 and abs(np.cross(direction, center - other)) < 10
            for _, direction, other in chosen
        ):
            continue
        chosen.append(([a.tolist(), b.tolist()], vec, center))
        if len(chosen) >= 7:
            break
    return [points for points, _, _ in chosen]


def crop_frame(vision_dir, frame, plane, grid, near_bays):
    image = load_image(vision_dir / frame["rgb"], cv2.IMREAD_COLOR)
    observed = load_image(vision_dir / frame["floor_rgb_mask"], cv2.IMREAD_GRAYSCALE)
    if image.shape[:2] != observed.shape:
        raise ValueError(f"Ground mask size mismatch for node {frame['id']}")
    y, x = np.nonzero(observed)
    uv = np.column_stack([x, y])
    xy = floor_xy(uv, frame["K"], frame["map_from_optical"], plane)
    valid = np.isfinite(xy).all(axis=1)
    xy_px = grid.map_to_pixel(xy[valid]).round().astype(int)
    height, width = near_bays.shape
    inside = (
        (xy_px[:, 0] >= 0) & (xy_px[:, 0] < width) & (xy_px[:, 1] >= 0) & (xy_px[:, 1] < height)
    )
    valid_uv = uv[valid][inside]
    xx, yy = xy_px[inside].T
    floor_uv = valid_uv[near_bays[yy, xx] > 0]
    if len(floor_uv) == 0:
        return None
    x0, y0 = floor_uv.min(axis=0)
    x1, y1 = floor_uv.max(axis=0) + 1
    mask = np.zeros_like(observed)
    mask[floor_uv[:, 1], floor_uv[:, 0]] = 255
    mask = mask[y0:y1, x0:x1]
    crop = image[y0:y1, x0:x1].copy()
    # Small internal depth holes may still show real photographed floor. Display
    # that local RGB context; the stricter *unclosed* mask governs every anchor.
    nearby = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (23, 23))
    )
    lut = np.uint8(np.round(255 * (np.arange(256) / 255.0) ** (1 / 1.6)))
    crop = cv2.LUT(crop, lut)
    crop[nearby == 0] = 0
    return ImageSource(
        f"frame_{frame['id']}",
        crop,
        mask,
        {
            "type": "rgb_floor_crop",
            "node_id": frame["id"],
            "crop_origin_px": [int(x0), int(y0)],
            "K": frame["K"],
            "map_from_optical": frame["map_from_optical"],
            "ground_plane": list(plane),
            "rgb": frame["rgb"],
            "floor_rgb_mask": frame["floor_rgb_mask"],
            "display_transfer": "gamma 1/1.6; photographed context in local <=23px mask gaps; geometry uses original accepted samples",
        },
    )


def verified_nearby_mark(vision_dir, bays, frames):
    """A repeated localization tie can add a viewpoint missed by area ranking."""
    verification = vision_dir / "verification.json"
    if not verification.exists():
        return None
    mark = read_json(verification).get("ground_marking")
    if not mark or len({obs["id"] for obs in mark["observations"]}) < 2:
        return None
    polygons = [np.asarray(b["corners_m"], dtype="float32") for b in bays]
    by_id = {frame["id"]: frame for frame in frames}
    # A tie within the candidate-associated 0.5 m margin can independently
    # support a location. Prefer actual depth to a ray/plane intersection.
    choices = []
    for obs in mark["observations"]:
        xy = tuple(obs["map_xyz_m"][:2])
        distance = min(abs(cv2.pointPolygonTest(poly, xy, True)) for poly in polygons)
        if distance <= 0.5 and obs["id"] in by_id:
            choices.append((bool(obs["raw_depth_mm"]), -distance, obs["id"], obs))
    if not choices:
        return None
    _, _, node, observation = max(choices, key=lambda c: c[:3])
    return by_id[node], {
        "feature": mark["feature"],
        "observation": observation,
        "observations": mark["observations"],
        "map_xy_difference_m": mark["map_xy_difference_m"],
        "pick_uncertainty_px": mark["pick_uncertainty_px"],
    }


def prepare(run, grid, bays, manifest):
    vision_dir = run / "vision"
    color = load_image(vision_dir / "orthomosaic.png", cv2.IMREAD_COLOR)
    mask = load_image(vision_dir / "mask.png", cv2.IMREAD_GRAYSCALE)
    height, width = mask.shape
    scale = width / grid.width
    if color.shape[:2] != mask.shape or abs(height / grid.height - scale) > 1.0e-8:
        raise ValueError("Vision atlas and occupancy grid do not share an extent")
    # The lower layer is deliberately flat where no real floor sample exists.
    color[mask == 0] = [37, 32, 28]
    sources = [ImageSource("orthomosaic", color, mask, {"type": "orthomosaic"})]
    gray = np.select([grid.data < 0, grid.data > 0], [90, 12], default=190).astype("uint8")
    guide = cv2.cvtColor(
        cv2.resize(gray, (width, height), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR
    )
    # Soft outline of *observed* texture on the guide marks available visual evidence.
    contours, _ = cv2.findContours(
        (mask > 0).astype("uint8"), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    cv2.drawContours(guide, contours, -1, (125, 125, 72), 1)
    for x in range(0, width, 100):
        cv2.line(guide, (x, 0), (x, height - 1), (122, 115, 110), 1)
        label(guide, str(x), (x + 2, 15))
    for y in range(100, height, 100):
        cv2.line(guide, (0, y), (width - 1, y), (122, 115, 110), 1)
        label(guide, str(y), (2, y - 2))
    near_bays = np.zeros(grid.data.shape, dtype="uint8")
    geometry_px = {}
    for bay in bays:
        poly = np.asarray(bay["corners_m"])
        coords = map_to_atlas(grid, scale, poly)
        geometry_px[bay["id"]] = np.round(coords, 2).tolist()
        draw_outline(guide, coords, (45, 200, 247), bay["id"])
        cv2.fillPoly(near_bays, [grid.map_to_pixel(poly).round().astype("int32")], 1)
    # Keep only visual evidence that lies in or next to a candidate, in addition
    # to the original depth/visibility mask applied by the orthographic pipeline.
    r = int(np.ceil(0.5 / grid.resolution))
    buffered = cv2.dilate(
        near_bays, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    )
    frames = select_frames(vision_dir, manifest["frames"], grid, bays)
    confirmed_mark = verified_nearby_mark(vision_dir, bays, manifest["frames"])
    if confirmed_mark:
        keyframe, mark = confirmed_mark
        if len(bays) == 2:
            xy = tuple(mark["observation"]["map_xyz_m"][:2])
            other = max(
                bays,
                key=lambda bay: abs(
                    cv2.pointPolygonTest(np.asarray(bay["corners_m"], dtype="float32"), xy, True)
                ),
            )
            frames = select_frames(vision_dir, manifest["frames"], grid, [other])
        frames = [f for f in frames if f["id"] != keyframe["id"]][:1] + [keyframe]
    for frame in frames:
        source = crop_frame(vision_dir, frame, frame["ground_plane"], grid, buffered)
        if source is not None:
            if confirmed_mark and frame["id"] == keyframe["id"]:
                uv = (
                    np.array(mark["observation"]["pixel"]) - source.info["crop_origin_px"]
                ).tolist()
                if source.observed([uv])[0]:
                    source.info["registration_tie"] = {**mark, "crop_pixel": uv}
            sources.append(source)
    if not mask.any() and len(sources) == 1:
        raise ValueError(
            "Neither observed orthomosaic nor relevant registered ground frames available"
        )
    return scale, sources, guide, geometry_px
