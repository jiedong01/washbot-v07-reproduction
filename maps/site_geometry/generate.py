"""Infer pending bay polygons from support in a trinary map and measured walls."""

import argparse
from dataclasses import asdict
from itertools import combinations, product
import hashlib
import json
import math
from pathlib import Path
import tempfile
import time

import cv2
import numpy as np
import yaml

from src.washbot_decision.washbot_decision.workbay_geometry import (
    GeometryConfig, ObservationPoint, detect_workbay,
)
from src.washbot_debug_control.washbot_debug_control.storage import atomic_json
from .grid import OccupancyMap, polygon_iou, quad_metrics


ROOT = Path(__file__).resolve().parents[2]
PRIORS = ROOT / 'src/washbot_debug_control/config/dual_bay.yaml'


def _rectangle(axis, side, near, far, low, high):
    return np.asarray([x * axis + y * side for x, y in
                      ((near, low), (far, low), (far, high), (near, high))])


def _sample(field, grid, xy, outside):
    uv = np.floor(grid.map_to_pixel(xy) + 0.5).astype(int)
    u, v = uv.T
    inside = (u >= 0) & (u < grid.width) & (v >= 0) & (v < grid.height)
    values = np.full(len(xy), outside, dtype=float)
    values[inside] = field[v[inside], u[inside]]
    return values


def _pair_axes(first, second, cfg):
    lines = np.asarray([[s['start'], s['end']] for s in (first, second)])
    tangents = lines[:, 1] - lines[:, 0]
    lengths = np.linalg.norm(tangents, axis=1)
    if lengths.min() < cfg.minimum_wall_length:
        return None
    tangents /= lengths[:, None]
    cosine = np.dot(*tangents)
    if abs(cosine) < math.cos(math.radians(cfg.parallel_angle_tolerance)):
        return None
    axis = tangents[0] + math.copysign(1., cosine) * tangents[1]
    axis /= np.linalg.norm(axis)
    if axis[0] < 0:
        axis *= -1
    side = np.array([-axis[1], axis[0]])
    ends = np.sort(lines @ axis, axis=1)
    overlap = ends[:, 1].min() - ends[:, 0].max()
    lateral = sorted(lines.mean(axis=1) @ side)
    if overlap < cfg.minimum_wall_length or lateral[1] - lateral[0] < cfg.minimum_bay_width:
        return None
    return axis, side, ends, lateral, abs(cosine)


def _evaluate(grid, corners, axis, radius, axis_agreement, distances, priors, cfg):
    wall_distance, free_clearance = distances
    metrics = quad_metrics(corners)
    coverage = grid.coverage(corners)
    # A majority of the proposed floor must have actual free-cell support.
    if coverage['free_ratio'] <= 0.5:
        return None
    length = metrics['length_m']
    width = metrics['width_m']
    l0 = priors['bay_length_m']
    w0 = priors['bay_width_m']
    size_fit = min(length / l0, l0 / length) * min(width / w0, w0 / width)

    # Sample along each observed side at the map sampling pitch. A marking can
    # lie inside the fitted wall, so use the existing wall-merge tolerance.
    steps = max(2, int(math.ceil(length / grid.resolution)))
    along = np.linspace(corners[0], corners[1], steps)
    left = _sample(wall_distance, grid, along, np.inf)
    right = _sample(wall_distance, grid, along + corners[3] - corners[0], np.inf)
    side_support = min(np.mean(left <= cfg.wall_merge_distance),
                       np.mean(right <= cfg.wall_merge_distance))

    # Sample clearance just beyond both ends and report the stronger approach.
    # This checks nearby traversable area and does not request a motion goal.
    across = np.linspace(corners[0], corners[3], max(2, int(width / grid.resolution)))
    approach = [np.mean(_sample(free_clearance, grid, points, 0.) >= radius) for points in
                (across - radius * axis, across + corners[1] - corners[0] + radius * axis)]
    # Exponential loss normalised by the area of a one-cell-wide strip running
    # along a long edge. An obstacle through the interior costs more than a
    # grazing corner (or a few isolated returns).
    conflict = math.exp(-coverage['occupied_ratio'] * width / grid.resolution)
    components = dict(size_fit=size_fit, axis_agreement=axis_agreement,
                      observed_free=coverage['free_ratio'], obstacle_agreement=conflict,
                      side_support=float(side_support), end_approach=float(max(approach)))
    score = math.prod(components.values()) ** (1 / len(components))
    return dict(corners_m=corners.tolist(), **metrics, coverage=coverage, score=score,
                score_components=components, end_approach_ratios=list(map(float, approach)))


def _fit_pair(grid, pair, segments, cfg, priors, distances):
    axes = _pair_axes(segments[pair[0]], segments[pair[1]], cfg)
    if axes is None:
        return None
    axis, side, ends, lateral, agreement = axes
    opening, outer = lateral
    low = ends[:, 0].min()
    high = ends[:, 1].max()
    # Endpoint disagreement is real. Compare the full interval, mean extents
    # and prior length aligned at each observed end. Try a one/two-cell inset
    # on each side to account for raster wall thickness.
    lengths = {high - low, np.mean(ends[:, 1] - ends[:, 0]), priors['bay_length_m']}
    widths = {min(outer - opening, priors['bay_width_m'])}
    widths.update(outer - opening - 2 * n * grid.resolution for n in (0, 1, 2))
    best = None
    attempts = 0
    for length, width in product(sorted(lengths), sorted(widths)):
        if not 0 < width <= length:
            continue
        half = width / 2
        middle = (opening + outer) / 2
        centers = {low + length / 2, high - length / 2, (low + high) / 2}
        for center in sorted(centers):
            for shift in (-grid.resolution, 0., grid.resolution):
                # Include a one-cell longitudinal translation to distinguish a
                # rectangle grazing the closing wall from one just inside it.
                near = center - length / 2 + shift
                corners = _rectangle(axis, side, near, near + length, middle - half, middle + half)
                candidate = _evaluate(grid, corners, axis, priors['footprint_radius_m'],
                                      agreement, distances, priors, cfg)
                attempts += 1
                if candidate and candidate['score'] > 0 and (
                        best is None or candidate['score'] > best['score']):
                    best = candidate
    if best:
        best.update(segment_ids=list(pair), sampled_rectangles=attempts)
    return best


def _select(proposals, resolution, tolerance_deg):
    """Maximise the sum of scores across up to two independently supported bays."""
    if not proposals:
        return [], []
    best = [max(proposals, key=lambda b: b['score'])]
    comparisons = []
    for a, b in combinations(proposals, 2):
        iou = polygon_iou(a['corners_m'], b['corners_m'])
        intersection = (a['area_m2'] + b['area_m2']) * iou / (1 + iou)
        # One raster cell of tolerance along a shared long edge.
        compatible = (intersection <= resolution * min(a['length_m'], b['length_m']) and
                      abs(math.cos(a['yaw_rad'] - b['yaw_rad'])) >=
                      math.cos(math.radians(tolerance_deg)))
        comparisons.append(dict(segment_pairs=[a['segment_ids'], b['segment_ids']],
                                iou=iou, intersection_m2=intersection, compatible=compatible))
        if compatible and a['score'] + b['score'] > sum(c['score'] for c in best):
            best = [a, b]
    return sorted(best, key=lambda b: tuple(b['center_m'])), comparisons


def infer(grid, map_id, priors):
    cfg = GeometryConfig()
    rows, cols = np.nonzero(grid.data == 100)
    occupied = grid.pixel_to_map(np.column_stack((cols, rows)))
    # Each map cell has lost independent scan provenance. Preserve the legacy
    # detector's provisional/accepted distinction with ONE observation ID.
    legacy = detect_workbay([ObservationPoint(x, y, 0) for x, y in occupied], cfg)
    segments = legacy.diagnostics.get('segments', [])
    dist_wall = cv2.distanceTransform(np.uint8(grid.data != 100), cv2.DIST_L2,
                                      cv2.DIST_MASK_PRECISE) * grid.resolution
    # Padding treats the outside as unobserved when checking footprint clearance.
    free = np.pad(np.uint8(grid.data == 0), 1)
    dist_free = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
    distances = (dist_wall, dist_free * grid.resolution)
    proposals = []
    for pair in combinations(range(len(segments)), 2):
        candidate = _fit_pair(grid, pair, segments, cfg, priors, distances)
        if candidate:
            proposals.append(candidate)
    chosen, comparisons = _select(proposals, grid.resolution, cfg.parallel_angle_tolerance)
    for i, bay in enumerate(chosen, 1):
        lengths = [segments[j]['length'] for j in bay['segment_ids']]
        bay.update(
            id=f'bay_{i:02d}', status='pending', requires_manual_confirmation=True,
            evidence=[
                f'两段已知占据边界长 {lengths[0]:.2f} / {lengths[1]:.2f} m，约束了长轴方向与横向范围。',
                f'已观测自由面积占 {bay["coverage"]["free_ratio"]:.1%}，两端邻近通行采样中较高一侧有 '
                f'{max(bay["end_approach_ratios"]):.1%} 容得下参考底盘。',
                '尺寸先验取自 dual_bay.yaml，端点、实际边界间距与栅格内缩量均参与搜索。',
            ],
            uncertainties=[
                '占据边缘限定了几何范围，地面标线的内缩距离和开放端位置均待视觉和现场核对。',
                '图幅外和未观测单元计入未知。map 具有局部 SLAM 误差，车头方向未指定。',
            ],
        )
    counts = {name: int(np.count_nonzero(grid.data == value)) for name, value in
              (('free', 0), ('occupied', 100), ('unknown', -1))}
    return dict(
        schema_version=1, map_id=map_id, frame_id='map', generation_layer='geometry',
        confirmation_status='pending', bays=chosen, cell_counts=counts,
        count_evidence=dict(fitted_segments=len(segments), supported_parallel_pairs=len(proposals),
                            pair_comparisons=comparisons,
                            note='数量由相对的已知占据长边、栅格覆盖和候选间交叠共同确定。'),
        detector=dict(source='washbot_decision.workbay_geometry.detect_workbay',
                      accepted=legacy.accepted, reason=legacy.reason,
                      config=asdict(cfg), diagnostics=legacy.diagnostics),
        parameters=dict(priors_file=str(PRIORS.relative_to(ROOT)), priors=priors,
                        minimum_free_ratio_exclusive=0.5, fit_insets_cells=[0, 1, 2],
                        end_offsets_cells=[-1, 0, 1],
                        score='geometric mean of six dimensionless criteria (uncalibrated)',
                        weights={k: 1 / 6 for k in ('size_fit', 'axis_agreement', 'observed_free',
                                                     'obstacle_agreement', 'side_support', 'end_approach')}),
    )


def overlay(grid, raw, result, path):
    scale = 4
    image = cv2.cvtColor(cv2.resize(raw, None, fx=scale, fy=scale,
                                    interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

    def pixels(points):
        return np.rint((grid.map_to_pixel(points) + 0.5) * scale - 0.5).astype(np.int32)

    for segment in result['detector']['diagnostics'].get('segments', []):
        a, b = pixels([segment['start'], segment['end']])
        cv2.line(image, a, b, (41, 146, 230), 2, cv2.LINE_AA)
    for bay in result['bays']:
        polygon = pixels(bay['corners_m'])
        tint = image.copy()
        cv2.fillPoly(tint, [polygon], (157, 167, 0))
        image = cv2.addWeighted(tint, 0.16, image, 0.84, 0.)
        cv2.polylines(image, [polygon], True, (111, 103, 0), 3, cv2.LINE_AA)
        center = tuple(pixels(bay['center_m']))
        cv2.putText(image, bay['id'], center, cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (66, 68, 0), 2, cv2.LINE_AA)
    ok, encoded = cv2.imencode('.png', image)
    if not ok:
        raise OSError(f'Cannot encode {path}')
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        temp.write(encoded)
    Path(temp.name).replace(path)
    return dict(image='overlay.png', scale=scale, resolution_m=grid.resolution / scale,
                pixel_centers='pgm_uv=(overlay_uv+0.5)/scale-0.5',
                legend={'orange': 'RANSAC occupied segments', 'teal': 'pending geometry'})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--site', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    start = time.perf_counter()
    cpu = time.process_time()
    cv2.setNumThreads(1)
    meta = yaml.safe_load((args.site / 'metadata.yaml').read_text())
    config = yaml.safe_load(PRIORS.read_text())
    priors = {key: config[key] for key in ('bay_length_m', 'bay_width_m', 'footprint_radius_m')}
    map_path = args.site / meta['occupancy']['yaml']
    raw_path = args.site / meta['occupancy']['image']
    grid = OccupancyMap.load(map_path)
    result = infer(grid, meta['id'], priors)
    result['map_sha256'] = {'pgm': hashlib.sha256(raw_path.read_bytes()).hexdigest(),
                            'yaml': hashlib.sha256(map_path.read_bytes()).hexdigest()}
    args.out.mkdir(parents=True, exist_ok=True)
    result['visualization'] = overlay(grid, cv2.imread(str(raw_path), 0), result,
                                      args.out / 'overlay.png')
    atomic_json(args.out / 'candidates.json', result)
    peak_kib = next(int(line.split()[1]) for line in Path('/proc/self/status').read_text().splitlines()
                    if line.startswith('VmHWM:'))
    run = dict(wall_s=time.perf_counter() - start, cpu_s=time.process_time() - cpu,
               peak_rss_kib=peak_kib,
               cpu_only=True, model_calls=0)
    atomic_json(args.out / 'resource.json', run)
    print(json.dumps(dict(bays=len(result['bays']), **run)))


if __name__ == '__main__':
    main()
