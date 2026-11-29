"""Independent beam/segment intersections for partial and multiview rectangles."""

import math

import numpy as np
import pytest

from maps.site_geometry.grid import OccupancyMap, polygon_iou
from washbot_mapping.vehicle_lidar import fit_vehicle, independent_obstacles, new_returns


def body(x, y, yaw, length, width):
    ux = np.array([math.cos(yaw), math.sin(yaw)])
    uy = np.array([-ux[1], ux[0]])
    return np.array(
        [
            [x, y] + a * ux * length / 2 + b * uy * width / 2
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
    )


def intersect(directions, origin, polygons):
    distances = np.full(len(directions), 18.0)
    for shape in polygons:
        for a, b in zip(shape, np.roll(shape, -1, axis=0)):
            edge = b - a
            den = np.cross(directions, edge)
            valid = np.abs(den) > 1e-8
            with np.errstate(divide="ignore", invalid="ignore"):
                t = np.cross(a - origin, edge) / den
                s = np.cross(a - origin, directions) / den
            hit = valid & (t > 0) & (s >= 0) & (s <= 1)
            distances[hit] = np.minimum(distances[hit], t[hit])
    return distances


def capture(shapes, origins, degrees=1):
    scans = []
    angles = np.deg2rad(np.arange(-180, 180, degrees))
    dirs = np.column_stack((np.cos(angles), np.sin(angles)))
    for i, station in enumerate(origins):
        station = np.asarray(station)
        r = intersect(dirs, station, shapes)
        scans.append(
            dict(
                origin_m=station.tolist(),
                points_m=(station + r[:, None] * dirs).tolist(),
                stamp_ns=i + 1,
                beam_indices=list(range(len(r))),
                ranges_m=r.tolist(),
                empty_ranges_m=np.full(len(r), 18.0).tolist(),
            )
        )
    return dict(
        frame_id="map", stamp_ns=len(scans), observation_id="independent-ray-fixture", scans=scans
    )


GRID = OccupancyMap(np.zeros((400, 400), dtype="int8"), 0.05, (-10, -10, 0))
BAY = dict(id="test", map_id="unit", polygon=body(0, 0, 0, 8, 5).tolist(), center=[0, 0], yaw=0)
PRIOR = dict(length_m=4.6, width_m=1.82)


@pytest.mark.parametrize("shape", [(0.34, -0.25, 0.20, 5.0, 1.9), (-0.3, 0.47, -0.18, 3.9, 1.65)])
def test_offset_rotation_and_size(shape):
    outline = body(*shape)
    obs = capture([outline], [[-3.7, 1.9], [-3.7, -1.8], [3.8, 0.2]])
    result = fit_vehicle(obs, BAY, GRID, PRIOR)
    assert polygon_iou(outline, result["corners_m"]) > 0.96
    assert 3 <= result["fit_quality"]["observed_faces"] <= 4
    assert result["fit_residual_m"] < 0.03
    assert result["semantic_class_status"] == "unconfirmed_geometry_candidate"
    for face in result["faces"]:
        total = sum(
            math.dist(*s) for s in face["estimated_segments_m"] + face["observed_segments_m"]
        )
        assert total == pytest.approx(math.dist(*face["segment_m"]))
    assert fit_vehicle(obs, BAY, GRID, PRIOR) == result


def test_one_end_reports_missing_length_and_observed_width():
    obs = capture([body(0.2, 0.15, 0.0, 5.2, 2.1)], [[-4.0, 0.0]])
    result = fit_vehicle(obs, BAY, GRID, PRIOR)
    assert result["fit_quality"]["observed_faces"] == 1
    assert result["fit_quality"]["uses_size_prior"]
    assert "prior" in result["dimension_sources"]["length_m"]
    assert abs(result["width_m"] - 2.1) < 0.08
    assert abs(result["length_m"] - PRIOR["length_m"]) < 0.01
    assert sum(f["status"] == "estimated" for f in result["faces"]) == 3


def test_stationary_map_suppression_and_other_obstacle():
    assert fit_vehicle(capture([], [[0, 0]]), BAY, GRID, PRIOR) is None
    fixture = body(0, 0, 0, 0.32, 0.35)
    assert fit_vehicle(capture([fixture], [[-2.5, 0.1]]), BAY, GRID, PRIOR) is None
    outline = body(0.1, 0.1, 0.05, 4.85, 1.88)
    obstacle = body(-1.5, 1.65, 0.3, 0.35, 0.34)
    obs = capture([outline, obstacle], [[-3.7, 1.95], [-3.7, -1.8], [3.8, 0.3]])
    report = fit_vehicle(obs, BAY, GRID, PRIOR)
    assert polygon_iou(report["corners_m"], outline) > 0.96
    changed = independent_obstacles(obs, report, GRID)
    assert changed
    for cell in changed:
        assert np.linalg.norm(np.mean(cell["corners_m"], axis=0) - [-1.5, 1.65]) < 0.4
    obs["map_id"] = "wrong"
    with pytest.raises(ValueError, match="map"):
        fit_vehicle(obs, BAY, GRID, PRIOR)


def test_empty_map_without_baseline_excludes_walls_unknown_and_outside():
    image = np.zeros((12, 14), dtype=np.int8)
    image[:, 0] = 100
    image[3:5, 7:9] = -1
    grid = OccupancyMap(image, 0.05, (1, 2, -0.25))
    hits = grid.pixel_to_map([[0, 1], [1, 4], [8, 4], [10, 5], [18, 7]])
    obs = dict(frame_id="map", scans=[dict(points_m=hits.tolist())])
    new, ids = new_returns(obs, grid)
    np.testing.assert_allclose(new, [hits[3]])
    assert ids.tolist() == [0]


def test_differencing_rejects_station_motion_and_bad_pairing():
    scan = {
        "points_m": [[0.2, -0.1]],
        "origin_m": [0.0, 0.0],
        "empty_origin_m": [0.0, 0.4],
        "ranges_m": [0.22],
        "empty_ranges_m": [None],
        "beam_indices": [0],
    }
    obs = dict(frame_id="map", scans=[scan])
    with pytest.raises(ValueError, match="stationary"):
        new_returns(obs, GRID)
    scan["empty_origin_m"] = scan["origin_m"]
    scan["empty_map_from_laser"] = {"quaternion_xyzw": [0, 0, 0, 1]}
    scan["map_from_laser"] = {"quaternion_xyzw": [0, 0, 1, 0]}
    with pytest.raises(ValueError, match="bearing"):
        new_returns(obs, GRID)
    scan["beam_indices"] = [-1]
    with pytest.raises(ValueError, match="beam indices"):
        new_returns(obs, GRID)


def test_disjoint_single_scan_cell_needs_a_second_measurement():
    one_scan = dict(points_m=[[1.012, 0.11], [1.013, 0.11]], stamp_ns=10)
    obs = dict(frame_id="map", scans=[one_scan, one_scan])
    assert independent_obstacles(obs, None, GRID) == []
    obs["scans"][1] = dict(one_scan, stamp_ns=20)
    obstacle = independent_obstacles(obs, None, GRID)
    assert len(obstacle) == 1
    assert obstacle[0]["support_points"] == 4
    assert obstacle[0]["scan_indices"] == [0, 1]
