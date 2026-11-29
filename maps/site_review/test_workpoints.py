import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from maps.site_review.server import Conflict, Review
from maps.site_review.vehicles import case_layers, vehicle_index
from maps.site_vehicle.inputs import checksums, get_json, make_observation, put_json
from src.washbot_mapping.test.test_vehicle_lidar import body, capture
from src.washbot_mapping.washbot_mapping.vehicle_workpoints import load_workpoints, relocate_workpoint


def test_manual_workpoints_follow_confirmed_boundary(tmp_path):
    site, run, state = (tmp_path / name for name in ("site", "run", "review"))
    map_yaml = site / "occupancy/map.yaml"
    put_json(map_yaml, dict(image="map.pgm", resolution=0.05, origin=[-6, -6, 0],
                           negate=0, free_thresh=0.196, occupied_thresh=0.65))
    assert cv2.imwrite(str(map_yaml.with_suffix(".pgm")), np.full((240, 240), 254, np.uint8))
    (site / "SHA256SUMS").write_text("")
    hashes = checksums(site)
    put_json(run / "geometry/candidates.json", dict(
        map_id=site.name,
        map_sha256={key: hashes[f"occupancy/map.{key}"] for key in ("yaml", "pgm")},
        bays=[],
    ))
    put_json(run / "sim/analysis.json", {"trajectory_xy_m": []})
    case = "V18"
    scans = capture([body(0, 0, 0, 4.15, 1.82)], [[-4, -3], [-4, 3], [4, -3], [4, 3]])["scans"]
    put_json(run / "vehicle/cases" / case / "observation.json", make_observation(scans, site))

    review = Review(site, run, state)
    bay = dict(id="bay_01", corners_m=[[-3, -2], [3, -2], [3, 2], [-3, 2]], source="human")
    request = dict(bay_id=bay["id"], case=case, revision=0)
    preview = review.calculate_workpoints(dict(request, corners_m=bay["corners_m"]))
    assert preview["bay_source"] == "human_preview"
    assert preview["summary"]["valid_count"] == 6
    assert review.saved_workpoints(case, bay["id"]) is None

    doc = dict(bays=[bay], revision=0, map_checksums=review.map_hashes,
               confirmation_status="confirmed")

    def move(packet, point, revision=0, *, preview=True):
        old = next(p for p in packet["workpoints"] if p["id"] == point)
        pose, normal = old["target_pose"], old["normal_m"]
        target = [pose["x"] - 0.4 * normal[1], pose["y"] + 0.4 * normal[0]]
        result = review.move_workpoint(dict(
            request, revision=revision, preview=preview, point_id=point,
            snapshot=packet["snapshot"], target_m=target,
        ))
        new = next(p for p in result["workpoints"] if p["id"] == point)
        assert new["status"] == "valid" and new["manually_adjusted"]
        delta = [new["target_pose"][axis] - pose[axis] for axis in ("x", "y")]
        assert delta[1] * normal[0] - delta[0] * normal[1] == pytest.approx(
            0.4, abs=review.grid.resolution,
        )
        assert new["feature_position_m"] == old["feature_position_m"]
        assert new["working_distance_m"] == pytest.approx(old["working_distance_m"])
        assert new["heading_error_rad"] == pytest.approx(0)
        assert [p for p in result["workpoints"] if p["id"] != point] == [
            p for p in packet["workpoints"] if p["id"] != point
        ]
        return result

    adjusted = preview
    for point in ("S1", "S2", "S3", "S4", "E1", "E2"):
        adjusted = move(adjusted, point)
    with pytest.raises(Conflict):
        move(preview, "S1")
    assert review.saved_workpoints(case, bay["id"]) is None

    binding = dict(case=case, bay_id=bay["id"], preview=True, snapshot=adjusted["snapshot"])
    other_corners = dict(bay, corners_m=[[3, 3], [5, 3], [5, 5], [3, 5]])
    with pytest.raises(Conflict):
        review.save(dict(doc, bays=[other_corners], workpoint_snapshot=binding))
    assert review.saved()["revision"] == 0

    review.save(dict(doc, workpoint_snapshot=binding))
    with pytest.raises(Conflict):
        review.calculate_workpoints(request)
    stored = review.saved_workpoints(case, bay["id"])
    assert stored["bay_source"] == "human_confirmed"
    assert stored["workpoints"] == adjusted["workpoints"]
    stored = move(stored, "E1", revision=1, preview=False)
    assert Review(site, run, state).saved_workpoints(case, bay["id"]) == stored
    vehicle = case_layers(review, case)
    assert vehicle["bay"]["corners_m"] == bay["corners_m"]
    assert vehicle["packet"]["workpoints"] == stored["workpoints"]
    assert len(vehicle["scans"]) == len(scans)
    review.save(dict(doc, revision=1, workpoint_snapshot=dict(
        binding, preview=False, snapshot=stored["snapshot"],
    )))
    assert review.saved_workpoints(case, bay["id"])["workpoints"] == stored["workpoints"]

    review.save(dict(doc, revision=2, bays=[other_corners]))
    assert review.saved_workpoints(case, bay["id"]) is None
    assert review.confirmed_vehicle_results(case) == {}
    assert review.calculate_workpoints(dict(request, revision=3))["workpoints"] == []


def test_v07_aligned_layout_replans_and_rejects_unclear_space(tmp_path):
    site = Path(__file__).resolve().parents[2] / "maps/real_world/20261124_site_v1"
    run = tmp_path / "run"
    hashes = checksums(site)
    put_json(run / "geometry/candidates.json", dict(
        map_id=site.name,
        map_sha256={key: hashes[f"occupancy/map.{key}"] for key in ("yaml", "pgm")},
        bays=[],
    ))
    put_json(run / "sim/analysis.json", {"trajectory_xy_m": []})
    review = Review(site, run, tmp_path / "review")
    case, bay_id = "V07", "bay_01"
    request = dict(case=case, bay_id=bay_id, revision=0, layout=True)
    yaw = math.radians(10.25)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, s], [-s, c]])
    half = np.array([[-2.3, -1], [2.3, -1], [2.3, 1], [-2.3, 1]])

    def box(center):
        return (half @ rotation + center).tolist()

    compact = review.calculate_workpoints(dict(request, corners_m=box([0.95, 0.5])))
    assert compact["layout"]["body_reason"] is None
    assert compact["summary"]["valid_count"] == 6
    preferred_distance = compact["parameters"]["tool"]["working_distance_m"]
    minimum_distance = compact["parameters"]["nozzle_min_distances_m"]["wheel"]
    for row in compact["workpoints"]:
        assert row["coverage"]["free_ratio"] == pytest.approx(1, abs=1e-9)
        assert row["clearance_m"] > 0
        assert row["heading_error_rad"] == pytest.approx(0)
        if row["feature"] == "wheel":
            assert row["working_distance_m"] == pytest.approx(minimum_distance)
            parallel_error = math.remainder(row["target_pose"]["yaw"] - yaw, math.pi)
            assert parallel_error == pytest.approx(0)
        else:
            assert row["working_distance_m"] == pytest.approx(preferred_distance)
    assert compact["workpoints"][5]["target_pose"]["yaw"] == pytest.approx(yaw)

    side = compact["workpoints"][0]
    current = np.array([side["target_pose"][axis] for axis in ("x", "y")])
    nx, ny = side["normal_m"]
    closer = (current - 0.15 * np.array([nx, ny])).tolist()
    unchanged = review.move_workpoint(dict(request, point_id="S1", target_m=closer, preview=True,
                                         snapshot=compact["snapshot"]))
    assert unchanged["snapshot"] == compact["snapshot"]

    along_side = current + 0.15 * np.array([-ny, nx])
    outward = (along_side + 0.05 * np.array([nx, ny])).tolist()
    moved = review.move_workpoint(dict(request, point_id="S1", target_m=outward, preview=True,
                                     snapshot=compact["snapshot"]))
    assert moved["summary"]["valid_count"] == 6
    side = moved["workpoints"][0]
    assert side["manually_adjusted"]
    assert side["working_distance_m"] == pytest.approx(minimum_distance)
    assert [side["target_pose"][a] for a in ("x", "y")] == pytest.approx(along_side)
    assert math.remainder(side["target_pose"]["yaw"] - yaw, math.pi) == pytest.approx(0)

    rear = moved["workpoints"][5]
    rear_xy = np.array([rear["target_pose"][axis] for axis in ("x", "y")])
    nx, ny = rear["normal_m"]
    dragged = (rear_xy - 0.2 * np.array([-ny, nx])).tolist()
    rear_move = review.move_workpoint(dict(request, point_id="E2", target_m=dragged, preview=True,
                                         snapshot=moved["snapshot"]))
    assert rear_move["summary"]["valid_count"] == 6
    assert rear_move["workpoints"][:5] == moved["workpoints"][:5]
    assert rear_move["workpoints"][5]["manually_adjusted"]
    assert rear_move["workpoints"][5]["target_pose"]["yaw"] == pytest.approx(yaw)

    narrower = review.calculate_workpoints(dict(request, corners_m=box([0.8, 0.5])))
    assert narrower["layout"]["body_reason"] is None
    assert narrower["summary"]["valid_count"] == 6
    assert any(row.get("adjusted_to_clearance") for row in narrower["workpoints"][:4])

    initial = review.calculate_workpoints(dict(request, corners_m=box([1.2, 0.95])))
    assert initial["layout"]["body_reason"] is None
    assert initial["layout"]["body_coverage"]["free_ratio"] == pytest.approx(1, abs=1e-9)
    assert initial["vehicle"]["center_m"] == pytest.approx([1.2, 0.95])
    assert initial["vehicle"]["yaw_rad"] == pytest.approx(yaw)
    assert initial["summary"]["valid_count"] == 4
    assert [row["id"] for row in initial["workpoints"] if row["status"] != "valid"] == ["S1", "S2"]
    assert initial["parameters"]["footprint_padding_m"] == pytest.approx(0.01)
    assert math.dist(*initial["workpoints"][0]["footprint_m"][:2]) == pytest.approx(0.42)
    with pytest.raises(ValueError, match="未找到通过净空检查"):
        review.move_workpoint(dict(request, point_id="S1", target_m=[3.5, 1.5], preview=True,
                                   snapshot=initial["snapshot"]))

    corners = box([1.35, 1.0])
    shifted = review.calculate_workpoints(dict(request, corners_m=corners))
    assert shifted["vehicle"]["center_m"] == pytest.approx([1.35, 1.0])
    assert shifted["summary"]["valid_count"] == 4
    for old, new in zip(initial["workpoints"], shifted["workpoints"]):
        assert math.dist([old["target_pose"][a] for a in ("x", "y")],
                         [new["target_pose"][a] for a in ("x", "y")]) > 0.05

    packet = review.move_workpoint(dict(request, point_id="E1", target_m=[4.3, -0.5],
                                       preview=True, snapshot=shifted["snapshot"]))
    assert packet["summary"]["valid_count"] == 4
    end = packet["workpoints"][4]
    assert end["manually_adjusted"]
    nx, ny = end["normal_m"]
    tangent_shift = np.subtract(end["nozzle_position_m"], end["body_surface_m"]) @ [-ny, nx]
    assert abs(tangent_shift) == pytest.approx(packet["parameters"]["nozzle_tangent_limits_m"]["end"])
    binding = dict(case=case, bay_id=bay_id, layout=True, preview=True, snapshot=packet["snapshot"])
    review.save(dict(bays=[dict(id=bay_id, corners_m=corners, source="human")],
                     revision=0, map_checksums=review.map_hashes, confirmation_status="confirmed",
                     workpoint_snapshot=binding))
    reopened = Review(site, run, tmp_path / "review")
    loaded = reopened.saved_workpoints(case, bay_id, layout=True)
    assert loaded["workpoints"] == packet["workpoints"]
    summary, = vehicle_index(reopened)["cases"]
    assert summary["id"] == case and summary["confirmed"]
    vehicle = case_layers(reopened, case)
    assert vehicle["bay"]["corners_m"] == corners
    assert vehicle["packet"]["bay_revision"] == loaded["bay_revision"] == 1
    assert vehicle["packet"]["workpoints"] == loaded["workpoints"]
    assert vehicle["scans"] == [] and vehicle["truth"] is None
    assert review.saved_workpoints(case, bay_id) is None
    with pytest.raises(ValueError, match="requires explicit opt-in"):
        load_workpoints(review.workpoint_path(case, bay_id, layout=True),
                        site / "occupancy/map.yaml", review.path)
    path = review.workpoint_path(case, bay_id, layout=True)
    legacy = get_json(path)
    del legacy["parameters"]["straight_rear_approach"]
    rear = legacy["workpoints"][5]
    nx, ny = rear["normal_m"]
    xy = np.array([rear["target_pose"][axis] for axis in ("x", "y")])
    legacy = relocate_workpoint(legacy, review.grid, "E2", xy + 0.2 * np.array([-ny, nx]))
    assert abs(legacy["workpoints"][5]["target_pose"]["yaw"] - yaw) > 0.1
    put_json(path, legacy)
    restored = review.saved_workpoints(case, bay_id, layout=True)
    assert restored["workpoints"][:5] == legacy["workpoints"][:5]
    assert restored["workpoints"][5]["status"] == "valid"
    assert restored["workpoints"][5]["target_pose"]["yaw"] == pytest.approx(yaw)
    assert get_json(path) == legacy
    legacy["layout"]["checks_version"] = 3
    put_json(path, legacy)
    assert review.saved_workpoints(case, bay_id, layout=True) is None
    assert vehicle_index(review)["cases"] == []

    for center, reason in [([1.2, 1.35], "planned_body_occupied"),
                           ([0.3, 0.7], "planned_body_unknown"),
                           ([-9.5, -9.5], "planned_body_unknown")]:
        rejected = review.calculate_workpoints(dict(request, revision=1, corners_m=box(center)))
        assert rejected["layout"]["body_reason"] == reason
        assert rejected["summary"]["valid_count"] == 0
        with pytest.raises(ValueError, match="规划车身完全落在已知自由区"):
            review.move_workpoint(dict(request, revision=1, point_id="E1", target_m=[4.3, -0.5],
                                       preview=True, snapshot=rejected["snapshot"]))
