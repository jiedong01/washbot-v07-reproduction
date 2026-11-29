"""Independent stationary-pose checks on the archived map and on controlled maps."""

import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

from maps.site_geometry.grid import OccupancyMap
from washbot_mapping.vehicle_workpoints import (
    generate_workpoints,
    load_config,
    load_workpoints,
    relocate_workpoint,
    save_workpoints,
)

ROOT = Path(__file__).resolve().parents[3]
MAP = ROOT / "maps/real_world/20261124_site_v1/occupancy/map.yaml"


def rectangle(cx, cy, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        [cx + x * c - y * s, cy + x * s + y * c]
        for x, y in [
            (-length / 2, -width / 2),
            (length / 2, -width / 2),
            (length / 2, width / 2),
            (-length / 2, width / 2),
        ]
    ]


def vehicle(x=0.0, y=0.0, yaw=0.0, length=5.0, width=1.9):
    return dict(
        vehicle_id="test_vehicle",
        bay_id="sim_bay_01",
        center_m=[x, y],
        yaw_rad=yaw,
        length_m=length,
        width_m=width,
        corners_m=rectangle(x, y, yaw, length, width),
        source="truth_fixture",
    )


def context():
    return dict(
        map_id="20261124_site_v1",
        frame_id="map",
        bay_id="sim_bay_01",
        bay_revision=1,
        bay_source="simulation_fixture",
        bay_sha256="unused_in_memory",
        map_checksums={
            name: hashlib.sha256((MAP.parent / f).read_bytes()).hexdigest()
            for name, f in [("occupancy/map.yaml", "map.yaml"), ("occupancy/map.pgm", "map.pgm")]
        },
        observation_id="test_observation",
        stamp_ns=1000000000,
    )


class WorkpointTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT)
        self.grid = OccupancyMap(np.zeros((160, 200), dtype=np.int8), 0.05, (-5.0, -4.0, 0.0))
        self.context = context()

    def run_geometry(self, v, obstacles=()):
        return generate_workpoints(v, self.grid, self.context, self.config, obstacles)

    def test_mechanism_normal_full_footprint_and_euclidean_gaps(self):
        v = vehicle()
        v["axle_geometry"] = dict(wheelbase_m=2.8, track_m=1.6, source="truth_dimensions")
        doc = self.run_geometry(v)
        self.assertEqual(
            doc["summary"], dict(generated_count=6, valid_count=6, blocked_count=0, unknown_count=0)
        )
        self.assertEqual([w["status"] for w in doc["vehicle"]["wheels"]], ["estimated"] * 4)
        target = doc["workpoints"][0]
        np.testing.assert_allclose(target["feature_position_m"], [-1.4, 0.8])
        np.testing.assert_allclose(target["body_surface_m"], [-1.4, 0.95])
        np.testing.assert_allclose(target["nozzle_position_m"], [-1.4, 1.32])
        self.assertAlmostEqual(target["target_pose"]["x"], -1.4)
        self.assertAlmostEqual(target["target_pose"]["y"], 1.50)
        self.assertAlmostEqual(target["target_pose"]["yaw"], -math.pi / 2)
        self.assertAlmostEqual(target["working_distance_m"], 0.37)
        self.assertAlmostEqual(target["feature_distance_m"], 0.52)
        self.assertAlmostEqual(target["clearance_m"], 0.35)
        e1 = doc["workpoints"][4]
        np.testing.assert_allclose(e1["feature_position_m"], [2.5, 0.0])
        self.assertAlmostEqual(e1["target_pose"]["x"], 3.05)
        # Rotate the tool 90° on the chassis and move it away from both chassis axes.
        self.config["tool"].update(offset_base_m=[0.11, 0.07], axis_yaw_base_rad=math.pi / 2)
        changed = self.run_geometry(v)["workpoints"][0]
        np.testing.assert_allclose(changed["nozzle_position_m"], [-1.4, 1.32])
        self.assertAlmostEqual(abs(changed["target_pose"]["yaw"]), math.pi)
        self.assertAlmostEqual(changed["target_pose"]["x"], -1.29)
        self.assertAlmostEqual(changed["target_pose"]["y"], 1.39)
        self.assertAlmostEqual(changed["heading_error_rad"], 0.0)

    def test_prior_anchored_far_end_stays_unknown_on_free_grid(self):
        car = vehicle()
        car["dimension_sources"] = {
            "length_m": "size_prior_from_visible_face",
            "width_m": "opposing_scan_faces",
        }
        car["faces"] = [{"id": "x-", "status": "observed"}, {"id": "x+", "status": "estimated"}]
        points = {p["id"]: p for p in self.run_geometry(car)["workpoints"]}
        self.assertEqual(points["E1"]["reason"], "target_face_depends_on_size_prior")
        self.assertEqual(points["E1"]["status"], "unknown")
        self.assertEqual(points["E2"]["status"], "valid")
        self.assertIn("axle_location_depends_on_unseen_extent", points["S1"]["reasons"])

    def test_axle_profiles_and_independent_observation(self):
        v = vehicle()
        # Axles are not symmetric around the body centre. The supplied directed axis
        # is reversed relative to the canonical axis, making positions -1.60 and +1.20.
        v["axle_geometry"] = dict(
            wheelbase_m=2.8,
            track_m=1.60,
            axle_x_m=[-1.2, 1.6],
            axis_yaw_rad=math.pi,
            source="reference_sheet",
        )
        d = self.run_geometry(v)
        np.testing.assert_allclose(d["vehicle"]["wheels"][0]["position_m"], [-1.6, 0.8])
        del v["axle_geometry"]["axis_yaw_rad"]
        v["wheel_observations"] = [dict(position_m=[-1.62, 0.79], source="wheel_class_points")]
        d = self.run_geometry(v)
        wheels = d["vehicle"]["wheels"]
        self.assertEqual(
            [w["status"] for w in wheels], ["observed", "unknown", "unknown", "unknown"]
        )
        np.testing.assert_allclose(wheels[0]["position_m"], [-1.62, 0.79])
        s2 = d["workpoints"][1]
        self.assertIsNone(s2["target_pose"])
        self.assertEqual(s2["reason"], "asymmetric_axle_direction_unknown")
        self.assertEqual(len(s2["hypotheses"]), 2)
        np.testing.assert_allclose(
            sorted(q["target_pose"]["x"] for q in s2["hypotheses"]), [1.2, 1.6]
        )

    def test_reverse_axis_same_six_poses_and_estimated_wheels(self):
        docs = [self.run_geometry(vehicle(0.2, 0.1, 0.44 + k)) for k in (0.0, math.pi)]
        for w1, w2 in zip(*(d["vehicle"]["wheels"] for d in docs)):
            self.assertEqual(w1["status"], "estimated")
            np.testing.assert_allclose(w1["position_m"], w2["position_m"], atol=1.0e-10)
        for a, b in zip(*(d["workpoints"] for d in docs)):
            self.assertEqual(a["id"], b["id"])
            np.testing.assert_allclose(a["footprint_m"], b["footprint_m"], atol=1.0e-10)

    def test_dynamic_crossing_static_cell_unknown_and_crop(self):
        v = vehicle()
        doc = self.run_geometry(v)
        poses = {row["id"]: row["target_pose"] for row in doc["workpoints"]}
        px, py = poses["S1"]["x"], poses["S1"]["y"]
        # A narrow diagonal crosses both edges; the obstacle's vertices lie outside.
        crossing = dict(id="laser_cluster_2", corners_m=rectangle(px, py, math.pi / 4, 1.0, 0.012))
        doc = self.run_geometry(v, [crossing])
        self.assertEqual(doc["summary"]["blocked_count"], 1)
        row = doc["workpoints"][0]
        self.assertEqual(row["nearest_dynamic_id"], "laser_cluster_2")
        self.assertEqual(row["clearance_m"], 0.0)
        uv = np.floor(self.grid.map_to_pixel([px + 0.17, py + 0.17]) + 0.5).astype(int)
        self.grid.data[uv[1], uv[0]] = -1
        row = self.run_geometry(v)["workpoints"][0]
        self.assertEqual(row["status"], "unknown")
        self.assertGreater(row["coverage"]["unknown_ratio"], 0)
        self.grid.data[uv[1], uv[0]] = 100
        row = self.run_geometry(v)["workpoints"][0]
        self.assertEqual(row["reason"], "footprint_touches_static")
        self.assertEqual(row["nearest_static_pixel_uv"], uv.tolist())
        cropped = self.run_geometry(vehicle(2.05, 0.0))["workpoints"][4]
        self.assertEqual(cropped["status"], "unknown")
        self.assertGreater(cropped["coverage"]["outside_map_ratio"], 0.5)

    def test_relocate_uses_known_free_footprint_on_the_same_face(self):
        v = vehicle()
        target = self.run_geometry(v)["workpoints"][0]["target_pose"]
        xy = [target["x"], target["y"]]
        obstacle = dict(id="small_obstacle", corners_m=rectangle(*xy, 0.0, 0.14, 0.14))
        packet = dict(self.run_geometry(v, [obstacle]), independent_obstacles=[obstacle])
        self.assertEqual(packet["workpoints"][0]["status"], "blocked")
        moved = relocate_workpoint(packet, self.grid, "S1", xy)
        self.assertEqual(moved["summary"]["valid_count"], 6)
        point = moved["workpoints"][0]
        self.assertGreater(point["clearances_m"]["dynamic"], 0)
        self.assertEqual(point["surface_evidence"], packet["workpoints"][0]["surface_evidence"])
        self.assertAlmostEqual(point["working_distance_m"], 0.37)
        self.assertAlmostEqual(point["heading_error_rad"], 0.0)

        wall = dict(id="whole_side", corners_m=rectangle(0.0, xy[1], 0.0, 6.0, 0.30))
        packet = dict(self.run_geometry(v, [wall]), independent_obstacles=[wall])
        with self.assertRaisesRegex(ValueError, "未找到"):
            relocate_workpoint(packet, self.grid, "S1", xy)

        v["dimension_sources"] = dict(length_m="size_prior", width_m="opposing_scan_faces")
        packet = dict(self.run_geometry(v), independent_obstacles=[])
        with self.assertRaisesRegex(ValueError, "观测不足"):
            relocate_workpoint(packet, self.grid, "S1", xy)

    def test_rotated_map_and_gap_to_cell_edge(self):
        self.grid = OccupancyMap(
            np.zeros((100, 100), dtype=np.int8), 0.10, (1.0, -4.0, math.pi / 6)
        )
        # Transform the entire case into the grid's coordinates analytically.
        c, s = math.cos(math.pi / 6), math.sin(math.pi / 6)

        def world(p):
            return (1 + c * p[0] - s * p[1], -4 + s * p[0] + c * p[1])

        self.grid.data[99 - 69, 36] = 100  # local square [3.6,3.7] by [6.9,7.0].
        center = world([5.0, 5.0])
        v = vehicle(*center, math.pi / 6)
        v["axle_geometry"] = dict(wheelbase_m=2.8, track_m=1.6, source="reference")
        row = self.run_geometry(v)["workpoints"][0]  # local footprint top edge y=6.7.
        self.assertAlmostEqual(row["clearances_m"]["static"], 0.20)
        self.assertEqual(row["nearest_static_pixel_uv"], [36, 30])

    def test_readback_rejects_wrong_version_and_field_pending(self):
        def sha(path):
            return hashlib.sha256(path.read_bytes()).hexdigest()

        bay = dict(
            schema_version=1,
            scope="simulation_fixture",
            frame_id="map",
            map_id=self.context["map_id"],
            revision=1,
            confirmation_status="simulation_fixture",
            map_checksums=self.context["map_checksums"],
            bays=[dict(id="sim_bay_01", status="simulation_fixture")],
        )
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "test_bay.yaml"
            path = Path(tmp) / "workpoints.json"
            p.write_text(yaml.safe_dump(bay))
            self.context["bay_sha256"] = sha(p)
            doc = self.run_geometry(vehicle())
            save_workpoints(path, doc)
            self.assertEqual(load_workpoints(path, MAP, p, allow_simulation_fixture=True), doc)
            with self.assertRaisesRegex(ValueError, "opt-in"):
                load_workpoints(path, MAP, p)
            save_workpoints(path, {**doc, "summary": {**doc["summary"], "valid_count": 999}})
            with self.assertRaisesRegex(ValueError, "summary"):
                load_workpoints(path, MAP, p, allow_simulation_fixture=True)
            doc["map_checksums"] = {**doc["map_checksums"], "occupancy/map.pgm": "incorrect"}
            save_workpoints(path, doc)
            with self.assertRaisesRegex(ValueError, "map checksum"):
                load_workpoints(path, MAP, p, allow_simulation_fixture=True)
            p.write_text(yaml.safe_dump({**bay, "revision": 2}))
            with self.assertRaisesRegex(ValueError, "bay file hash"):
                load_workpoints(path, MAP, p, allow_simulation_fixture=True)
            bay.update(confirmation_status="pending", confirmed_at=None, scope="field")
            p.write_text(yaml.safe_dump(bay))
            self.context.update(bay_sha256=sha(p), bay_source="human_confirmed")
            save_workpoints(path, self.run_geometry(vehicle()))
            with self.assertRaisesRegex(ValueError, "pending"):
                load_workpoints(path, MAP, p)

            # Simulate a human-confirmed document on the temporary copy only.
            stamp = "2026-11-26T00:00:00Z"
            b = self.context["bay_id"]
            confirmed_bay = dict(
                id=b,
                status="confirmed",
                corners_m=rectangle(0, 0, 0, 6, 3),
                center_m=[0, 0],
                yaw_rad=0,
                length_m=6,
                width_m=3,
                coverage={},
                provenance={"confirmed_at": stamp},
            )
            bay.update(confirmation_status="confirmed", confirmed_at=stamp, bays=[confirmed_bay])
            p.write_text(yaml.safe_dump(bay))
            self.context["bay_sha256"] = sha(p)
            doc = self.run_geometry(vehicle())
            save_workpoints(path, doc)
            self.assertEqual(load_workpoints(path, MAP, p), doc)

    def test_empty_and_repeat(self):
        self.assertEqual(self.run_geometry(None)["workpoints"], [])
        with self.assertRaisesRegex(ValueError, "bound observation disagree on map_id"):
            self.run_geometry({**vehicle(), "map_id": "stale_map_id"})
        a, b = (self.run_geometry(vehicle()) for _ in range(2))
        for key in ("generation_ms", "generated_at"):
            del a[key], b[key]
        self.assertEqual(a, b)
        json.dumps(a, allow_nan=False)


if __name__ == "__main__":
    unittest.main()
