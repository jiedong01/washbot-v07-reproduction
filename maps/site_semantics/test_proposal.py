"""Metric projection, grounded visual decisions and replayable validation."""

import copy
import json
import math
import unittest

import numpy as np

from maps.site_geometry.grid import OccupancyMap, quad_metrics
from maps.site_semantics.board import answer_schema, expand_decision
from maps.site_semantics.gateway import response_document
from maps.site_semantics.inputs import ImageSource, atlas_to_map, floor_xy, map_to_atlas
from maps.site_semantics.proposal import review, validate_json


class ProposalTests(unittest.TestCase):
    def setUp(self):
        self.grid = OccupancyMap(np.zeros((150, 200), dtype="int8"), 0.05, (-4.0, -3.0, 0.3))
        self.scale = 4
        self.color = np.zeros((600, 800, 3), dtype="uint8")
        self.source = ImageSource(
            "orthomosaic",
            self.color,
            np.ones(self.color.shape[:2], "uint8"),
            {"type": "orthomosaic"},
        )
        points = np.array([[0.0, 0.0], [4.0, 0.0], [4.0, 2.0], [0.0, 2.0]])
        self.bay = {
            "id": "b",
            "corners_m": points.tolist(),
            **quad_metrics(points),
            "coverage": self.grid.coverage(points),
        }
        self.new = points + [0, 0.20]

        def point(p):
            return dict(zip(["x", "y"], map_to_atlas(self.grid, 4, p).tolist()))

        self.decision = {
            "id": "b",
            "status": "corrected",
            "method": "align_edges",
            "evidence": [
                {
                    "source_id": "orthomosaic",
                    "edge_index": 0,
                    "description": "white marking",
                    "points_px": [point([1, 0.2]), point([2, 0.2])],
                }
            ],
            "uncertainties": ["unverified far end"],
            "confidence": 0.7,
            "same_bay_as": "",
            "requires_manual_confirmation": True,
        }

    def evaluate(self, decision):
        return review([decision], [self.bay], [self.source], self.grid, self.scale)[0]

    def test_center_alignment_and_true_pixel_corners(self):
        uv = np.array([[0.3, 17.25], [798.125, 500.0]])
        np.testing.assert_allclose(map_to_atlas(self.grid, 4, atlas_to_map(self.grid, 4, uv)), uv)
        b = self.evaluate(self.decision)
        self.assertTrue(b["usable"], b["validation_errors"])
        np.testing.assert_allclose(b["corners_m"], self.new, atol=1.0e-10)
        self.assertEqual(b["observed_edge_indices"], [0])
        self.assertAlmostEqual(b["comparison"]["center_displacement_m"], 0.2)
        self.assertAlmostEqual(b["comparison"]["iou"], 1.8 / 2.2)

    def test_semantic_edge_alignment_preserves_dimensions(self):
        b = self.evaluate(self.decision)
        self.assertTrue(b["usable"], b["validation_errors"])
        np.testing.assert_allclose(b["corners_m"], self.new, atol=1.0e-10)
        self.assertAlmostEqual(b["edge_fit"]["span_m"], 1)
        self.assertAlmostEqual(b["comparison"]["length_delta_m"], 0)

    def test_unobserved_and_invalid_confidence(self):
        self.source.mask[:] = 0
        self.decision["confidence"] = -1
        invalid = self.evaluate(self.decision)
        self.assertFalse(invalid["usable"])
        self.assertGreaterEqual(len(invalid["validation_errors"]), 2)
        self.assertFalse(any(invalid["localized_evidence"][0]["observed"]))
        self.assertEqual(invalid["corners_m"], [])

    def test_two_supported_sides_measure_width(self):
        opposite = copy.deepcopy(self.decision["evidence"][0])
        opposite.update(
            edge_index=2,
            points_px=[
                dict(zip(("x", "y"), map_to_atlas(self.grid, 4, [x, 2.5]).tolist()))
                for x in [1.0, 2.0]
            ],
        )
        self.decision["evidence"].append(opposite)
        bay = self.evaluate(self.decision)
        self.assertTrue(bay["usable"], bay["validation_errors"])
        self.assertAlmostEqual(bay["width_m"], 2.3)
        self.assertEqual(bay["observed_edge_indices"], [0, 2])

    def test_abstention_has_no_fabricated_comparison(self):
        self.decision.update(method="none", status="insufficient_evidence")
        b = self.evaluate(self.decision)
        self.assertIsNone(b["comparison"])
        self.assertEqual(b["corners_m"], [])
        self.assertEqual(b["validation_errors"], [])
        self.assertEqual(len(b["localized_evidence"][0]["points_m"]), 2)

    def test_crop_projection_and_optical_rays(self):
        # Optical z points down and optical y points towards map -y.
        T = np.diag([1.0, -1.0, -1.0, 1.0])
        T[:3, 3] = [1.0, 2.0, 2.0]
        K = np.array([[100, 0, 80], [0, 100, 75], [0, 0, 1.0]])
        mask = np.ones((80, 90), "uint8")
        source = ImageSource(
            "frame_4",
            self.color[:80, :90],
            mask,
            {
                "type": "rgb_floor_crop",
                "K": K,
                "map_from_optical": T,
                "ground_plane": [0, 0, 1, 0],
                "crop_origin_px": [20, 25],
            },
        )
        actual = source.points_in_map([[60, 50], [70, 60]], self.grid, self.scale)
        np.testing.assert_allclose(actual, [[1.0, 2.0], [1.2, 1.8]])
        self.assertTrue(np.isnan(floor_xy([[80, 75]], K, np.eye(4), [1, 0, 0, 1])).all())

    def test_wrong_id_duplicate_and_wrong_target(self):
        source = {"source_id": "orthomosaic", "points_px": [[10, 30], [50, 60]]}
        response = {
            "image_id": "test",
            "bays": [
                {
                    "id": "b",
                    "status": "insufficient_evidence",
                    "evidence": [{"feature": "L1", "description": "drain", "boundary_edge": -1}],
                    "confidence": 0.8,
                    "uncertainties": ["ends missing"],
                    "same_bay_as": "",
                    "requires_manual_confirmation": True,
                }
            ],
        }
        schema = answer_schema("test", ["b"], ["L1"])
        validate_json(response, schema)
        expanded = expand_decision(response, {"L1": source})
        self.assertEqual(
            expanded[0]["evidence"][0]["points_px"], [{"x": 10, "y": 30}, {"x": 50, "y": 60}]
        )
        response["image_id"] = "wrong"
        with self.assertRaises(ValueError):
            validate_json(response, schema)
        with self.assertRaises(ValueError):
            review([self.decision, self.decision], [self.bay], [self.source], self.grid, 4)

    def test_overlapping_results_are_visible_for_review_only(self):
        other = {**self.bay, "id": "c"}
        decisions = [self.decision, {**self.decision, "id": "c"}]
        b, c = review(decisions, [self.bay, other], [self.source], self.grid, 4)
        self.assertAlmostEqual(b["other_bay_iou"]["c"], 1)
        self.assertFalse(b["usable"] or c["usable"])

    def test_model_completion_and_refusal(self):
        body = {
            "status": "completed",
            "model": "test",
            "reasoning": {"effort": "max"},
            "usage": {"total_tokens": 15},
            "output": [
                {
                    "type": "message",
                    "content": [{"type": "output_text", "text": json.dumps({"test": 1})}],
                }
            ],
        }
        self.assertEqual(response_document(body, "test", "max"), {"test": 1})
        body["output"][0]["content"][0] = {"type": "refusal", "refusal": "test fixture"}
        with self.assertRaises(ValueError):
            response_document(body, "test", "max")
        body.update(status="incomplete")
        with self.assertRaises(ValueError):
            response_document(body, "test", "max")
        with self.assertRaises(ValueError):
            validate_json(math.inf, {"type": "number"})


if __name__ == "__main__":
    unittest.main()
