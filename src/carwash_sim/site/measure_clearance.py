"""Replay the real truth trace against the physical footprint and collision boxes."""

import argparse
import gzip
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def rectangle_clearance(pose, half, boxes):
    """Exact Euclidean distance for oriented chassis and world-axis-aligned rectangles."""
    x, y, yaw = pose
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    rel = boxes[:, :2] - [x, y]
    ext = boxes[:, 2:] / 2
    # Four separating axes. Vertices alone would miss crossing edges.
    separated = np.any(np.abs(rel) > ext + np.abs(rotation) @ half, axis=1)
    separated |= np.any(np.abs(rel @ rotation) > half + ext @ np.abs(rotation), axis=1)
    if not np.all(separated):
        return 0.0
    sign = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    body_corners = (sign * half) @ rotation.T
    wall_to_body = (rel[:, None, :] + sign * ext[:, None, :]) @ rotation
    v1 = np.maximum(np.abs(wall_to_body) - half, 0)
    v2 = np.maximum(np.abs(body_corners - rel[:, None, :]) - ext[:, None, :], 0)
    return float(min(np.linalg.norm(v1, axis=2).min(), np.linalg.norm(v2, axis=2).min()))


def report(sim, validation):
    model = ET.parse(sim / "site.sdf")
    boxes = np.array(
        [
            [
                *np.fromstring(c.findtext("pose"), sep=" ")[:2],
                *np.fromstring(c.findtext("geometry/box/size"), sep=" ")[:2],
            ]
            for c in model.findall(".//model[@name='archived_occupied']/link/collision")
        ]
    )
    robot = model.find(".//model[@name='washbot']/link[@name='chassis']/collision/geometry/box")
    half = np.fromstring(robot.findtext("size"), sep=" ")[:2] / 2
    fixture = ET.parse(validation / "test_fixture.sdf").find("model")
    extra = [
        *np.fromstring(fixture.findtext("pose"), sep=" ")[:2],
        *np.fromstring(fixture.findtext("link/collision/geometry/box/size"), sep=" ")[:2],
    ]
    both = np.vstack([boxes, extra])
    mins = {}
    samples = 0
    overlaps = 0
    with gzip.open(validation / "telemetry.jsonl.gz", "rt") as file:
        for line in file:
            r = json.loads(line)
            gap = rectangle_clearance(r["truth"], half, both if r["fixture"] else boxes)
            mins[r["phase"]] = min(mins.get(r["phase"], math.inf), gap)
            overlaps += gap == 0
            samples += 1
    info = dict(
        samples=samples,
        footprint_size_m=(2 * half).tolist(),
        sampled_overlap_count=overlaps,
        minimum_physical_clearance_m=min(mins.values()),
        minimum_by_phase_m=mins,
    )
    (validation / "clearance.json").write_text(json.dumps(info, indent=2) + "\n")
    if overlaps:
        raise ValueError(f"{overlaps} trace samples overlap the loaded solid geometry")
    return info


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sim", type=Path)
    p.add_argument("validation", type=Path)
    args = p.parse_args()
    print(json.dumps(report(args.sim, args.validation), indent=2))
