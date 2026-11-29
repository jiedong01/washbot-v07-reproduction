"""Place a configured vehicle at the manually drawn bay's center and heading."""

import math

import numpy as np
import yaml

from maps.site_vehicle.inputs import ROOT, SCENES, TOUR_CONFIG, digest
from src.washbot_mapping.washbot_mapping.envelope_polygon import envelope_corners
from src.washbot_mapping.washbot_mapping.vehicle_workpoints import (
    EPS, NoValidWorkpoint, generate_workpoints, load_config, relocate_workpoint, workpoint_summary,
)


LAYOUT_CHECKS_VERSION = 4


def layout_profiles(map_id):
    raw = SCENES.read_bytes()
    scenes = yaml.safe_load(raw)
    if scenes["map_id"] != map_id:
        return {}
    source = str(SCENES.relative_to(ROOT))
    checksum = digest(raw)
    return {
        case: dict(dimensions={**scenes["vehicle"], **entry.get("dimensions", {})},
                   path=source, sha256=checksum)
        for case, entry in scenes["cases"].items() if not entry.get("empty")
    }


def plan_workpoints(grid, bay, context, case, profile):
    dimensions = profile["dimensions"]
    length, width = dimensions["length_m"], dimensions["width_m"]
    source = f"{profile['path']}#{case}"
    outline = [list(xy) for xy in envelope_corners(*bay["center"], bay["yaw"], length, width)]
    vehicle = dict(
        vehicle_id=f"planned_{bay['id']}", bay_id=bay["id"], source=source,
        center_m=bay["center"], yaw_rad=bay["yaw"], corners_m=outline,
        length_m=length, width_m=width,
        axle_geometry=dict(wheelbase_m=dimensions["wheelbase_m"], track_m=dimensions["track_m"],
                           source=source),
    )
    config = load_config(ROOT)
    raw = TOUR_CONFIG.read_bytes()
    tour = yaml.safe_load(raw)
    padding = tour["navigation"]["footprint_padding_m"]
    footprint = np.asarray(config["footprint_m"], dtype=float)
    footprint += np.sign(footprint) * padding
    side_tool = {**config["tool"], **tour["tool"]}
    axis = np.array([math.cos(side_tool["axis_yaw_base_rad"]), math.sin(side_tool["axis_yaw_base_rad"])])
    inset = (footprint @ axis).max() - np.asarray(side_tool["offset_base_m"]) @ axis
    # The parallel approach can start a quarter cell beyond the padded chassis edge.
    # Candidate footprints are checked at their actual sub-cell positions.
    side_min = min(side_tool["working_distance_m"], max(0, float(inset)) + grid.resolution / 4)
    config.update(
        footprint_m=footprint.tolist(),
        footprint_padding_m=padding,
        parallel_side_tool=side_tool,
        straight_rear_approach=True,
        nozzle_min_distances_m=dict(wheel=side_min),
        nozzle_tangent_limits_m=dict(wheel=dimensions["tyre_radius_m"],
                                     end=config["tool"]["working_distance_m"]),
    )
    config["parameter_sources"][str(TOUR_CONFIG.relative_to(ROOT))] = digest(raw)
    packet = generate_workpoints(
        vehicle, grid, dict(context, observation_id=None, stamp_ns=0), config,
    )
    body_coverage = grid.coverage(outline)
    body_reason = None
    if body_coverage["occupied_ratio"] > EPS:
        body_reason = "planned_body_occupied"
    elif body_coverage["unknown_ratio"] > EPS:
        body_reason = "planned_body_unknown"
    packet.update(
        independent_obstacles=[],
        layout=dict(case=case, profile_source=source, profile_sha256=profile["sha256"],
                    checks_version=LAYOUT_CHECKS_VERSION, body_coverage=body_coverage,
                    body_reason=body_reason),
    )
    if body_reason:
        occupied = body_reason == "planned_body_occupied"
        for row in packet["workpoints"]:
            row["reasons"].append(body_reason)
            if occupied or row["status"] == "valid":
                row.update(status="blocked" if occupied else "unknown", reason=body_reason)
        packet["summary"] = workpoint_summary(packet["workpoints"])
        return packet

    for row in packet["workpoints"]:
        if row["status"] == "valid":
            continue
        pose = row["target_pose"]
        try:
            packet = relocate_workpoint(packet, grid, row["id"], [pose["x"], pose["y"]], manual=False)
        except NoValidWorkpoint:
            continue
    return packet


def align_saved_rear_point(packet, grid):
    """Apply the straight E2 heading to saved plans while retaining the other rows."""
    parameters = packet["parameters"]
    if parameters.get("straight_rear_approach"):
        return packet
    packet = dict(packet, parameters=dict(parameters, straight_rear_approach=True))
    if packet["layout"]["body_reason"]:
        return packet
    rear = next(row for row in packet["workpoints"] if row["id"] == "E2")
    pose = rear["target_pose"]
    return relocate_workpoint(
        packet, grid, "E2", [pose["x"], pose["y"]], manual=rear.get("manually_adjusted", False),
        fallback_to_nominal=True,
    )
