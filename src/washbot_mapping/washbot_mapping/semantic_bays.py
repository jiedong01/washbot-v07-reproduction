"""Read human-reviewed bay polygons for consumers in the original map frame."""

import hashlib
import math
from pathlib import Path
import yaml


def load_confirmed_bays(path, map_yaml):
    """Return {id: {polygon, center, yaw, ...}} for a matching Nav2 map.

    The centre is the area centroid of the bay. Its unsigned longitudinal axis
    gives no vehicle orientation. No vehicle pose or work target is derived.
    """
    doc = yaml.safe_load(Path(path).read_text())
    if doc.get("schema_version") != 1 or doc.get("frame_id") != "map":
        raise ValueError("Unsupported semantic bay schema or frame")
    if doc["confirmation_status"] != "confirmed" or not doc.get("confirmed_at"):
        raise ValueError("Bay boundaries are pending human confirmation")
    map_yaml = Path(map_yaml)
    image = map_yaml.parent / yaml.safe_load(map_yaml.read_text())["image"]
    for key, asset in [("occupancy/map.yaml", map_yaml), ("occupancy/map.pgm", image)]:
        if hashlib.sha256(asset.read_bytes()).hexdigest() != doc["map_checksums"][key]:
            raise ValueError(f"Semantic bay map checksum mismatch: {key}")
    result = {}
    for b in doc["bays"]:
        points = b["corners_m"]
        valid = len(points) == 4 and all(len(p) == 2 and all(map(math.isfinite, p)) for p in points)
        if (
            not valid
            or b["id"] in result
            or b["status"] != "confirmed"
            or not b["provenance"]["confirmed_at"]
        ):
            raise ValueError(f"Invalid confirmed bay: {b['id']}")
        result[b["id"]] = dict(
            polygon=points,
            center=b["center_m"],
            yaw=b["yaw_rad"],
            length_m=b["length_m"],
            width_m=b["width_m"],
            frame_id="map",
            map_id=doc["map_id"],
            coverage=b["coverage"],
            reference="undirected_bay_axis",
        )
    return result
