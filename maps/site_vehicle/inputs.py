"""Read the immutable map and the explicit human or simulation bay binding."""

import hashlib
import json
import os
from pathlib import Path
import tempfile

import yaml
from src.washbot_mapping.washbot_mapping.semantic_bays import load_confirmed_bays

ROOT = Path(__file__).resolve().parents[2]
SCENES = ROOT / "src/carwash_sim/config/site_vehicles.yaml"
TOUR_CONFIG = ROOT / "src/carwash_sim/config/workpoint_tour.yaml"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def put_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            json.dump(data, f, ensure_ascii=False, allow_nan=False, indent=2)
            f.write("\n")
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise
    os.replace(tmp, path)


def get_json(path):
    return json.loads(Path(path).read_text())


def checksums(site):
    cfg = site / "occupancy/map.yaml"
    pgm = cfg.parent / yaml.safe_load(cfg.read_text())["image"]
    return {
        "occupancy/map.yaml": digest(cfg.read_bytes()),
        "occupancy/map.pgm": digest(pgm.read_bytes()),
    }


def bound_bay(site, run, fixture, bay_id=None, *, bays_path=None):
    hashes = checksums(site)
    if fixture:
        geometry = get_json(run / "geometry/candidates.json")
        if geometry["map_id"] != site.name or geometry["map_sha256"] != {
            "yaml": hashes["occupancy/map.yaml"],
            "pgm": hashes["occupancy/map.pgm"],
        }:
            raise ValueError("Geometry candidates belong to a different map")
        rows = []
        for candidate in geometry["bays"]:
            row = {
                k: candidate[k] for k in ("corners_m", "center_m", "yaw_rad", "length_m", "width_m")
            }
            rows.append(dict(row, id="sim_" + candidate["id"], status="simulation_fixture"))
        if not rows:
            raise ValueError("No geometric candidate available for the explicit simulation fixture")
        path = run / "vehicle/test_bay.yaml"
        doc = dict(
            schema_version=1,
            scope="simulation_fixture",
            confirmation_status="simulation_fixture",
            frame_id="map",
            map_id=site.name,
            revision=1,
            map_checksums=hashes,
            bays=rows,
        )
        # Store deterministic JSON (a YAML subset); never open the human file for writing.
        if not path.exists() or yaml.safe_load(path.read_text()) != doc:
            put_json(path, doc)
        bays = {
            row["id"]: dict(
                id=row["id"],
                polygon=row["corners_m"],
                center=row["center_m"],
                yaw=row["yaw_rad"],
                length_m=row["length_m"],
                width_m=row["width_m"],
                frame_id="map",
                map_id=site.name,
            )
            for row in rows
        }
        source = "simulation_fixture"
    else:
        path = bays_path if bays_path is not None else run / "review/bays.yaml"
        doc = yaml.safe_load(path.read_text())
        bays = load_confirmed_bays(path, site / "occupancy/map.yaml")
        if doc["map_id"] != site.name:
            raise ValueError("Confirmed site identifier differs from map directory")
        source = "human_confirmed"
    if bay_id is None:
        if len(bays) != 1:
            raise ValueError("Select a bay explicitly with --bay-id")
        bay_id = next(iter(bays))
    bay = dict(bays[bay_id], id=bay_id)
    context = dict(
        map_id=site.name,
        frame_id="map",
        map_checksums=hashes,
        bay_id=bay_id,
        bay_revision=doc["revision"],
        bay_source=source,
        bay_sha256=digest(path.read_bytes()),
    )
    return bay, context, path


def make_observation(scans, site):
    if not scans:
        raise ValueError("At least one timestamped LaserScan is required")
    content = json.dumps(scans, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
    return dict(
        schema_version=1,
        frame_id="map",
        map_id=site.name,
        map_checksums=checksums(site),
        stamp_ns=scans[-1]["stamp_ns"],
        observation_id=digest(content),
        acquisition="stationary_target_registrations",
        scans=scans,
    )
