"""Assemble a dedicated run with a reviewed parking design or synthetic bay."""

import fcntl
import math
from shutil import copyfile
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml

from maps.site_geometry.grid import OccupancyMap
from maps.site_vehicle.inputs import ROOT, bound_bay, checksums, get_json, put_json
from maps.site_vehicle.tour_layout import SweptClearance, grid_points, rectangle, rotation, tour_parameters
from parked_vehicle import table
from washbot_mapping.vehicle_workpoints import load_workpoints
from world import generate, shape, sub


def synthetic_site(reference, folder):
    site = folder / "synthetic_wash_bay"
    occupancy = site / "occupancy"
    occupancy.mkdir(parents=True)
    for name in ("calibration/washbot_navigation.urdf", "parameters/ekf_localization_p6.yaml"):
        target = site / name
        target.parent.mkdir(exist_ok=True)
        copyfile(reference / name, target)
    image = np.full((200, 240), 128, dtype=np.uint8)
    image[4:-4, 4:-4] = 0
    image[8:-8, 8:-8] = 254
    # Off-center wall returns fix the orientation of the otherwise symmetric room.
    image[8:23, 22:39] = 0
    image[155:181, 232:236] = 0
    cv2.imwrite(str(occupancy / "map.pgm"), image)
    (occupancy / "map.yaml").write_text(yaml.safe_dump(dict(
        image="map.pgm", mode="trinary", resolution=0.05, origin=[-6.0, -5.0, 0.0],
        negate=0, occupied_thresh=0.65, free_thresh=0.196,
    )))
    (site / "SHA256SUMS").write_text("".join(
        f"{value}  {name}\n" for name, value in checksums(site).items()
    ))
    return site


def visibility_stations(grid, center, yaw, body, footprint, padding):
    """Pick distinct free viewing sectors on the scanned map without target truth."""
    corners = rectangle(center, yaw, body["length_m"], body["width_m"])
    model = SweptClearance(grid, footprint, padding, [corners])
    points = grid_points(grid)
    candidates = points[model.at(points).reshape(grid.data.shape) > 0.02]
    local = (candidates - center) @ rotation(-yaw)
    ranges = np.linalg.norm(local, axis=1)
    angles = np.arctan2(local[:, 1], local[:, 0])
    result = {}
    for sector in (-135, -45, 45, 135):
        angle = math.radians(sector)
        delta = np.abs(np.arctan2(np.sin(angles-angle), np.cos(angles-angle)))
        score = delta + 0.3 * np.abs(ranges-3.3)
        for i in np.argsort(score):
            if delta[i] > math.pi/4:
                continue
            origin = candidates[i]
            # Map walls before the car's first visible edge block a view.
            toward = np.linspace(origin, center, 100, endpoint=False)
            uv = np.rint(grid.map_to_pixel(toward)).astype(int)
            if not np.all(grid.data[uv[:, 1], uv[:, 0]] == 0):
                continue
            z = math.atan2(-local[i, 1], -local[i, 0])
            result[f"view_{sector:+d}"] = [float(local[i, 0]), float(local[i, 1]), z]
            break
    if not result:
        raise RuntimeError("The parking search found no clear viewing station")
    return result


def prepare(reference_site, baseline_run, run, scenario, config):
    params = tour_parameters()
    original = table()
    vehicle = dict(original["vehicle"], **original["cases"][params["vehicle_case"]]["dimensions"])
    if scenario == "standard":
        site = synthetic_site(reference_site, run)
        cfg = params["standard"]
        center, yaw = [0.0, 0.0], 0.0
        length, width = cfg["bay_size_m"]
        start, stations = cfg["start_m_rad"], cfg["stations"]
    else:
        site = reference_site
        layout = get_json(baseline_run / "workpoint-tour/layout.json")
        hashes = checksums(site)
        if layout["map_sha256"] != hashes:
            raise ValueError("Parking search results belong to a different map")
        best = layout["studies"][0]["best"]
        center, yaw = best["center_m"], best["yaw_rad"]
        # Association box bounds the parked vehicle plus the registration allowance.
        length, width = vehicle["length_m"] + 0.20, vehicle["width_m"] + 0.20
        grid = OccupancyMap.load(site / "occupancy/map.yaml")
        stations = visibility_stations(
            grid, center, yaw, vehicle, np.asarray(config["footprint_m"]),
            params["navigation"]["footprint_padding_m"],
        )
        first = next(iter(stations.values()))
        start = [*(np.asarray(first[:2]) @ rotation(yaw) + center).tolist(), first[2] + yaw]
        original_bays = get_json(baseline_run / "geometry/candidates.json")["bays"]
        put_json(run / "original-bays.json", [bay["corners_m"] for bay in original_bays])
    hashes = checksums(site)
    corners = rectangle(center, yaw, length, width).tolist()
    put_json(run / "geometry/candidates.json", dict(
        map_id=site.name, frame_id="map",
        map_sha256={key: hashes[f"occupancy/map.{key}"] for key in ("pgm", "yaml")},
        bays=[dict(id="tour_bay", center_m=center, yaw_rad=yaw, length_m=length,
                   width_m=width, corners_m=corners,
                   evidence=["合成标准工位" if scenario == "standard" else "原图自由格停车搜索"],
                   uncertainties=["独立仿真工位，等待实际导航验收"])],
    ))
    scenes = dict(
        map_id=site.name, vehicle=vehicle, demo_home_map=start, stations=stations,
        cases={"V18": dict(label=f"六点巡航 · {scenario}", demo_home_map=start)},
    )
    put_json(run / "scenes.json", scenes)
    build_world(site, run, corners if scenario == "standard" else None)
    return site


def prepare_confirmed(site, baseline_run, run, case):
    """Copy the matching confirmed boundary and planned targets from the editor."""
    review = baseline_run / "review"
    with (review / "bays.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_SH)
        bay, _, bays_path = bound_bay(site, baseline_run, False)
        source = review / "planned-workpoints" / case / f"{bay['id']}.json"
        packet = load_workpoints(source, site / "occupancy/map.yaml", bays_path, allow_manual_layout=True)
        if packet.get("layout", {}).get("case") != case:
            raise ValueError(f"Saved layout does not belong to {case}")
        target = run / "review" / source.relative_to(review)
        target.parent.mkdir(parents=True)
        copyfile(bays_path, run / "review/bays.yaml")
        copyfile(source, target)
    geometry = run / "geometry/candidates.json"
    geometry.parent.mkdir()
    copyfile(baseline_run / "geometry/candidates.json", geometry)
    build_world(site, run, bay["polygon"], marking_color=".56 .19 .76 1",
                chassis_xy_m=tour_parameters()["confirmed"]["chassis_length_width_m"])
    return target


def build_world(site, run, bay_corners, *, marking_color=".93 .84 .21 1", chassis_xy_m=None):
    generate(site, run / "sim", ROOT / "src/washbot_description/urdf/washbot.urdf.xacro",
             chassis_xy_m=chassis_xy_m)
    world = run / "sim/site.sdf"
    sdf = ET.parse(world)
    robot = sdf.find(".//model[@name='washbot']")
    for link in robot.findall("link"):
        for collision in link.findall("collision"):
            name = collision.get("name")
            if name == "body_collision":
                continue
            sensor = sub(link, "sensor", name="contact_" + name, type="contact")
            sub(sensor, "topic", "/sim/contacts")
            contact = sub(sensor, "contact")
            sub(contact, "collision", name)
            sub(contact, "topic", "/sim/contacts")
    if bay_corners is not None:
        model = sub(sdf.find("world"), "model", name="test_bay_markings")
        sub(model, "static", "true")
        paint = sub(model, "link", name="paint")
        corners = np.asarray(bay_corners)
        for i, (a, b) in enumerate(zip(corners, np.roll(corners, -1, axis=0))):
            x, y = (a + b) / 2
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            shape(paint, "visual", f"line_{i}", "box",
                  {"size": f"{math.dist(a, b)} 0.055 0.004"}, [x, y, 0.008, 0, 0, yaw], marking_color)
    sdf.write(world, encoding="utf-8", xml_declaration=True)
