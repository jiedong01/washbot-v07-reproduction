"""Fortress fixtures and readback for evaluation. Perception never imports this module."""

import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix

from maps.site_vehicle.inputs import SCENES


def table():
    return yaml.safe_load(SCENES.read_text())


def local_xy(center, yaw, xy):
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(xy) @ np.array([[c, s], [-s, c]]) + center).tolist()


def station_pose(bay, name, scenes=None):
    stations = (table() if scenes is None else scenes)["stations"]
    x, y, relative = stations[name]
    return [*local_xy(bay["center"], bay["yaw"], [x, y]), bay["yaw"] + relative]


def element(parent, tag, text=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if text is not None:
        child.text = str(text)
    return child


def pose_text(parts):
    return " ".join(format(float(v), ".13g") for v in parts)


def part(link, name, shape, values, at, color, solid=True):
    for tag in ("visual", "collision") if solid else ("visual",):
        obj = element(link, tag, name=name)
        element(obj, "pose", pose_text(at))
        geom = element(element(obj, "geometry"), shape)
        for key, val in values.items():
            element(geom, key, val)
        if tag == "visual":
            mat = element(obj, "material")
            for key in ("ambient", "diffuse"):
                element(mat, key, pose_text([*color, 1]))
            element(mat, "specular", "0.22 0.22 0.22 1")


def static_model(name, xy, yaw):
    sdf = ET.Element("sdf", version="1.8")
    model = element(sdf, "model", name=name)
    element(model, "static", "true")
    element(model, "pose", pose_text([*xy, 0, 0, 0, yaw]))
    return sdf, element(model, "link", name="body")


def fixtures(case, cfg, bay):
    spec = cfg["cases"][case]
    if spec.get("empty"):
        return {}
    xy = local_xy(
        bay["center"], bay["yaw"], [spec.get("longitudinal_m", 0), spec.get("lateral_m", 0)]
    )
    yaw = bay["yaw"] + math.radians(spec.get("yaw_deg", 0))
    d = {**cfg["vehicle"], **spec.get("dimensions", {})}
    length, width, height, wheelbase, track, tyre_radius, tyre_width = (
        d[k]
        for k in (
            "length_m",
            "width_m",
            "height_m",
            "wheelbase_m",
            "track_m",
            "tyre_radius_m",
            "tyre_width_m",
        )
    )
    if not (
        0 < wheelbase < length and 0 < track + tyre_width <= width and 2 * tyre_radius < height
    ):
        raise ValueError("Fixture axle or tyre dimensions exceed vehicle envelope")
    root, link = static_model("site_parked_vehicle", xy, yaw)
    base_z = 0.29
    shoulder = height * 0.57

    def box(name, dims, center, color, solid=True):
        part(link, name, "box", {"size": pose_text(dims)}, [*center, 0, 0, 0], color, solid)

    box(
        "hull",
        [length, width, shoulder - base_z],
        [0, 0, (base_z + shoulder) / 2],
        [0.13, 0.39, 0.52],
    )
    box(
        "cabin",
        [0.57 * length, 0.84 * width, height - shoulder],
        [-0.055 * length, 0, (height + shoulder) / 2],
        [0.12, 0.26, 0.32],
    )
    box(
        "roof",
        [0.57 * length, 0.84 * width, 0.035],
        [-0.055 * length, 0, height - 0.0175],
        [0.23, 0.49, 0.59],
        False,
    )
    for ex in (-1, 1):
        for side in (-1, 1):
            axle = "p" if ex > 0 else "m"
            flank = "p" if side > 0 else "m"
            part(
                link,
                "tyre_" + axle + flank,
                "cylinder",
                {"radius": tyre_radius, "length": tyre_width},
                [ex * wheelbase / 2, side * track / 2, tyre_radius, math.pi / 2, 0, 0],
                [0.045, 0.052, 0.06],
            )
            box(
                "lamp_" + axle + flank,
                [0.018, 0.22, 0.09],
                [ex * (length / 2 + 0.001), side * (width / 2 - 0.20), shoulder - 0.10],
                [0.90, 0.78, 0.44] if ex > 0 else [0.65, 0.15, 0.11],
                False,
            )
            box(
                "glass_" + axle + flank,
                [0.247 * length, 0.01, 0.55 * (height - shoulder)],
                [
                    -0.055 * length + ex * 0.138 * length,
                    side * 0.421 * width,
                    (height + shoulder) / 2,
                ],
                [0.12, 0.21, 0.26],
                False,
            )
    answer = {"site_parked_vehicle": root}
    if "obstruction" in spec:
        obstacle = spec["obstruction"]
        root, link = static_model(
            "site_obstruction", local_xy(bay["center"], bay["yaw"], obstacle["center"]), bay["yaw"]
        )
        dims = obstacle["size"]
        part(
            link,
            "barrier",
            "box",
            {"size": pose_text(dims)},
            [0, 0, dims[2] / 2, 0, 0, 0],
            [0.98, 0.37, 0.08],
        )
        answer["site_obstruction"] = root
    return answer


def change(op, name, path=None):
    exe = Path(get_package_prefix("carwash_sim")) / "lib/carwash_sim/site_vehicle_fixture"
    command = [str(exe), op, name]
    if path is not None:
        command.append(str(path.resolve()))
    out = subprocess.run(command, check=True, text=True, capture_output=True)
    if out.stdout.strip():
        import json

        return json.loads(out.stdout)


def install_case(case, cfg, bay, output):
    output.mkdir(parents=True, exist_ok=True)
    for name in ("site_obstruction", "site_parked_vehicle"):
        change("remove", name)
    models = {}
    for name, tree in fixtures(case, cfg, bay).items():
        path = output / (name + ".sdf")
        ET.indent(tree)
        ET.ElementTree(tree).write(path, encoding="utf-8", xml_declaration=True)
        models[name] = change("put", name, path)
    return models


def xyz(message):
    return [message.get(k, 0.0) for k in ("x", "y", "z")]


def truth_from_scene(models, bay_id):
    """Use dimensions and wheel visuals returned by /world/washbot_site/scene/info."""
    if not models:
        return {"vehicle": None, "obstacles": []}
    model = models["site_parked_vehicle"]
    xy = xyz(model["pose"]["position"])[:2]
    q = model["pose"]["orientation"]
    yaw = math.atan2(
        2 * (q.get("w", 1) * q.get("z", 0) + q.get("x", 0) * q.get("y", 0)),
        1 - 2 * (q.get("y", 0) ** 2 + q.get("z", 0) ** 2),
    )
    visuals = {v["name"].split("::")[-1]: v for v in model["link"][0]["visual"]}
    length, width, _ = xyz(visuals["hull"]["geometry"]["box"]["size"])
    wheels = [xyz(v["pose"]["position"])[:2] for k, v in visuals.items() if k.startswith("tyre_")]
    wheels = np.array(wheels)
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [length / 2, width / 2]
    vehicle = dict(
        vehicle_id="vehicle_01",
        bay_id=bay_id,
        center_m=xy,
        yaw_rad=yaw,
        length_m=length,
        width_m=width,
        corners_m=local_xy(xy, yaw, corners),
        source="gazebo_truth",
        axle_geometry=dict(
            wheelbase_m=float(np.ptp(wheels[:, 0])),
            track_m=float(np.ptp(wheels[:, 1])),
            source="gazebo_truth",
        ),
        wheel_centers_m=local_xy(xy, yaw, wheels),
    )
    obstacles = []
    if "site_obstruction" in models:
        m = models["site_obstruction"]
        pos = xyz(m["pose"]["position"])[:2]
        dims = xyz(m["link"][0]["visual"][0]["geometry"]["box"]["size"])
        quat = m["pose"]["orientation"]
        ang = 2 * math.atan2(quat.get("z", 0), quat.get("w", 1))
        obstacles.append(
            dict(
                id=m["name"],
                corners_m=local_xy(
                    pos,
                    ang,
                    np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * np.array(dims[:2]) / 2,
                ),
            )
        )
    return dict(vehicle=vehicle, obstacles=obstacles)
