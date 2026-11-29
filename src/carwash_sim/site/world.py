"""Build and verify the physical cross-section directly from the archived raster."""

import argparse
import csv
import gzip
from hashlib import sha256
import json
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SITE = ROOT / "maps/real_world/20261124_site_v1"


def read_vertices(path):
    with gzip.open(path, "rb") as f:
        fields = []
        vertex_section = False
        count = 0
        for raw in f:
            line = raw.decode("ascii").strip().split()
            if line[:1] == ["element"]:
                vertex_section = line[1] == "vertex"
                if vertex_section:
                    count = int(line[2])
            if vertex_section and line[:1] == ["property"]:
                fields.append((line[2], {"float": "<f4", "uchar": "u1"}[line[1]]))
            if line == ["end_header"]:
                break
        dtype = np.dtype(fields)
        return np.frombuffer(f.read(count * dtype.itemsize), dtype=dtype)


def rectangles(mask):
    """Merge identical horizontal intervals across rows. Use the shorter of both sweeps."""

    def sweep(image):
        result, active = [], {}
        for row, line in enumerate(np.vstack([image, np.zeros(image.shape[1], bool)])):
            edges = np.flatnonzero(np.diff(np.r_[False, line, False]))
            runs = set(zip(edges[::2], edges[1::2]))
            for interval in active.keys() - runs:
                result.append((interval[0], active.pop(interval), interval[1], row))
            for interval in runs - active.keys():
                active[interval] = row
        return sorted(result)

    horizontal = sweep(mask)
    vertical = [(b, a, d, c) for a, b, c, d in sweep(mask.T)]
    return min((horizontal, vertical), key=len)


def fmt(values):
    return " ".join(f"{v:.10g}" for v in values)


def sub(parent, tag, value=None, **attributes):
    e = ET.SubElement(parent, tag, attributes)
    if value is not None:
        e.text = str(value)
    return e


def shape(link, tag, name, kind, dimensions, pose, color=None):
    obj = sub(link, tag, name=name + "_" + tag)
    sub(obj, "pose", fmt(pose))
    geom = sub(sub(obj, "geometry"), kind)
    for k, v in dimensions.items():
        sub(geom, k, v)
    if color:
        material = sub(obj, "material")
        sub(material, "ambient", color)
        sub(material, "diffuse", color)
    return obj


def plugin(parent, name, library, params=None):
    e = sub(
        parent,
        "plugin",
        name="ignition::gazebo::systems::" + name,
        filename="ignition-gazebo-" + library + "-system",
    )
    for k, v in (params or {}).items():
        sub(e, k, v)
    return e


def add_robot(world, navigation_urdf, mechanical, chassis_xy_m=None):
    # Read the physical reference from Xacro and use the same sensor TF as ROS.
    reference = ET.fromstring(subprocess.check_output(["xacro", str(mechanical)]))
    robot = ET.parse(navigation_urdf)
    ref_drive = reference.find(".//plugin[left_joint]")
    radius, track = (float(ref_drive.findtext(s)) for s in ("wheel_radius", "wheel_separation"))
    wheel = reference.find("link[@name='left_drive_wheel_link']")
    width = float(wheel.find("collision/geometry/cylinder").get("length"))
    wheel_mass = float(wheel.find("inertial/mass").get("value"))
    chassis = reference.find("link[@name='base_link']")
    size = [float(x) for x in chassis.find("collision/geometry/box").get("size").split()]
    mass = float(chassis.find("inertial/mass").get("value"))
    scale_x = scale_y = 1.0
    if chassis_xy_m is not None:
        length, breadth = chassis_xy_m
        if not all(math.isfinite(dim) and dim > 0 for dim in (length, breadth)):
            raise ValueError("The simulation chassis requires positive finite dimensions")
        scale_x, scale_y = length / size[0], breadth / size[1]
        size[:2] = length, breadth
        radius = min(radius, length / 2)
        track *= scale_y
        width *= scale_y
        mass *= scale_x * scale_y
        wheel_mass *= scale_y
    z_body = size[2] / 2 + 0.035
    model = sub(world, "model", name="washbot")
    sub(model, "pose", "0 0 0.002 0 0 0")
    body = sub(model, "link", name="chassis")
    sub(body, "pose", fmt([0, 0, z_body, 0, 0, 0]))

    def inertia(link, m, moments):
        e = sub(link, "inertial")
        sub(e, "mass", m)
        mat = sub(e, "inertia")
        for k, v in zip(("ixx", "iyy", "izz"), moments):
            sub(mat, k, v)

    inertia(
        body,
        mass,
        [mass * (size[(i + 1) % 3] ** 2 + size[(i + 2) % 3] ** 2) / 12 for i in range(3)],
    )
    origin = [0.0] * 6
    for tag in ("collision", "visual"):
        shape(
            body,
            tag,
            "body",
            "box",
            {"size": fmt(size)},
            origin,
            "0.04 0.40 0.47 1" if tag == "visual" else None,
        )
    shape(
        body,
        "visual",
        "front",
        "box",
        {"size": fmt([0.048 * scale_x, 0.22 * scale_y, 0.008])},
        [size[0] / 2 - 0.038 * scale_x, 0, size[2] / 2 + 0.004, 0, 0, 0],
        "1.0 0.63 0.09 1",
    )
    for side, sign in [("left", 1), ("right", -1)]:
        link = sub(model, "link", name=side + "_wheel")
        sub(link, "pose", fmt([0, sign * track / 2, radius, 0, 0, 0]))
        radial = wheel_mass * (3 * radius**2 + width**2) / 12
        inertia(link, wheel_mass, [radial, wheel_mass * radius**2 / 2, radial])
        for tag in ("collision", "visual"):
            shape(
                link,
                tag,
                "wheel",
                "cylinder",
                {"radius": radius, "length": width},
                [0, 0, 0, math.pi / 2, 0, 0],
                "0.09 0.10 0.12 1" if tag == "visual" else None,
            )
        joint = sub(model, "joint", name=side + "_drive", type="revolute")
        sub(joint, "parent", "chassis")
        sub(joint, "child", side + "_wheel")
        sub(sub(joint, "axis"), "xyz", "0 1 0")
    # Symmetric low-friction ball casters keep the laser plane level.
    for i, sign in enumerate([-1, 1]):
        for tag in ("collision", "visual"):
            part = shape(
                body,
                tag,
                "caster" + str(i),
                "sphere",
                {"radius": 0.025},
                [sign * min(0.15 * scale_x, size[0] / 2 - 0.025), 0, 0.025 - z_body, 0, 0, 0],
                "0.5 0.53 0.55 1" if tag == "visual" else None,
            )
            if tag == "collision":
                friction = sub(sub(sub(part, "surface"), "friction"), "ode")
                sub(friction, "mu", 0.004)
                sub(friction, "mu2", 0.004)

    def offset(joint, attr):
        return np.fromstring(robot.find(f"joint[@name='{joint}']/origin").get(attr), sep=" ")

    base = offset("base_footprint_to_base_link", "xyz")
    laser = base + offset("base_link_to_rplidar_link", "xyz")
    laser_local = [*laser[:2], laser[2] - z_body, *offset("base_link_to_rplidar_link", "rpy")]
    shape(
        body,
        "visual",
        "lidar_mount",
        "cylinder",
        {"radius": 0.026, "length": 0.09},
        [*laser_local[:2], laser_local[2] - 0.057, 0, 0, 0],
        "0.18 0.21 0.23 1",
    )
    # Keep the emitter above its visual housing to avoid self returns.
    shape(
        body,
        "visual",
        "lidar",
        "cylinder",
        {"radius": 0.039, "length": 0.035},
        [*laser_local[:2], laser_local[2] - 0.021, 0, 0, 0],
        "0.99 0.57 0.11 1",
    )
    sensor = sub(body, "sensor", name="laser", type="gpu_lidar")
    sub(sensor, "pose", fmt(laser_local))
    sub(sensor, "topic", "/scan")
    sub(sensor, "gz_frame_id", "rplidar_link")
    sub(sensor, "update_rate", 10)
    ray = sub(sensor, "lidar")
    scan = sub(sub(ray, "scan"), "horizontal")
    for k, v in [
        ("samples", 360),
        ("resolution", 1),
        ("min_angle", -math.pi),
        ("max_angle", math.pi),
    ]:
        sub(scan, k, v)
    limits = sub(ray, "range")
    for k, v in [("min", 0.06), ("max", 12), ("resolution", 0.01)]:
        sub(limits, k, v)
    imu = sub(body, "sensor", name="imu", type="imu")
    sub(imu, "pose", fmt([*base[:2], base[2] - z_body, 0, 0, 0]))
    sub(imu, "topic", "/sim/imu")
    sub(imu, "gz_frame_id", "imu_link")
    sub(imu, "update_rate", 50)
    sensor = sub(body, "sensor", name="body_contact", type="contact")
    sub(sensor, "topic", "/sim/contacts")
    c = sub(sensor, "contact")
    sub(c, "collision", "body_collision")
    sub(c, "topic", "/sim/contacts")
    plugin(
        model,
        "DiffDrive",
        "diff-drive",
        dict(
            left_joint="left_drive",
            right_joint="right_drive",
            wheel_separation=track,
            wheel_radius=radius,
            odom_publish_frequency=40,
            topic="/cmd_vel",
            odom_topic="/sim/wheel_odom",
            tf_topic="/sim/unbridged_wheel_tf",
            frame_id="odom",
            child_frame_id="base_footprint",
        ),
    )
    plugin(model, "JointStatePublisher", "joint-state-publisher", {"topic": "/sim/joints"})
    plugin(
        model,
        "OdometryPublisher",
        "odometry-publisher",
        dict(
            odom_topic="/sim/truth",
            odom_frame="map",
            robot_base_frame="truth_base",
            odom_publish_frequency=20,
        ),
    )
    return dict(
        chassis_m=size,
        body_mass_kg=mass,
        drive_wheel_radius_m=radius,
        track_m=track,
        wheel_width_m=width,
        laser_world_at_spawn_m=laser.tolist(),
        laser_yaw_rad=laser_local[-1],
        approximate_caster_radius_m=0.025,
        ground_clearance_m=0.035,
    )


def write_floor_surface(path, rects, xy):
    # Only the known-free cells receive a colored surface. The plane below is
    # physical support throughout; the original unknown cells remain unknown.
    with path.open("w") as f:
        for index, (left, top, right, bottom) in enumerate(rects):
            for u, v in [(left, bottom), (right, bottom), (right, top), (left, top)]:
                x, y = xy(u, v)
                f.write(f"v {x:.8f} {y:.8f} 0.002\n")
            a = 4 * index + 1
            f.write(f"f {a} {a + 1} {a + 2}\nf {a} {a + 2} {a + 3}\n")


def generate(site, out, mechanical, *, chassis_xy_m=None):
    out.mkdir(parents=True, exist_ok=True)
    metadata = yaml.safe_load((site / "occupancy/map.yaml").read_text())
    res = metadata["resolution"]
    ox, oy, yaw = metadata["origin"]
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    image = cv2.imread(str(site / "occupancy" / metadata["image"]), cv2.IMREAD_GRAYSCALE)
    h, w = image.shape
    known_free, occupied = image == 254, image == 0
    if set(np.unique(image)) != {0, 128, 254} or metadata["negate"] != 0:
        raise ValueError("Expected the archived 0/128/254 trinary occupancy image")

    def xy(u, v):
        return rot @ (np.array([u, h - v]) * res) + [ox, oy]

    def pixel(p):
        local = (np.asarray(p) - [ox, oy]) @ rot
        return np.column_stack([local[:, 0] / res, h - local[:, 1] / res])

    grid_y, grid_x = np.indices((h, w))
    centers = np.stack(((grid_x + 0.5) * res, (h - grid_y - 0.5) * res), axis=-1) @ rot.T + [ox, oy]
    cloud_stats = {}
    scale = 4
    layers = out / "layers"
    layers.mkdir(exist_ok=True)
    for name, source in [("laser", "laser_registered.ply.gz"), ("rgbd", "rtab_cloud.ply.gz")]:
        source = site / "pointcloud" / source
        layer = np.zeros((h * scale, w * scale, 4), np.uint8)
        points = read_vertices(source) if source.is_file() else None
        if points is None or len(points) == 0:
            cloud_stats[name] = dict(status="missing" if points is None else "empty", points=0)
            cv2.imwrite(str(layers / (name + ".png")), layer)
            continue
        coords = np.stack([points[c] for c in "xyz"], axis=-1)
        uv = pixel(coords[:, :2])
        ij = np.floor(uv).astype(int)
        valid = (ij[:, 0] >= 0) & (ij[:, 0] < w) & (ij[:, 1] >= 0) & (ij[:, 1] < h)
        hit = np.zeros(len(points), bool)
        hit[valid] = occupied[ij[valid, 1], ij[valid, 0]]
        p = np.floor(uv[valid] * scale).astype(int)
        color = (
            np.column_stack([points[c][valid] for c in ("blue", "green", "red")])
            if name == "rgbd"
            else [50, 150, 240]
        )
        layer[p[:, 1], p[:, 0], :3] = color
        layer[p[:, 1], p[:, 0], 3] = 255
        cv2.imwrite(str(layers / (name + ".png")), layer)
        cloud_stats[name] = dict(
            status="observed",
            points=len(points),
            within_image=int(valid.sum()),
            points_over_occupied=int(hit.sum()),
            xyz_min_m=coords.min(axis=0).tolist(),
            xyz_max_m=coords.max(axis=0).tolist(),
            occupied_z_p05_p50_p95_m=np.percentile(coords[hit, 2], [5, 50, 95]).tolist()
            if hit.any()
            else [],
        )
    for name, mask, rgb in [
        ("free", known_free, [179, 229, 205]),
        ("occupied", occupied, [185, 64, 53]),
        ("unknown", ~(occupied | known_free), [106, 116, 135]),
    ]:
        layer = np.zeros((h, w, 4), np.uint8)
        layer[mask] = [*rgb[::-1], 255]
        cv2.imwrite(str(layers / (name + ".png")), layer)
    cv2.imwrite(str(layers / "occupancy.png"), image)

    sdf = ET.Element("sdf", version="1.8")
    world = sub(sdf, "world", name="washbot_site")
    physics = sub(world, "physics", name="site_physics", type="ignored")
    sub(physics, "max_step_size", 0.004)
    sub(physics, "real_time_factor", 1)
    for name, lib in [
        ("Physics", "physics"),
        ("UserCommands", "user-commands"),
        ("SceneBroadcaster", "scene-broadcaster"),
        ("Imu", "imu"),
        ("Contact", "contact"),
        ("Sensors", "sensors"),
    ]:
        plugin(world, name, lib, {"render_engine": "ogre2"} if name == "Sensors" else {})
    scene = sub(world, "scene")
    sub(scene, "ambient", ".65 .65 .68 1")
    sub(scene, "background", ".24 .30 .36 1")
    sub(scene, "grid", "false")
    sun = sub(world, "light", name="sun", type="directional")
    sub(sun, "pose", "0 0 8 0 0 0")
    sub(sun, "direction", "-.35 .2 -1")
    sub(sun, "diffuse", ".78 .78 .78 1")
    sub(sun, "cast_shadows", "true")

    def static(name):
        m = sub(world, "model", name=name)
        sub(m, "static", "true")
        return sub(m, "link", name="surface")

    floor = static("sim_support_floor")
    for tag in ("collision", "visual"):
        shape(
            floor,
            tag,
            "floor",
            "plane",
            {"normal": "0 0 1", "size": "200 200"},
            [0] * 6,
            ".25 .30 .33 1" if tag == "visual" else None,
        )
    free_obj = out / "known_free.obj"
    write_floor_surface(free_obj, rectangles(known_free), xy)
    shape(
        floor,
        "visual",
        "observed_free",
        "mesh",
        {"uri": free_obj.resolve().as_uri()},
        [0] * 6,
        ".64 .72 .72 1",
    )
    walls = static("archived_occupied")
    rects = rectangles(occupied)
    wall_height = 0.75  # Extrusion proxy above the archived .411 m lidar beam.
    for i, (u, v, r, b) in enumerate(rects):
        x, y = xy((u + r) / 2, (v + b) / 2)
        for tag in ["collision", "visual"]:
            shape(
                walls,
                tag,
                f"block_{i}",
                "box",
                {"size": fmt([(r - u) * res, (b - v) * res, wall_height])},
                [x, y, wall_height / 2, 0, 0, yaw],
                ".20 .38 .47 1" if tag == "visual" else None,
            )
    navigation_urdf = site / "calibration/washbot_navigation.urdf"
    if chassis_xy_m is not None:
        description = ET.parse(navigation_urdf)
        lidar = description.find(".//joint[@name='base_link_to_rplidar_link']/origin")
        height = lidar.get("xyz").split()[2]
        lidar.set("xyz", "0 0 " + height)
        navigation_urdf = out / "navigation_robot.urdf"
        description.write(navigation_urdf, encoding="utf-8", xml_declaration=True)
    robot = add_robot(world, navigation_urdf, mechanical, chassis_xy_m)
    world_path = out / "site.sdf"
    ET.indent(sdf)
    ET.ElementTree(sdf).write(world_path, encoding="utf-8", xml_declaration=True)
    # Read the saved SDF and sample the actual boxes at the captured laser height.
    reconstructed = np.zeros_like(occupied)
    for coll in ET.parse(world_path).findall(".//model[@name='archived_occupied']/link/collision"):
        x, y, z, _, _, angle = np.fromstring(coll.findtext("pose"), sep=" ")
        sx, sy, sz = np.fromstring(coll.findtext("geometry/box/size"), sep=" ")
        if abs(robot["laser_world_at_spawn_m"][2] - z) <= sz / 2:
            dx, dy = centers[:, :, 0] - x, centers[:, :, 1] - y
            u = dx * math.cos(angle) + dy * math.sin(angle)
            v = -dx * math.sin(angle) + dy * math.cos(angle)
            reconstructed |= (abs(u) < sx / 2) & (abs(v) < sy / 2)
    mismatches = int(np.count_nonzero(reconstructed != occupied))
    panels = []
    for label, im in [
        ("Archived PGM", cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)),
        (
            "SDF at laser Z",
            np.where(reconstructed[:, :, None], [70, 65, 25], [238, 239, 239]).astype("uint8"),
        ),
        (
            "Projection residual",
            np.where((reconstructed != occupied)[:, :, None], [0, 40, 220], [237, 237, 237]).astype(
                "uint8"
            ),
        ),
    ]:
        panel = cv2.copyMakeBorder(
            cv2.resize(im, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST),
            38,
            0,
            0,
            0,
            cv2.BORDER_CONSTANT,
            value=(255, 255, 255),
        )
        cv2.putText(
            panel, label, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (45, 50, 55), 1, cv2.LINE_AA
        )
        panels.append(panel)
    cv2.imwrite(str(out / "collision_comparison.png"), np.concatenate(panels, axis=1))
    rows = []
    trajectory_path = site / "graph/trajectory.csv"
    if trajectory_path.is_file():
        with trajectory_path.open() as f:
            rows = [r for r in csv.DictReader(f) if r["source"] == "Admin.opt_poses"]
    trajectory = [[float(r["x"]), float(r["y"])] for r in rows]
    d = distance_transform_edt(known_free) * res
    ij = np.floor(pixel([[0, 0]])).astype(int)[0]
    valid_start = 0 <= ij[0] < w and 0 <= ij[1] < h
    report = dict(
        map_id=site.name,
        frame_id="map",
        map_sha256=dict(
            pgm=sha256((site / "occupancy" / metadata["image"]).read_bytes()).hexdigest(),
            yaml=sha256((site / "occupancy/map.yaml").read_bytes()).hexdigest(),
        ),
        width=w,
        height=h,
        resolution=res,
        origin=metadata["origin"],
        free_cells=int(known_free.sum()),
        occupied_cells=int(occupied.sum()),
        unknown_cells=int((image == 128).sum()),
        collision_boxes=len(rects),
        laser_slice_mismatch_cells=mismatches,
        occupied_projection_cells=int(reconstructed.sum()),
        free_intrusion_cells=int((reconstructed & known_free).sum()),
        unknown_intrusion_cells=int((reconstructed & (image == 128)).sum()),
        extrusion_height_m=wall_height,
        clouds=cloud_stats,
        robot=robot,
        trajectory_xy_m=trajectory,
        trajectory_length_m=float(np.linalg.norm(np.diff(trajectory, axis=0), axis=1).sum())
        if trajectory
        else None,
        start_xy_m=[0, 0],
        start_clearance_to_nonfree_m=float(d[ij[1], ij[0]]) if valid_start else 0.0,
    )
    # All three panels share identical image edges, origin, scale and trajectory.
    base = cv2.resize(
        cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST
    )
    cards = []
    for key, title in [
        (None, "Occupancy + optimized trajectory"),
        ("laser", "Registered lidar returns"),
        ("rgbd", "RGB-D export in map XY"),
    ]:
        card = base.copy()
        if key:
            color = cv2.imread(str(layers / (key + ".png")), cv2.IMREAD_UNCHANGED)
            color = cv2.resize(color, (w * 3, h * 3), interpolation=cv2.INTER_AREA)
            active = color[:, :, 3] > 0
            card[active] = color[:, :, :3][active]
        if trajectory:
            track = np.rint(pixel(trajectory) * 3).astype(np.int32)
            cv2.polylines(card, [track], False, (73, 111, 0), 2, cv2.LINE_AA)
        if key and cloud_stats[key]["status"] != "observed":
            title += " (no observations)"
        anchor = tuple(np.rint(pixel([[0, 0]])[0] * 3).astype(int))
        cv2.drawMarker(card, anchor, (111, 40, 173), cv2.MARKER_CROSS, 14, 2)
        cv2.line(card, (15, h * 3 - 20), (15 + round(3 / res), h * 3 - 20), (30, 32, 34), 3)
        cv2.putText(
            card,
            "1 m",
            (16, h * 3 - 27),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (30, 32, 34),
            1,
            cv2.LINE_AA,
        )
        card = cv2.copyMakeBorder(card, 44, 0, 0, 0, cv2.BORDER_CONSTANT, value=(250, 250, 250))
        cv2.putText(
            card, title, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (42, 55, 55), 1, cv2.LINE_AA
        )
        cards.append(card)
    cv2.imwrite(str(out / "map_analysis.png"), np.concatenate(cards, axis=1))
    (out / "analysis.json").write_text(json.dumps(report, indent=2) + "\n")
    if mismatches or report["start_clearance_to_nonfree_m"] < math.hypot(0.2, 0.2):
        raise ValueError("Reconstructed section or spawn clearance failed verification")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, default=SITE)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--mechanical", type=Path, default=ROOT / "src/washbot_description/urdf/washbot.urdf.xacro"
    )
    a = parser.parse_args()
    result = generate(a.site, a.out, a.mechanical)
    print(
        f"{result['collision_boxes']} collision boxes, {result['laser_slice_mismatch_cells']} differing grid cells"
    )
