"""Park station search and swept-footprint clearance on immutable occupancy maps."""

import argparse
from itertools import permutations
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt, label
import yaml

from maps.site_geometry.grid import OccupancyMap
from washbot_mapping.vehicle_workpoints import _polygon_gaps, generate_workpoints, load_config

from .inputs import ROOT, TOUR_CONFIG, checksums, digest, put_json


POINT_IDS = ("S1", "S2", "S3", "S4", "E1", "E2")
PERIMETER = ("E2", "S1", "S2", "E1", "S4", "S3")
UNIT_RECTANGLE = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def rectangle(center, yaw, length, width):
    return UNIT_RECTANGLE * [length / 2, width / 2] @ rotation(yaw) + center


def tour_parameters():
    return yaml.safe_load(TOUR_CONFIG.read_text())


def left_nozzle(config):
    config["tool"].update(tour_parameters()["tool"])
    config["parameter_sources"][str(TOUR_CONFIG.relative_to(ROOT))] = digest(TOUR_CONFIG.read_bytes())
    return config


def best_order(points, costs, terminal=None):
    """Search the complete directed graph; prefer perimeter edges on equal cost."""
    neighbors = {
        frozenset((a, b)) for a, b in zip(PERIMETER, PERIMETER[1:] + PERIMETER[:1])
    }
    best = (math.inf, math.inf, ())
    for order in permutations(sorted(points)):
        legs = list(zip(order, order[1:]))
        length = costs.get(("@start", order[0]), math.inf)
        length += sum(costs.get(edge, math.inf) for edge in legs)
        if terminal is not None:
            length += costs.get((order[-1], terminal), math.inf)
        candidate = (round(length, 3), sum(frozenset(e) not in neighbors for e in legs), order)
        best = min(best, candidate)
    return list(best[2]) if math.isfinite(best[0]) else []


def grid_points(grid):
    y, x = np.indices(grid.data.shape)
    return grid.pixel_to_map(np.stack((x, y), axis=-1))


class SweptClearance:
    """Conservative clearance for arbitrary heading and between sampled path poses."""

    def __init__(self, grid, footprint, padding, polygons=()):
        self.grid = grid
        self.radius = float(np.linalg.norm(np.abs(footprint) + padding, axis=1).max())
        free = (grid.data == 0).astype(np.uint8)
        for polygon in polygons:
            # Enlarge the rasterized polygon by one cell to cover cell-edge aliasing.
            corner_uv = np.rint(grid.map_to_pixel(polygon)).astype(np.int32)
            filled = np.zeros_like(free)
            cv2.fillConvexPoly(filled, corner_uv, 1)
            free[cv2.dilate(filled, np.ones((3, 3), np.uint8)) != 0] = 0
        self.distance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * grid.resolution

    def at(self, xy):
        pixels = np.rint(self.grid.map_to_pixel(xy)).astype(int).reshape(-1, 2)
        x, y = pixels.T
        inside = (x >= 0) & (y >= 0) & (x < self.grid.width) & (y < self.grid.height)
        distances = np.zeros(len(pixels))
        distances[inside] = self.distance[y[inside], x[inside]]
        return distances - self.radius - math.sqrt(2) * self.grid.resolution

    def path_gap(self, xy):
        xy = np.asarray(xy, dtype=float)
        if len(xy) == 1:
            return float(self.at(xy)[0])
        spacing = self.grid.resolution / 2
        samples = np.concatenate([
            a + np.linspace(0, 1, max(2, math.ceil(math.dist(a, b) / spacing) + 1))[:, None] * (b-a)
            for a, b in zip(xy, xy[1:])
        ])
        return float(self.at(samples).min() - spacing / 2)

    def groups(self, xy, extra_clearance=0.0):
        components, _ = label(
            self.distance > self.radius + math.sqrt(2) * self.grid.resolution + extra_clearance
        )
        result = []
        for u, v in np.rint(self.grid.map_to_pixel(xy)).astype(int):
            result.append(int(components[v, u]) if 0 <= u < self.grid.width and 0 <= v < self.grid.height else 0)
        return result


def footprint_centers(grid, length, width, yaw, grid_relaxation=0.0):
    """Raster filter using the SAT of a rotated rectangle against map cells."""
    yaw -= grid.origin[2]
    half_cell = grid.resolution / 2
    lr, wr = length / 2 - grid_relaxation, width / 2 - grid_relaxation
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    limit_x = lr*c + wr*s + half_cell
    limit_y = lr*s + wr*c + half_cell
    u, v = math.ceil(limit_x / grid.resolution), math.ceil(limit_y / grid.resolution)
    y, x = np.indices((2*v + 1, 2*u + 1), dtype=float)
    x, y = (x-u)*grid.resolution, (v-y)*grid.resolution
    local = np.stack((x, y), axis=-1) @ rotation(-yaw)
    kernel = ((abs(x) <= limit_x) & (abs(y) <= limit_y)
              & (np.abs(local) <= [lr + half_cell*(c+s), wr + half_cell*(c+s)]).all(axis=-1))
    return cv2.erode(
        (grid.data == 0).astype(np.uint8), kernel.astype(np.uint8),
        borderType=cv2.BORDER_CONSTANT, borderValue=0,
    ).astype(bool)


def design(site, body, config, padding, step_deg=3):
    """Screen all map-cell centers, then compute exact local and swept evidence."""
    grid = OccupancyMap.load(site / "occupancy/map.yaml")
    length, width = body["length_m"], body["width_m"]
    footprint = np.asarray(config["footprint_m"])
    ranges = np.ptp(footprint, axis=0)
    binding = dict(
        frame_id="map", map_id=site.name, map_checksums=checksums(site),
        bay_id="sim_design", bay_source="simulation_fixture", bay_revision=1, bay_sha256="design",
        observation_id="design_geometry", stamp_ns=0,
    )
    source = dict(
        bay_id=binding["bay_id"], vehicle_id="design_vehicle", source="design_fixture",
        axle_geometry=dict(wheelbase_m=body["wheelbase_m"], track_m=body["track_m"], source="design_fixture"),
        length_m=length, width_m=width,
    )

    def packet(center, yaw):
        vehicle = dict(source, center_m=list(center), yaw_rad=yaw,
                       corners_m=rectangle(center, yaw, length, width).tolist())
        return generate_workpoints(vehicle, grid, binding, config)

    template = packet((0.0, 0.0), 0.0)["workpoints"]
    relative = np.array([[p["target_pose"][k] for k in ("x", "y")] for p in template])
    distance = distance_transform_edt(np.pad(grid.data == 0, 1))[1:-1, 1:-1] * grid.resolution
    examined = np.prod(grid.data.shape) * len(range(-90, 90, step_deg))
    contain_count = 0
    candidates = []
    for deg in range(-90, 90, step_deg):
        yaw = math.radians(deg)
        rows, cols = np.nonzero(footprint_centers(grid, length, width, yaw))
        centers = grid.pixel_to_map(np.column_stack((cols, rows)))
        contain_count += len(centers)
        if not len(centers):
            continue
        poses = centers[:, None, :] + relative @ rotation(yaw)
        # A half-cell of relaxation covers subpixel endpoint rounding. The
        # shortlist is subsequently checked against exact rotated footprints.
        uv = np.rint(grid.map_to_pixel(poses)).astype(int)
        u, v = uv.transpose(2, 0, 1)
        inside = (u >= 0) & (u < grid.width) & (v >= 0) & (v < grid.height)
        u, v = u.clip(0, grid.width-1), v.clip(0, grid.height-1)
        side = footprint_centers(grid, *ranges, yaw, grid.resolution / 2)
        end = footprint_centers(grid, *ranges, yaw + math.pi / 2, grid.resolution / 2)
        screens = np.stack([side if point["id"].startswith("S") else end for point in template])
        fits = (inside & screens[np.arange(len(template)), v, u]).sum(axis=1)
        gap = np.where(inside, distance[v, u], 0).min(axis=1)
        for i in np.lexsort((-gap, -fits))[:16]:
            candidates.append((centers[i], yaw))

    occupied = grid.data == 100
    cells = grid_points(grid)[occupied]
    half = UNIT_RECTANGLE * grid.resolution / 2 @ rotation(grid.origin[2])
    obstacles = cells[:, None, :] + half
    results = []
    for center, yaw in candidates:
        doc = packet(center, yaw)
        car = np.asarray(doc["vehicle"]["corners_m"])
        body_gap = float(_polygon_gaps(car, obstacles).min())
        if body_gap <= 1e-8 or grid.coverage(car)["free_ratio"] < 1 - 1e-8:
            continue
        safe = SweptClearance(grid, footprint, padding, [car])
        points = doc["workpoints"]
        xy = [[point["target_pose"][axis] for axis in ("x", "y")] for point in points]
        groups = safe.groups(xy)
        pivot = safe.at(xy)
        usable = [group for group, point in zip(groups, points) if group and point["status"] == "valid"]
        reachable = max((usable.count(group) for group in set(usable)), default=0)
        # Distance from each exterior feature along the normal until the first
        # nonfree cell. This measures the tight parking cross-sections.
        room = {}
        for point, pos in zip(points, xy):
            surface = np.asarray(point["body_surface_m"])
            direction = np.asarray(pos) - surface
            direction /= np.linalg.norm(direction)
            sweep = np.arange(grid.resolution / 4, 3.0, grid.resolution / 4)
            uv = np.rint(grid.map_to_pixel(surface + sweep[:, None]*direction)).astype(int)
            u, v = uv.T
            inside = (u >= 0) & (u < grid.width) & (v >= 0) & (v < grid.height)
            free = inside & (grid.data[v.clip(0, grid.height-1), u.clip(0, grid.width-1)] == 0)
            span = float(sweep[np.flatnonzero(~free)[0]]) if not np.all(free) else float(sweep[-1])
            room[point["id"]] = span
        local_count = doc["summary"]["valid_count"]
        same_group = reachable == len(POINT_IDS)
        tour_length = min(
            sum(math.dist(xy[i], xy[j]) for i, j in zip(order, order[1:]))
            for order in permutations(range(6))
        ) if same_group else None
        minimum = min(point["clearance_m"] for point in points)
        radius = safe.radius
        need = config["tool"]["working_distance_m"] + np.linalg.norm(config["tool"]["offset_base_m"])
        need += max(ranges) / 2 + padding
        rank = (
            local_count == 6, same_group, local_count, reachable,
            float(pivot.min()), minimum, -tour_length if tour_length is not None else -math.inf,
        )
        results.append((rank, dict(
            center_m=center.tolist(), yaw_rad=yaw, body_clearance_m=body_gap,
            locally_valid=local_count, swept_component_count=reachable,
            min_pivot_clearance_lower_m=float(pivot.min()),
            euclidean_tour_lower_m=tour_length,
            measured_room_m=room, required_at_pose_m=float(need),
            additional_room_at_pose_m={key: max(0, float(need) - value) for key, value in room.items()},
            required_with_pivot_m=float(need - max(ranges)/2 - padding + radius),
            workpoints=points, car_corners_m=car.tolist(),
        )))
    results.sort(key=lambda item: item[0], reverse=True)
    if not results:
        raise ValueError(f"No clear parking pose found for {length:.2f} × {width:.2f} m")
    return dict(
        vehicle_dimensions_m=body, angle_step_deg=step_deg, center_step_m=grid.resolution,
        tested_grid_pose_count=int(examined), raster_vehicle_fit_count=contain_count,
        exact_candidate_count=len(results), found_locally_valid_six=sum(x["locally_valid"] == 6 for _, x in results),
        found_connected_six=sum(x["swept_component_count"] == 6 for _, x in results),
        best=results[0][1], alternate_poses=[x for _, x in results[1:5]],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    config = left_nozzle(load_config(ROOT))
    vehicles = yaml.safe_load((ROOT / "src/carwash_sim/config/site_vehicles.yaml").read_text())
    params = tour_parameters()
    body = dict(vehicles["vehicle"], **vehicles["cases"][params["vehicle_case"]]["dimensions"])
    studies = []
    for size_factor in (1.0, 0.95, 0.90):
        changed = {key: value * size_factor for key, value in body.items()}
        result = design(args.site, changed, config, params["navigation"]["footprint_padding_m"])
        studies.append(dict(size_factor=size_factor, **result))
        if result["found_connected_six"]:
            break
    put_json(args.out, dict(map_sha256=checksums(args.site), studies=studies))
    for study in studies:
        best = study["best"]
        print(f"{study['size_factor']:.0%}: {best['locally_valid']}/6 valid, "
              f"{best['swept_component_count']}/6 in one swept component")


if __name__ == "__main__":
    main()
