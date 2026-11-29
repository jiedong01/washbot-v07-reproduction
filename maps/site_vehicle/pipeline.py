"""Sensor-only vehicle estimation and local workpoint validity. No simulation state inputs."""

import argparse
from pathlib import Path
from time import perf_counter

import yaml
from maps.site_geometry.grid import OccupancyMap
from src.washbot_mapping.washbot_mapping.vehicle_lidar import fit_vehicle, independent_obstacles
from src.washbot_mapping.washbot_mapping.vehicle_workpoints import (
    generate_workpoints, load_config, save_workpoints,
)
from .inputs import ROOT, bound_bay, get_json, make_observation


class VehiclePipeline:
    def __init__(self, site, run, test_bay=False, bay_id=None, *, bay_binding=None):
        self.site = site
        self.grid = OccupancyMap.load(site / "occupancy/map.yaml")
        self.bay, self.context, self.bays_path = (
            bound_bay(site, run, test_bay, bay_id) if bay_binding is None else bay_binding
        )
        self.prior = yaml.safe_load(
            (ROOT / "src/carwash_sim/config/vehicle_lidar.yaml").read_text()
        )
        self.config = load_config(ROOT)

    def process(self, obs):
        if (
            obs["frame_id"] != "map"
            or obs["map_id"] != self.site.name
            or obs["map_checksums"] != self.context["map_checksums"]
        ):
            raise ValueError("Observation map identity or checksum mismatch")
        verified = make_observation(obs["scans"], self.site)
        if (
            verified["stamp_ns"] != obs["stamp_ns"]
            or verified["observation_id"] != obs["observation_id"]
        ):
            raise ValueError("LaserScan registration digest mismatch")
        context = {
            **self.context,
            "stamp_ns": obs["stamp_ns"],
            "observation_id": obs["observation_id"],
        }
        t = perf_counter()
        vehicle = fit_vehicle(obs, self.bay, self.grid, self.prior)
        fitted = perf_counter()
        obstacles = independent_obstacles(obs, vehicle, self.grid)
        try:
            result = generate_workpoints(vehicle, self.grid, context, self.config, obstacles)
        except ValueError as error:
            if str(error) != "vehicle_geometry_out_of_range":
                raise
            # Retain the rejected contour for diagnosis while withholding navigation targets.
            result = generate_workpoints(None, self.grid, context, self.config)
            result["perception_error"] = str(error)
            result["rejected_vehicle"] = vehicle
        result.update(
            independent_obstacles=obstacles,
            sensor_source="LaserScan + AMCL/EKF map TF",
            lidar_prior_file="src/carwash_sim/config/vehicle_lidar.yaml",
            lidar_prior_m=self.prior,
            fitting_ms=(fitted - t) * 1000,
            processing_ms=(perf_counter() - t) * 1000,
        )
        return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--observation", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--test-bay", action="store_true")
    p.add_argument("--bay-id")
    a = p.parse_args()
    doc = VehiclePipeline(a.site, a.run, a.test_bay, a.bay_id).process(get_json(a.observation))
    save_workpoints(a.out, doc)
    print(doc["summary"], a.out)


if __name__ == "__main__":
    main()
