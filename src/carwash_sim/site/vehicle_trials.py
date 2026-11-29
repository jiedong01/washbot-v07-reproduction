"""Run fixed, independent sensor stations, retain raw scans, costmaps and separate fixture readback."""

import argparse
import os
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy

from maps.site_vehicle.capture import ScanCapture
from maps.site_vehicle.inputs import ROOT, bound_bay, get_json, make_observation, put_json
from parked_vehicle import change, install_case, station_pose, table, truth_from_scene


def one_station(args):
    cfg = args.scene_table
    bay, context, _ = bound_bay(args.site, args.run, args.test_bay, args.bay_id)
    rclpy.init()
    node = ScanCapture()
    try:
        for cid in args.cases:
            spec = cfg["cases"][cid]
            if args.station not in spec.get("stations", cfg["stations"]):
                continue
            case = args.capture_dir / cid / args.station
            case.mkdir(parents=True, exist_ok=True)
            for name in ["site_obstruction", "site_parked_vehicle"]:
                change("remove", name)
            baseline = node.reset_grid()
            empty = node.laser(baseline["stamp_ns"])
            models = install_case(cid, cfg, bay, case) if not spec.get("empty") else {}
            inserted = node.laser()["stamp_ns"]
            current = node.snapshot_grid(inserted + 700_000_000)
            scan = node.laser(current["stamp_ns"])
            scan.update(
                empty_ranges_m=empty["ranges_m"],
                empty_origin_m=empty["origin_m"],
                empty_map_from_laser=empty["map_from_laser"],
                empty_stamp_ns=empty["stamp_ns"],
                station_id=args.station,
                clock_session=args.capture_dir.name + "-" + args.station,
            )
            changed = (baseline["cells"] < 100) & (current["cells"] == 100)
            if (
                baseline["cells"].shape != current["cells"].shape
                or baseline["origin_m"] != current["origin_m"]
            ):
                raise ValueError("Global costmap moved between the paired observations")
            iy, ix = np.nonzero(changed)
            new_lethal = (
                np.column_stack([ix + 0.5, iy + 0.5]) * current["resolution_m"]
                + current["origin_m"]
            ).tolist()
            np.savez_compressed(
                case / "costmaps.npz", empty=baseline["cells"], current=current["cells"]
            )
            put_json(
                case / "costmap.json",
                dict(
                    **{k: v for k, v in current.items() if k != "cells"},
                    empty_stamp_ns=baseline["stamp_ns"],
                    new_lethal_m=new_lethal,
                    empty_lethal_cells=int((baseline["cells"] == 100).sum()),
                    current_lethal_cells=int((current["cells"] == 100).sum()),
                ),
            )
            put_json(case / "empty_scan.json", empty)
            put_json(case / "scan.json", scan)
            put_json(case / "gazebo_scene.json", models)
            put_json(case / "truth.json", truth_from_scene(models, bay["id"]))
            print(
                cid,
                args.station,
                "beams",
                len(scan["points_m"]),
                "new lethal",
                len(new_lethal),
                flush=True,
            )
    finally:
        if not args.keep:
            for name in ["site_obstruction", "site_parked_vehicle"]:
                change("remove", name)
        node.destroy_node()
        rclpy.shutdown()


def stop_group(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(12)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(8)


def collect(args):
    cfg = args.scene_table
    bay, binding, _ = bound_bay(args.site, args.run, args.test_bay, args.bay_id)
    domain = int(os.environ.get("WASHBOT_TEST_DOMAIN", "88"))
    if str(domain) == os.environ.get("ROS_DOMAIN_ID"):
        raise ValueError("Use an independent test domain for sensor stations")
    token = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    directory = args.run / "vehicle/captures" / token
    directory.mkdir(parents=True)
    path = ROOT / "scripts/site-lab"
    for station in cfg["stations"]:
        selected = [
            cid
            for cid in args.cases
            if station in cfg["cases"][cid].get("stations", cfg["stations"])
        ]
        if not selected:
            continue
        pose = station_pose(bay, station, cfg)
        print(f"Starting lidar station {station} for {', '.join(selected)}", flush=True)
        runtime = directory / "stations" / station
        env = dict(
            os.environ,
            WASHBOT_DOMAIN=str(domain),
            WASHBOT_RUN=str(runtime),
            WASHBOT_SITE=str(args.site),
        )
        with (directory / (station + ".log")).open("w") as log:
            subprocess.run([str(path), "map"], env=env, stdout=log, stderr=log, check=True)
            proc = subprocess.Popen(
                [
                    str(path),
                    "sim",
                    "gui:=false",
                    "rviz:=false",
                    "initial_pose:=" + " ".join(map(str, pose)),
                ],
                env=env,
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
            try:
                deadline = time.monotonic() + 20
                while (
                    "process started with pid" not in (directory / (station + ".log")).read_text()
                ):
                    if proc.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError(f"Station launch unavailable, see {log.name}")
                    time.sleep(0.10)
                cmd = [
                    str(path),
                    "vehicle-station",
                    "--run",
                    str(args.run),
                    "--capture-dir",
                    str(directory),
                    "--station",
                    station,
                    "--cases",
                    *selected,
                ]
                if args.test_bay:
                    cmd.append("--test-bay")
                if args.bay_id:
                    cmd += ["--bay-id", args.bay_id]
                if args.scenes:
                    cmd += ["--scenes", str(args.scenes)]
                subprocess.run(cmd, env=env, check=True)
            finally:
                stop_group(proc)
        # Each source epoch is an independent stationary view of the same fixed fixture.
    for cid in args.cases:
        views = [directory / cid / st for st in cfg["cases"][cid].get("stations", cfg["stations"])]
        result_dir = args.run / "vehicle/cases" / cid
        observation = make_observation([get_json(d / "scan.json") for d in views], args.site)
        put_json(result_dir / "observation.json", observation)
        put_json(result_dir / "truth.json", get_json(views[0] / "truth.json"))
        put_json(
            result_dir / "capture.json",
            dict(
                label=cfg["cases"][cid]["label"],
                stations=[str(v.relative_to(args.run)) for v in views],
                capture_id=token,
                bay_binding=binding,
                scope="Gazebo static fixture in independent AMCL sessions",
            ),
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--test-bay", action="store_true")
    p.add_argument("--bay-id")
    p.add_argument("--cases", nargs="+")
    p.add_argument("--station")
    p.add_argument("--scenes", type=Path)
    p.add_argument("--capture-dir", type=Path)
    p.add_argument("--keep", action="store_true")
    args = p.parse_args()
    args.scene_table = get_json(args.scenes.resolve()) if args.scenes else table()
    args.cases = args.cases or list(args.scene_table["cases"])
    unknown = set(args.cases) - args.scene_table["cases"].keys()
    if unknown or (args.station and args.station not in args.scene_table["stations"]):
        p.error(f"unknown case or station: {sorted(unknown)}, {args.station}")
    args.run = args.run.resolve()
    args.site = args.site.resolve()
    if args.station:
        one_station(args)
    else:
        collect(args)


if __name__ == "__main__":
    main()
