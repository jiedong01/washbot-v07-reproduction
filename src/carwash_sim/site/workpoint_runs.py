"""One-command simulation exercises with separate raw captures and scored runs."""

import argparse
import os
from pathlib import Path
from shutil import copyfile, copytree
import socket
import subprocess
from tempfile import mkdtemp

from maps.site_vehicle.evaluate import metrics
from maps.site_vehicle.inputs import ROOT, digest, get_json, put_json
from maps.site_vehicle.pipeline import VehiclePipeline
from maps.site_vehicle.tour_layout import left_nozzle, tour_parameters
from washbot_mapping.vehicle_workpoints import load_config, save_workpoints
from tour_site import prepare, prepare_confirmed
from vehicle_trials import stop_group


SCRIPT = str(ROOT / "scripts/site-lab")


def preflight():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(("127.0.0.1", 0))
    except OSError as error:
        raise RuntimeError(f"Gazebo/ROS 2 requires local sockets: {error}") from error


def seed_workpoints(site, folder, env):
    scenes = folder / "scenes.json"
    subprocess.run(
        [SCRIPT, "vehicle-capture", "--test-bay", "--cases", "V18", "--scenes", str(scenes)],
        env=env, check=True,
    )
    captured = folder / "vehicle/cases/V18"
    observation = get_json(captured / "observation.json")
    pipeline = VehiclePipeline(site, folder, test_bay=True)
    left_nozzle(pipeline.config)
    packet = pipeline.process(observation)
    packet.update(scene_sha256=digest(scenes.read_bytes()),
                  observation_view_count=len(observation["scans"]))
    seed = captured / "workpoints.B.json"
    save_workpoints(seed, packet)
    put_json(captured / "metrics.json", metrics(packet, get_json(captured / "truth.json"), pipeline.config))
    print(f"Registered {len(observation['scans'])} lidar stations: {packet['summary']}", flush=True)
    return seed


def run_exercises(args):
    preflight()
    args.site, args.run = args.site.resolve(), args.run.resolve()
    study = args.run / "workpoint-tour"
    if args.scenario == "site":
        if not (args.run / "geometry/candidates.json").exists():
            subprocess.run([SCRIPT, "geometry"], check=True)
        if not (study / "layout.json").exists():
            subprocess.run([SCRIPT, "workpoints-design"], check=True)
    study.mkdir(parents=True, exist_ok=True)
    folder = Path(mkdtemp(prefix=f"{args.scenario}-", dir=study))
    print(f"Simulation evidence: {folder}", flush=True)
    if args.scenario == "confirmed":
        site = args.site
        case = tour_parameters()["vehicle_case"]
        seed = prepare_confirmed(site, args.run, folder, case)
        tour_args = ["--case", case, "--confirmed-layout", str(seed)]
    else:
        site = prepare(args.site, args.run, folder, args.scenario, left_nozzle(load_config(ROOT)))
        scenes = folder / "scenes.json"
        seed = seed_workpoints(site, folder, dict(os.environ, WASHBOT_SITE=str(site), WASHBOT_RUN=str(folder)))
        tour_args = ["--case", "V18", "--test-bay", "--scenes", str(scenes), "--tour-seed", str(seed)]
    env = dict(os.environ, WASHBOT_SITE=str(site), WASHBOT_RUN=str(folder))
    command = [SCRIPT, "vehicle-demo", "--auto-workpoints", "--use-astar", *tour_args]
    if args.mode == "demo":
        command += ["--port", str(args.port)]
        if args.video:
            command += ["--video", str(folder / "tour-desktop.mp4")]
        os.execvpe(command[0], command, env)
    results = []
    for run_index in range(1, args.runs + 1):
        trial = folder / f"trial-{run_index:02}"
        print(f"Starting trial {run_index}/{args.runs} · {trial / 'run.log'}", flush=True)
        copytree(folder / "sim", trial / "sim")
        copytree(folder / "geometry", trial / "geometry")
        if args.scenario == "confirmed":
            copytree(folder / "review", trial / "review")
        if (folder / "original-bays.json").exists():
            copyfile(folder / "original-bays.json", trial / "original-bays.json")
        with (trial / "run.log").open("w") as log:
            process = subprocess.Popen(
                [*command, "--headless", "--no-web", "--exit-on-tour"],
                env=dict(env, WASHBOT_RUN=str(trial)), start_new_session=True,
                stdout=log, stderr=subprocess.STDOUT,
            )
            try:
                code = process.wait(timeout=1200)
            except subprocess.TimeoutExpired:
                code = 124
            finally:
                stop_group(process)
        result_path = trial / "vehicle/live/tour-result.json"
        summary = get_json(result_path) if result_path.exists() else {
            "status": "FAIL", "reason": f"trial exited without evidence (code {code})",
        }
        results.append(dict(trial=run_index, exit_code=code, evidence=str(trial), **{
            key: value for key, value in summary.items() if key not in {"planned_paths", "stops"}
        }))
        put_json(folder / "test-results.json", results)
        print(f"Trial {run_index}: {summary['status']} · {summary.get('reason') or trial}", flush=True)
    return 0 if all(result["status"] == "PASS" and result["exit_code"] == 0 for result in results) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--mode", choices=("demo", "test"), required=True)
    parser.add_argument("--scenario", choices=("site", "standard", "confirmed"), default="standard")
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--video", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    raise SystemExit(run_exercises(args))


if __name__ == "__main__":
    main()
