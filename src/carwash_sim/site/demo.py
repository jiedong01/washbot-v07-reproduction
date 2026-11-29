"""Replay the obstacle detour on screen using two real Nav2 actions."""

import argparse
from pathlib import Path
import time
import rclpy
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.time import Time
from acceptance import Trial


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    args = p.parse_args()
    out = args.run / "demos" / time.strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True)
    rclpy.init()
    trial = Trial(args.site, args.run, out)
    try:
        trial.wait(
            lambda: "/sim/truth" in trial.measurements
            and trial.nav.server_is_ready()
            and trial.tfbuf.can_transform("map", "base_link", Time()),
            30,
        )
        trial.fixture(True)
        trial.seconds(2.0)
        trial.navigate("demo_detour", [2.65, 0.59, 0.0])
        trial.fixture(False)
        for layer in ["global", "local"]:
            client = trial.create_client(
                ClearEntireCostmap, f"/{layer}_costmap/clear_entirely_{layer}_costmap"
            )
            future = client.call_async(ClearEntireCostmap.Request())
            trial.wait(future.done, 8)
        trial.navigate("demo_return", [0.0, 0.0, 0.0])
    finally:
        if trial.spawned:
            trial.fixture(False)
        trial.trace.close()
        trial.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
