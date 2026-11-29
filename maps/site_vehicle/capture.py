"""Sample /scan and its same-stamp localization TF. This process does not subscribe to truth."""

import argparse
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .inputs import make_observation, put_json


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def local_domain():
    domain = os.environ.get("ROS_DOMAIN_ID")
    if (
        not domain
        or os.getenv("ROS_LOCALHOST_ONLY") != "1"
        or os.getenv("IGN_PARTITION") != f"washbot_site_{os.getuid()}_{domain}"
    ):
        raise RuntimeError("Use scripts/site-lab in the dedicated local simulation domain")


class ScanCapture(Node):
    def __init__(self):
        local_domain()
        super().__init__(
            "vehicle_scan_observer", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.scan = None
        self.costmap = None
        self.subscribe_scan = self.create_subscription(
            LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data
        )
        latched = QoSProfile(depth=3, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscribe_grid = self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", lambda m: setattr(self, "costmap", m), latched
        )
        self.clear_service = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap"
        )

    def until(self, condition, timeout=25):
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        raise TimeoutError(
            "Timed out waiting for fresh /scan, TF or global costmap in the simulation"
        )

    def laser(self, after_ns=0):
        self.until(
            lambda: self.scan is not None
            and ns(self.scan.header.stamp) > after_ns
            and self.buffer.can_transform(
                "map", self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp)
            )
        )
        m = self.scan
        tf = self.buffer.lookup_transform(
            "map", m.header.frame_id, Time.from_msg(m.header.stamp)
        ).transform
        q = tf.rotation
        p = tf.translation
        # XY components of the full rotation for vectors in the laser plane.
        R = np.array(
            [
                [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w)],
                [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z)],
            ]
        )
        ranges = np.asarray(m.ranges, dtype=float)
        ok = np.isfinite(ranges) & (ranges >= m.range_min) & (ranges <= m.range_max)
        index = np.flatnonzero(ok)
        angles = m.angle_min + index * m.angle_increment
        xy = (ranges[ok, None] * np.column_stack([np.cos(angles), np.sin(angles)])) @ R.T + [
            p.x,
            p.y,
        ]
        return dict(
            stamp_ns=ns(m.header.stamp),
            frame_id=m.header.frame_id,
            origin_m=[p.x, p.y],
            map_from_laser=dict(
                translation_m=[p.x, p.y, p.z], quaternion_xyzw=[q.x, q.y, q.z, q.w]
            ),
            angle_min_rad=m.angle_min,
            angle_increment_rad=m.angle_increment,
            range_min_m=m.range_min,
            range_max_m=m.range_max,
            ranges_m=[float(r) if valid else None for r, valid in zip(ranges, ok)],
            beam_indices=index.tolist(),
            points_m=xy.tolist(),
        )

    def snapshot_grid(self, after_ns=0):
        self.until(lambda: self.costmap is not None and ns(self.costmap.header.stamp) > after_ns)
        m = self.costmap
        info = m.info
        return dict(
            stamp_ns=ns(m.header.stamp),
            frame_id=m.header.frame_id,
            origin_m=[info.origin.position.x, info.origin.position.y],
            resolution_m=info.resolution,
            cells=np.array(m.data, dtype=np.int8).reshape(info.height, info.width),
        )

    def reset_grid(self):
        if not self.clear_service.wait_for_service(timeout_sec=20):
            raise RuntimeError("Global costmap is not active")
        f = self.clear_service.call_async(ClearEntireCostmap.Request())
        self.until(f.done)
        if f.exception():
            raise f.exception()
        t = self.laser()["stamp_ns"]
        # The static map and scan layer must both update after clearing.
        return self.snapshot_grid(t + 650_000_000)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    rclpy.init()
    node = ScanCapture()
    try:
        scan = node.laser()
        put_json(a.out, make_observation([scan], a.site))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
