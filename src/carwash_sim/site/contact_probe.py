"""Positive control for the contact counter, outside scored navigation trials."""

import argparse
import math
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from ros_gz_interfaces.msg import Contacts

from acceptance import Trial, triple


def probe(node):
    node.wait(lambda: "/sim/truth" in node.measurements and "/sim/joints" in node.measurements, 10)
    pairs = set()

    def observe(msg):
        for c in msg.contacts:
            pairs.add((c.collision1.name, c.collision2.name))

    node.create_subscription(Contacts, "/sim/contacts", observe, 10)
    start = triple(node.measurements["/sim/truth"].pose.pose)
    x, y, a = start
    node.obstacle[:] = [x + 0.47 * math.cos(a), y + 0.47 * math.sin(a), 0.22, 0.36]
    node.fixture(True)
    try:
        node.seconds(0.6)
        node.phase = "intentional_contact"

        def drive(speed, duration):
            msg = Twist()
            msg.linear.x = speed
            end = node.time_s + duration
            while node.time_s < end:
                node.command.publish(msg)
                node.seconds(0.10)
            node.command.publish(Twist())
            node.seconds(0.4)

        drive(0.13, 2.3)
        stop = triple(node.measurements["/sim/truth"].pose.pose)
        drive(-0.14, 1.6)
        ok = any(
            "body_collision" in " ".join(p) and "sim_test_obstacle" in " ".join(p) for p in pairs
        )
        node.check(
            "intentional_test_contact",
            ok,
            pairs=sorted(pairs),
            contact_events=node.contact_count,
            travel_to_contact_m=math.dist(start[:2], stop[:2]),
        )
        if not ok:
            raise RuntimeError("No identified body-to-test-box contact")
    finally:
        node.command.publish(Twist())
        if node.spawned:
            node.fixture(False)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    a = p.parse_args()
    out = a.run / "validation/contact-positive-control"
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = Trial(a.site, a.run, out)
    try:
        probe(n)
    finally:
        n.trace.close()
        n.destroy_node()
        rclpy.shutdown()
