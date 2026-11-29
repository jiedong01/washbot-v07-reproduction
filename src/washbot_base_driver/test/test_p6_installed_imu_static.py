"""Exercise installed read-only static IMU calibration with synthetic ROS data."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args

program, root = sys.argv[1:]
assert PREFIX, "explicit test namespace required"
case_dir = Path(tempfile.mkdtemp(prefix="imu_static_", dir=root))
output = case_dir / "static.json"
log = (case_dir / "tool.log").open("w", encoding="utf-8")
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_static_fixture")
pub = node.create_publisher(Imu, topic("/imu/data"), 30)
child = subprocess.Popen([sys.executable, program, "--phase", "static",
    "--topic", topic("/imu/data"), "--duration", "2.4", "--minimum-samples", "10",
    "--output", str(output), "--ros-args", *remap_args()], stdout=log, stderr=subprocess.STDOUT)
try:
    deadline = time.monotonic() + 6
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.02)
    assert pub.get_subscription_count() > 0, "static collector did not subscribe"
    sent_good = sent_bad = 0
    start = time.monotonic()
    while time.monotonic() - start < 2.25 and child.poll() is None:
        for invalid in (0, 1, 2, -1):
            msg = Imu()
            msg.header.stamp = node.get_clock().now().to_msg(); msg.header.frame_id = "base_link"
            msg.orientation.w = 1.0
            msg.angular_velocity.x = -1.0 if invalid == -1 else 100.0
            msg.linear_acceleration.x = -1.0 if invalid == -1 else 100.0
            msg.linear_acceleration.z = 9.807
            if invalid == 0: msg.orientation_covariance[0] = -1.0
            if invalid == 1: msg.angular_velocity_covariance[0] = -1.0
            if invalid == 2: msg.linear_acceleration_covariance[0] = -1.0
            pub.publish(msg)
            sent_good += invalid == -1; sent_bad += invalid != -1
            rclpy.spin_once(node, timeout_sec=.005)
            time.sleep(.012)
    code = child.wait(timeout=8); log.flush()
    assert code == 0 and output.exists(), (code, log.name, Path(log.name).read_text())
    report = json.loads(output.read_text())
    estimate = report["estimate"]
    assert sent_bad and sent_good >= 10 and estimate["sample_count"] >= 10, (sent_good, sent_bad, report)
    assert abs(estimate["means"]["gyro"]["x"] + 1.0) < 1e-9, estimate["means"]
    assert abs(estimate["means"]["accel"]["x"] + 1.0) < 1e-9, estimate["means"]
    print("INSTALLED_STATIC_IMU_PASS valid_gyro_accel_minus_one=ACCEPTED",
          "all_three_covariance_minus_one=EXCLUDED", "samples=", estimate["sample_count"],
          "sent_valid=", sent_good, "sent_invalid=", sent_bad)
finally:
    if child.poll() is None: child.terminate(); child.wait(timeout=5)
    node.destroy_node(); rclpy.shutdown(); log.close()
