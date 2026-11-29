#!/usr/bin/env python3
"""Exercise the installed ROS node and BPU, including successful negatives/errors.

Does not call robot motion services or publish any motion messages. Run in an
isolated ROS_DOMAIN_ID when performing acceptance alongside an existing robot.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import time
import traceback
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0, deadline-time.monotonic())))


def process_cpu_ticks(pid):
    fields = Path("/proc/%d/stat" % pid).read_text().split(")",1)[1].split()
    return int(fields[11])+int(fields[12])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--positive", required=True)
    parser.add_argument("--negative", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    node_log = args.output.with_suffix(".node.log")
    report = {"status": "FAIL", "input_mode": "archived photo replay, not a live camera",
              "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"), "checks": {}}
    process = node = None
    log = node_log.open("w")
    try:
        process = subprocess.Popen(
            ["ros2", "launch", "washbot_vehicle_detector", "vehicle_detector.launch.py"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = Node("vehicle_detector_acceptance_client")
        client = node.create_client(Trigger, "/vehicle/detect")
        publisher = node.create_publisher(Image, "/washbot/camera/color/image_raw", qos_profile_sensor_data)
        booleans, results = [], []
        node.create_subscription(Bool, "/vehicle/detected", lambda m: booleans.append(m.data), 10)
        node.create_subscription(String, "/vehicle/result", lambda m: results.append(json.loads(m.data)), 10)
        if not client.wait_for_service(timeout_sec=30):
            raise RuntimeError("Detection service did not become available; inspect " + str(node_log))

        def call():
            started = time.perf_counter()
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            if not future.done() or future.result() is None:
                raise RuntimeError("Service call timed out")
            response = future.result()
            report.setdefault("service_roundtrip_ms", []).append((time.perf_counter()-started)*1000)
            spin_for(node, 0.15)
            return response.success, json.loads(response.message)

        success, result = call()
        assert not success and result["error"] == "no_image", (success, result)
        report["checks"]["no_image_is_error"] = result
        assert not booleans, "An error must not publish a false vehicle absence"
        bridge = CvBridge()

        def publish_photo(path):
            image = cv2.imread(path)
            if image is None:
                raise ValueError("Cannot read " + path)
            message = bridge.cv2_to_imgmsg(image, "bgr8")
            message.header.frame_id = "vehicle_acceptance_replay"
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            spin_for(node, 0.35)
            publisher.publish(message)
            spin_for(node, 0.35)
            return image

        image = publish_photo(args.positive)
        success, result = call()
        assert success and result["present"] and result["detections"], result
        for det in result["detections"]:
            x1, y1, x2, y2 = det["bbox"]
            assert 0 <= x1 < x2 <= image.shape[1] and 0 <= y1 < y2 <= image.shape[0]
            assert det["class_name"] == "vehicle" and 0 <= det["score"] <= 1
        assert booleans[-1] is True
        assert results[-1]["image_header"]["frame_id"] == "vehicle_acceptance_replay"
        report["checks"]["positive_service_bool_and_boxes"] = result

        publish_photo(args.negative)
        success, result = call()
        assert success and result == {"present": False, "detections": []}, result
        assert booleans[-1] is False
        report["checks"]["successful_negative_is_distinct"] = result
        count_before_error = len(booleans)
        invalid = Image()
        invalid.height, invalid.width, invalid.encoding = 10, 10, "invalid_encoding"
        invalid.step = 30
        invalid.data = bytes(300)
        publisher.publish(invalid)
        spin_for(node, 0.35)
        success, result = call()
        assert not success and result["error"] == "inference_failed", result
        assert len(booleans) == count_before_error
        report["checks"]["bad_image_is_error_without_false_bool"] = result

        tasks_path = Path("/sys/devices/system/bpu/bpu0/fc_time")
        node_pid = int(re.search(r"process started with pid \[(\d+)\]", node_log.read_text()).group(1))
        idle_start = time.monotonic()
        idle_cpu_before = process_cpu_ticks(node_pid)
        before_idle = tasks_path.read_text()
        spin_for(node, 5.2)
        after_idle = tasks_path.read_text()
        idle_cpu_after = process_cpu_ticks(node_pid)
        report["idle_cpu_percent_one_core"] = (idle_cpu_after-idle_cpu_before) / os.sysconf("SC_CLK_TCK") / (time.monotonic()-idle_start)*100
        report["node_rss_kib"] = int(Path("/proc/%d/statm" % node_pid).read_text().split()[1])*os.sysconf("SC_PAGE_SIZE")//1024
        assert before_idle == after_idle, "BPU task counter changed while idle"
        report["checks"]["idle_does_not_execute_bpu"] = True
        success, result = call()
        assert not success and result["error"] == "stale_image", result
        report["checks"]["stale_image_is_error"] = result
        assert len(booleans) == count_before_error
        report["status"] = "PASS"
    except Exception as error:
        report["error"] = str(error)
        report["traceback"] = traceback.format_exc()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if process is not None:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                report["node_exit_code"] = process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                report["node_exit_code"] = process.wait(timeout=5)
                report["status"] = "FAIL"
                report["shutdown_error"] = "Node needed SIGTERM after SIGINT timeout"
        log.close()
        text = node_log.read_text()
        report["initialization_success_log_count"] = text.count("Loaded one vehicle model on")
        if report["initialization_success_log_count"] != 1 or report.get("node_exit_code") != 0:
            report["status"] = "FAIL"
        args.output.write_text(json.dumps(report, indent=2)+"\n")
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
