#!/usr/bin/env python3
"""Collect read-only Protocol 5 MCU, IMU, and camera evidence."""

import argparse
import json
import pathlib
import time


CAPABILITY_CAMERA_SERVO = 1 << 1
CAPABILITY_CAMERA_FEEDBACK = 1 << 2
CAPABILITY_IMU_ON_MCU = 1 << 3


def build_report(samples, devices, systems, links, diagnostics, duration):
    imu_times = [sample["received"] for sample in samples]
    imu_rate = 0.0
    if len(imu_times) > 1 and imu_times[-1] > imu_times[0]:
        imu_rate = (len(imu_times) - 1) / (imu_times[-1] - imu_times[0])
    device = devices[-1] if devices else None
    system = systems[-1] if systems else None
    link = links[-1] if links else None
    checks = {
        "collection_duration": duration > 0.0,
        "device_info": device is not None and device["profile"] == [5, 0],
        "imu_on_mcu": device is not None and bool(
            device["capabilities"] & CAPABILITY_IMU_ON_MCU
        ),
        "system_state": system is not None and system["boot_id"] != 0,
        "system_fault_free": system is not None and system["fault_code"] == 0,
        "communication_ready": link is not None and link["ready"],
        "imu_samples": bool(samples),
        "imu_rate": imu_rate >= 45.0,
        "camera_servo_declared": device is not None and bool(
            device["capabilities"] & CAPABILITY_CAMERA_SERVO
        ),
        "camera_feedback_declared": device is not None and bool(
            device["capabilities"] & CAPABILITY_CAMERA_FEEDBACK
        ),
    }
    return {
        "schema": "washbot.protocol5.hardware_acceptance.v1",
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "metrics": {
            "duration_sec": duration,
            "imu_samples": len(samples),
            "imu_rate_hz": imu_rate,
            "device_frames": len(devices),
            "system_frames": len(systems),
            "link_frames": len(links),
            "diagnostic_frames": diagnostics,
        },
        "last_device_info": device,
        "last_system_state": system,
        "last_link_state": link,
        "notes": [
            "This collector never publishes velocity, mode, or camera commands.",
            "CAMERA_SERVO and CAMERA_FEEDBACK are capability declarations only;"
            " READY still requires reliable mechanical position feedback.",
        ],
    }


def run_self_test():
    report = build_report(
        [{"received": index * 0.02} for index in range(100)],
        [{"profile": [5, 0], "capabilities": 0x0F}],
        [{"boot_id": 1, "fault_code": 0}],
        [{"ready": True}],
        1,
        2.0,
    )
    assert report["result"] == "PASS"
    assert report["checks"]["camera_feedback_declared"]
    print("[PASS] Protocol 5 hardware acceptance collector self-test")


def collect(args):
    try:
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from washbot_msgs.msg import BaseLinkState, DeviceInfo, SystemState
    except ImportError as error:
        raise RuntimeError("ROS 2 Humble environment is required") from error

    class Collector(Node):
        def __init__(self):
            super().__init__("protocol5_hardware_acceptance")
            self.samples = []
            self.devices = []
            self.systems = []
            self.links = []
            self.diagnostics = 0
            self.create_subscription(
                Imu, args.imu_topic, self.on_imu, qos_profile_sensor_data
            )
            self.create_subscription(DeviceInfo, args.device_topic, self.on_device, 20)
            self.create_subscription(SystemState, args.system_topic, self.on_system, 20)
            self.create_subscription(BaseLinkState, args.link_topic, self.on_link, 20)
            self.create_subscription(
                DiagnosticArray, args.diagnostics_topic, self.on_diagnostics, 20
            )

        def on_imu(self, message):
            self.samples.append({"received": time.monotonic()})

        def on_device(self, message):
            self.devices.append({
                "profile": [int(message.protocol_profile_major), int(message.protocol_profile_minor)],
                "capabilities": int(message.capability_bits),
                "firmware": [int(message.firmware_major), int(message.firmware_minor), int(message.firmware_patch)],
                "build_id": int(message.build_id),
            })

        def on_system(self, message):
            self.systems.append({
                "boot_id": int(message.boot_id),
                "session_id_echo": int(message.session_id_echo),
                "mode": int(message.mode),
                "state": int(message.state),
                "camera_target": int(message.camera_target),
                "camera_state": int(message.camera_state),
                "fault_code": int(message.fault_code),
            })

        def on_link(self, message):
            self.links.append({
                "ready": bool(message.communication_ready),
                "session_id": int(message.session_id),
                "boot_id": int(message.boot_id),
                "imu_availability": int(message.imu_availability),
            })

        def on_diagnostics(self, _message):
            self.diagnostics += 1

    rclpy.init()
    node = Collector()
    started = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        duration = time.monotonic() - started
        report = build_report(
            node.samples, node.devices, node.systems, node.links,
            node.diagnostics, duration
        )
        node.destroy_node()
        rclpy.shutdown()
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--imu-topic", default="/imu/data")
    parser.add_argument("--device-topic", default="/base/device_info")
    parser.add_argument("--system-topic", default="/base/system_state")
    parser.add_argument("--link-topic", default="/base/link_state")
    parser.add_argument("--diagnostics-topic", default="/diagnostics")
    parser.add_argument("--output", type=pathlib.Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        run_self_test()
        return 0
    if args.duration <= 0.0 or args.output is None:
        parser.error("live collection requires positive --duration and --output")
    try:
        report = collect(args)
    except RuntimeError as error:
        parser.exit(2, f"[ERROR] {error}\n")
    args.output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"[{report['result']}] Protocol 5 hardware acceptance")
    print(f"  evidence={args.output}")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
