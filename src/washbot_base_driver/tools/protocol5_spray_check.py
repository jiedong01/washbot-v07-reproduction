#!/usr/bin/env python3
"""Read-only Protocol 5 spray acceptance; never publishes or sends MCU commands."""

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import socket
import struct
import time


RX_LENGTHS = {2: 64, 3: 25, 5: 15, 6: 14, 7: 44, 0x11: 10,
              0x15: 7, 0x7E: 8, 0x7F: 8}

DISCOVERY_KEYS = ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION",
                  "ROS_DISCOVERY_SERVER", "FASTRTPS_DEFAULT_PROFILES_FILE",
                  "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI",
                  "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS")


def local_drivers():
    drivers = []
    for directory in Path("/proc").iterdir():
        if not directory.name.isdigit():
            continue
        executable = b""
        try:
            executable = directory.joinpath("cmdline").read_bytes().split(b"\0", 1)[0]
            if Path(os.fsdecode(executable)).name != "base_driver_node":
                continue
            raw = directory.joinpath("environ").read_bytes()
        except FileNotFoundError:
            continue
        except PermissionError:
            if Path(os.fsdecode(executable)).name == "base_driver_node":
                raise RuntimeError("无法读取驱动ROS环境；拒绝猜测配置或抢占UDP端口")
            continue
        environment = {}
        for item in raw.split(b"\0"):
            key, separator, value = item.partition(b"=")
            name = os.fsdecode(key)
            if separator and name in DISCOVERY_KEYS:
                environment[name] = os.fsdecode(value)
        drivers.append({"pid": int(directory.name), "environment": environment})
    return drivers


def select_source(requested, drivers):
    if requested != "auto":
        return requested
    if len(drivers) > 1:
        raise RuntimeError("发现多个base_driver_node；拒绝猜测ROS环境，请先核查实例")
    return "ros" if drivers else "udp"


def match_driver_environment(environment):
    for key in DISCOVERY_KEYS:
        if key in environment:
            os.environ[key] = environment[key]
        else:
            os.environ.pop(key, None)
    os.environ.setdefault("ROS_DOMAIN_ID", "0")
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "0")


def crc16(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def decode_wire(data):
    if len(data) < 10 or data[:2] != b"\xaa\x55":
        raise ValueError("header_or_short")
    version, frame_type, sequence, length = struct.unpack_from("<BBHH", data, 2)
    if version != 1:
        raise ValueError("version")
    if length > 64 or len(data) != length + 10:
        raise ValueError("frame_length")
    if crc16(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        raise ValueError("crc")
    if frame_type not in RX_LENGTHS:
        raise ValueError("unknown_or_wrong_direction")
    if length != RX_LENGTHS[frame_type]:
        raise ValueError("payload_length")
    payload = data[8:-2]
    if frame_type == 0x15 and (payload[4] > 1 or payload[5] > 1):
        raise ValueError("spray_semantic")
    return frame_type, sequence, payload


class Report:
    def __init__(self):
        self.failed = False

    def check(self, name, passed, actual, expected):
        self.failed |= not passed
        print(f"{'PASS' if passed else 'FAIL'} {name}: actual={actual}; expected={expected}")

    def info(self, name, actual, expected):
        print(f"INFO {name}: actual={actual}; expected={expected}")


class Stream:
    def __init__(self):
        self.times = []
        self.last = None
        self.last_token = None
        self.rejected = 0
        self.timestamp_errors = 0
        self.stamp = None
        self.unsafe_samples = 0

    def observe(self, value, token=None, stamp=None, modular=False):
        if token is not None and self.last_token is not None:
            delta = (token - self.last_token) & 0xFFFF if modular else token - self.last_token
            if delta <= 0 or (modular and delta >= 0x8000):
                self.rejected += 1
                return
        if stamp is not None and self.stamp is not None:
            delta = (stamp - self.stamp) & 0xFFFFFFFF if modular else stamp - self.stamp
            if delta <= 0 or (modular and delta >= 0x80000000):
                self.timestamp_errors += 1
        self.stamp = stamp
        self.last_token = token
        self.times.append(time.monotonic())
        self.last = value

    def assess(self, report, name, limit):
        now = time.monotonic()
        gaps = [later - earlier for earlier, later in zip(self.times, self.times[1:])]
        age = now - self.times[-1] if self.times else math.inf
        max_gap = max(gaps + [age])
        report.check(name + "_fresh", len(self.times) >= 2 and max_gap < limit,
                     {"samples": len(self.times), "age_s": round(age, 4),
                      "max_gap_s": round(max_gap, 4), "rejected_seq": self.rejected},
                     f">=2 new samples; all observed gaps and final age <{limit}s")
        if self.stamp is not None:
            report.check(name + "_timestamp", self.timestamp_errors == 0,
                         self.timestamp_errors, "0 non-monotonic timestamps")
        else:
            report.info(name + "_timestamp", "not available", "SPRAY/DEVICE have no wire timestamp; receive freshness checked separately")
        if len(self.times) >= 2:
            elapsed = self.times[-1] - self.times[0]
            nominal = {"base": "50Hz", "device": "1Hz", "system": "10Hz",
                       "spray": "20Hz; at most one extra/50ms (max40Hz)"}.get(name.lower(), "driver publication rate")
            report.info(name + "_rate_hz", round((len(self.times) - 1) / elapsed, 3),
                        nominal + "; receiver timing is not MCU scheduling proof")


def passive_udp(duration, report):
    streams = {kind: Stream() for kind in (2, 5, 6, 0x15)}
    errors = Counter()
    counts = Counter()
    samples = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(("192.168.10.2", 20001))
        receiver.settimeout(0.1)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            try:
                data, peer = receiver.recvfrom(2048)
            except socket.timeout:
                continue
            if peer != ("192.168.10.5", 20001):
                errors["unexpected_source"] += 1
                continue
            try:
                kind, sequence, payload = decode_wire(data)
            except ValueError as error:
                errors[str(error)] += 1
                continue
            counts[f"0x{kind:02X}"] += 1
            samples[f"0x{kind:02X}"] = data.hex(" ")
            if kind in streams:
                if kind == 0x15 and (payload[4] or payload[5]):
                    streams[kind].unsafe_samples += 1
                if kind == 2 and struct.unpack_from("<hh", payload, 32) != (0, 0):
                    streams[kind].unsafe_samples += 1
                stamp = struct.unpack_from("<I", payload, 6 if kind == 2 else 4)[0] if kind in (2, 6) else None
                streams[kind].observe(payload, sequence, stamp, modular=True)
    report.check("UDP_P5_envelope", bool(counts) and not errors,
                 {"frames": dict(counts), "errors": dict(errors)},
                 "real peer 192.168.10.5:20001; AA55/version01/type/len/CRC valid")
    for kind, name, limit in ((2, "BASE", 0.2), (5, "DEVICE", 3.0),
                              (6, "SYSTEM", 0.3), (0x15, "SPRAY", 0.3)):
        streams[kind].assess(report, name, limit)
    print("REAL_LAST_WIRE " + json.dumps(samples, sort_keys=True))
    for kind, name in ((2, "chassis"), (0x15, "spray")):
        report.check(name + "_whole_window_no_action", bool(streams[kind].times) and
                     streams[kind].unsafe_samples == 0, streams[kind].unsafe_samples,
                     "real samples present; no nonzero velocity/output anywhere in window")
    device = streams[5].last
    if device:
        mask = struct.unpack_from("<I", device, 7)[0]
        report.check("product_identity", device[:2] == bytes((5, 0)) and mask & 0x1B == 0x1B,
                     {"profile": list(device[:2]), "capabilities": hex(mask)},
                     "profile5.0 and wash product mask0x1B (including spray bit4)")
    spray = streams[0x15].last
    if spray:
        values = struct.unpack("<HHBBB", spray)
        report.info("spray_feedback", dict(zip(("height_mm", "pitch_axis_mrad", "water", "foam", "status"), values)),
                    "actual axis coordinates; outputs are not fluid flow; no actuator ID/enable/mode in 0x15")
        report.check("passive_outputs_closed", values[2:4] == (0, 0),
                     values[2:4], "water=foam=0; observer never changes outputs")
        report.info("reserved_status_bits", hex(values[4] & 0xFC), "sender=0; receiver ignores and diagnoses")
    base, system = streams[2].last, streams[6].last
    if base and system:
        base_boot, session = struct.unpack_from("<HH", base)
        system_boot, system_session, stamp, mode, state, camera, camera_state, fault = struct.unpack("<HHIBBBBH", system)
        flags = struct.unpack_from("<I", base, 58)[0]
        velocity = struct.unpack_from("<hh", base, 32)
        report.check("passive_chassis_stationary", velocity == (0, 0), velocity, "reported vx=wz=0 (not mechanical approval)")
        report.check("context_coherence", base_boot != 0 and (base_boot, session) == (system_boot, system_session),
                     (base_boot, session, system_boot, system_session), "matching boot/session; session0 allowed for diagnostics only")
        report.info("safety", {"mode": mode, "state": state, "fault": hex(fault),
                              "base_flags": hex(flags), "safety_state": base[57],
                              "cmd_age_ms": struct.unpack_from("<H", base, 10)[0]},
                    "task requires AUTO_WORK5/RUNNING2, fault0, no inhibit; passive mode does NOT establish session/watchdog")
        report.check("fault_free", fault == 0 and not flags & (1 << 28),
                     (hex(fault), hex(flags)), "fault0 and INTERNAL_FAULT bit28 clear")
        if fault or flags & ((1 << 1) | (1 << 2) | (1 << 3) | (1 << 28)) or (mode, state) != (5, 2):
            report.check("revoked_outputs", spray is not None and spray[4] == 0 and spray[5] == 0 and spray[6] & 3 == 0,
                         list(spray[4:]) if spray else None, "water/foam/reached all0 in safety/idle state")
    print("NOT_TESTED ROS interfaces / command ACK / driver interlock transitions: raw receive only")
    print("NOT_TESTED target completion / real fluid flow / mechanical HOLD / injected faults")


def passive_ros(duration, report):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import qos_profile_sensor_data
    from washbot_msgs.msg import BaseState, SystemState, SprayState, DeviceInfo, BaseLinkState

    rclpy.init()
    node = rclpy.create_node("protocol5_spray_readonly_check")
    streams = {name: Stream() for name in ("spray", "base", "system", "device", "link")}
    diagnostics = {}
    diag_first = {}
    diag_times = {}
    topics = {"spray": ("/spray/state", SprayState), "base": ("/base/state", BaseState),
              "system": ("/base/system_state", SystemState), "device": ("/base/device_info", DeviceInfo),
              "link": ("/base/link_state", BaseLinkState)}

    def receive(name, message):
        if name == "spray":
            if message.water_on or message.foam_on or message.status & 0xFC:
                streams[name].unsafe_samples += 1
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if stamp <= 0:
                streams[name].timestamp_errors += 1
            streams[name].observe(message, stamp, stamp)
        elif name in ("base", "system"):
            if name == "base" and (message.vx_actual_mm_s or message.wz_actual_mrad_s):
                streams[name].unsafe_samples += 1
            streams[name].observe(message, message.frame_seq, message.stamp_ms, modular=True)
        elif name == "device":
            streams[name].observe(message, message.frame_seq, modular=True)
        else:
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            streams[name].observe(message, stamp, stamp)

    def receive_diagnostics(message):
        for status in message.status:
            values = {value.key: value.value for value in status.values}
            values["message"] = status.message
            values["hardware_id"] = status.hardware_id
            diagnostics[status.name] = values
            diag_first.setdefault(status.name, values)
            diag_times[status.name] = time.monotonic()

    try:
        subscriptions = [node.create_subscription(message_type, topic,
                         lambda message, name=name: receive(name, message), qos_profile_sensor_data)
                         for name, (topic, message_type) in topics.items()]
        subscriptions.append(node.create_subscription(DiagnosticArray, "/diagnostics",
                                                       receive_diagnostics, qos_profile_sensor_data))
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        publishers = node.get_publishers_info_by_topic("/spray/state")
        consumers = node.get_subscriptions_info_by_topic("/spray/cmd")
        owners = {(item.node_namespace, item.node_name) for item in publishers}
        command_owners = {(item.node_namespace, item.node_name) for item in consumers
                          if item.topic_type == "washbot_msgs/msg/SprayCommand"}
        interfaces_ready = len(publishers) == 1 and (
            publishers[0].topic_type == "washbot_msgs/msg/SprayState" and owners <= command_owners)
        report.check("driver_interfaces", interfaces_ready,
                     {"state_publishers": [(item.node_name, item.topic_type) for item in publishers],
                      "command_subscribers": sorted(command_owners)},
                     "one SprayState publisher with same-node SprayCommand subscriber")
        report.info("nodes", node.get_node_names_and_namespaces(), "already running; no nodes launched by this check")
        if not interfaces_ready:
            print("BLOCKED ROS_DRIVER_UNAVAILABLE_OR_INTERFACE_MISMATCH：驱动未被发现或喷头接口不完整")
            print("NOT_TESTED ROS状态、CRC计数、ACK、故障与安全门控：缺少驱动接口，不代表这些项目发生硬件错误")
            print("请检查已有驱动的启动日志、P5 profile及ROS环境；50.1自动匹配本机单个驱动环境。")
            print("无驱动时可用50.1自动检查或50.2纯接收；不应为验收擅自启动控制驱动。")
            return
        for name, limit in (("spray", 0.3), ("base", 0.2), ("system", 0.3), ("device", 3.0), ("link", 1.5)):
            streams[name].assess(report, name, limit)
        for name in ("spray", "base"):
            report.check(name + "_whole_window_no_action", bool(streams[name].times) and
                         streams[name].unsafe_samples == 0, streams[name].unsafe_samples,
                         "samples present; no nonzero outputs/velocity or invalid spray status in window")
        comm_name = "washbot_base_driver/protocol5/communication"
        spray_name = "base_driver/spray"
        device_name = "washbot_base_driver/protocol5/device_info"
        for name in (comm_name, spray_name, device_name):
            report.check("diagnostics_" + name, name in diagnostics and
                         time.monotonic() - diag_times[name] < 1.5,
                         diagnostics.get(name), "present and age<1.5s; actual values displayed")
        comm = diagnostics.get(comm_name, {})
        report.check("P5_transport", comm.get("protocol_version") == "5.0" and comm.get("transport") == "udp" and
                     comm.get("hardware_id") == "192.168.10.5",
                     (comm.get("protocol_version"), comm.get("transport"), comm.get("hardware_id")),
                     "5.0/udp/192.168.10.5; not serial or loopback")
        for key in ("parser_crc_errors", "parser_version_errors", "parser_length_errors",
                    "invalid_datagrams", "invalid_payloads", "unexpected_udp_sources"):
            initial, final = diag_first.get(comm_name, {}).get(key), comm.get(key)
            report.check(key, initial is not None and final is not None and int(final) == int(initial),
                         (initial, final), "counter present; zero increase during window")
        spray_diag = diagnostics.get(spray_name, {})
        report.check("feedback_valid", spray_diag.get("feedback_fresh") == "true",
                     spray_diag.get("feedback_fresh"), "true; not inferred from publish return code")
        report.check("completion_not_fabricated", spray_diag.get("target_complete") == "false" and
                     spray_diag.get("completion_association") == "unproven_no_wire_command_echo",
                     (spray_diag.get("target_complete"), spray_diag.get("completion_association")),
                     "strict per-command completion remains unproven")
        device = streams["device"].last
        report.check("product_identity", device is not None and
                     (device.protocol_profile_major, device.protocol_profile_minor) == (5, 0) and
                     device.capability_bits & 0x1B == 0x1B,
                     hex(device.capability_bits) if device else None, "profile5.0 / mask0x1B")
        spray = streams["spray"].last
        if spray:
            report.info("feedback", {"height_mm": spray.height_mm, "pitch_axis_mrad": spray.pitch_axis_mrad,
                                    "water": spray.water_on, "foam": spray.foam_on, "reached_bits": spray.status},
                        "two axes, no wire actuator IDs; reached bits are NOT per-command completion")
            report.check("outputs_closed", (spray.water_on, spray.foam_on) == (0, 0),
                         (spray.water_on, spray.foam_on), "0/0 for no-action acceptance")
        base, system, link = (streams[name].last for name in ("base", "system", "link"))
        if base and system and link:
            report.check("context", base.boot_id != 0 and
                         (base.boot_id, base.session_id_echo) == (system.boot_id, system.session_id_echo),
                         (base.boot_id, base.session_id_echo, system.boot_id, system.session_id_echo),
                         "matching boot/session; session0 diagnostic-only")
            report.check("stationary", (base.vx_actual_mm_s, base.wz_actual_mrad_s) == (0, 0),
                         (base.vx_actual_mm_s, base.wz_actual_mrad_s), "0/0; not approved mechanical thresholds")
            report.info("safety", {"mode": system.mode, "state": system.state, "fault": hex(system.fault_code),
                                  "safety": base.safety_state, "flags": hex(base.status_flags),
                                  "cmd_age_ms": base.cmd_age_ms, "inhibit": link.motion_inhibited,
                                  "rearm": link.communication_rearm_required},
                        "AUTO_WORK5/RUNNING2/fault0/fresh session/no inhibit required before any command")
            report.check("fault_free", system.fault_code == 0 and not base.status_flags & (1 << 28),
                         (hex(system.fault_code), hex(base.status_flags)), "fault0 / INTERNAL_FAULT bit28 clear")
            blocked = system.fault_code != 0 or (system.mode, system.state) != (5, 2) or link.motion_inhibited
            if blocked:
                report.check("closed_task_gate", spray_diag.get("task_gate") == "false" and
                             spray_diag.get("authorized") == "false",
                             (spray_diag.get("task_gate"), spray_diag.get("authorized")),
                             "false/false under observed safety inhibit")
        if spray_diag.get("calibrated") != "true":
            report.check("unconfigured_fail_closed", spray_diag.get("authorized") == "false",
                         spray_diag.get("authorized"), "false; mechanical bounds must not be guessed")
        print("NOT_TESTED ACK/NACK correlation, fault injection and timeout transitions: no commands sent")
        print("NOT_TESTED real completion, fluid flow, actuator motion; no equivalent spray service/action in current API")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("auto", "ros", "udp"), default="auto")
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 3 <= args.duration <= 120:
        parser.error("duration must be finite and within [3,120] seconds")
    report = Report()
    print("READ_ONLY: no publishers, no service calls, no send/sendto, no node startup or session takeover")
    try:
        drivers = local_drivers() if args.source == "auto" else []
        source = select_source(args.source, drivers)
        if source == "udp":
            raise RuntimeError("direct UDP observation is disabled; use --source ros for read-only observation")
        if args.source == "auto" and source == "ros":
            match_driver_environment(drivers[0]["environment"])
            print("ROS_ENV_MATCHED driver_pid=" + str(drivers[0]["pid"]))
        if args.source == "auto" and source == "udp":
            print("ENV DRIVER_NOT_RUNNING：本机没有base_driver_node；转为真实UDP纯接收，不启动控制驱动")
            print("NOT_TESTED ROS_DRIVER：本次仅检查下位机真实帧，不等价于ROS驱动或双向控制验收")
        if source == "udp":
            print("UDP mode requires unoccupied 192.168.10.2:20001; never uses SO_REUSEADDR")
        else:
            print("ROS_ENV " + json.dumps({key: os.environ.get(key, "default")
                  for key in DISCOVERY_KEYS[:3]}, sort_keys=True))
        (passive_ros if source == "ros" else passive_udp)(args.duration, report)
    except (OSError, ImportError, RuntimeError, ValueError) as error:
        report.check("observer", False, str(error), "real interfaces available; no fallback/mock")
    print("FINAL=" + ("FAIL" if report.failed else "PASS_WITH_WAIVER"))
    print("PHYSICAL_TEST_BLOCKED：本次不提供动作授权；现场流程见50.3")
    return 1 if report.failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
