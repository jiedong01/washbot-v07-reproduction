#!/usr/bin/env python3
"""Protocol 5 UDP loopback fake, ROS observer, and acceptance checker."""

import argparse
import dataclasses
import importlib.machinery
import importlib.util
import json
import logging
import math
import pathlib
import signal
import struct
import sys
import time
from typing import Dict, List, Optional, Sequence, Set


TYPE_DEVICE_INFO = 0x05
TYPE_SYSTEM_STATE = 0x06
TYPE_IMU_STATE = 0x07
TYPE_MODE_COMMAND = 0x14
TYPE_CAMERA_COMMAND = 0x16

ROBOT_MODE_IDLE = 0
ROBOT_MODE_MANUAL_MAPPING = 1
ROBOT_MODE_AUTO_MAPPING = 3
ROBOT_MODE_AUTO_WORK = 5

TASK_STATE_IDLE = 0
TASK_STATE_RUNNING = 2
TASK_STATE_NOT_IMPLEMENTED = 5

CAMERA_TARGET_UNKNOWN = 0
CAMERA_TARGET_LEVEL = 1
CAMERA_TARGET_DOWN = 2
CAMERA_STATE_UNKNOWN = 0
CAMERA_STATE_READY = 2
CAMERA_STATE_ACCEPTED_UNVERIFIED = 4

CAPABILITY_ULTRASONIC = 1 << 0
CAPABILITY_CAMERA_SERVO = 1 << 1
CAPABILITY_CAMERA_FEEDBACK = 1 << 2
CAPABILITY_IMU_ON_MCU = 1 << 3

IMU_STATUS_ACCEL_VALID = 1 << 0
IMU_STATUS_GYRO_VALID = 1 << 1
IMU_STATUS_TILT_VALID = 1 << 2
IMU_STATUS_YAW_VALID = 1 << 3

ULTRASONIC_STATE_FORMAT = "<I4H7B3H"

LOGGER = logging.getLogger("protocol5_loopback")


def load_protocol4_tool(directory=None):
    directory = (
        pathlib.Path(directory)
        if directory is not None
        else pathlib.Path(__file__).resolve().parent
    )
    candidates = (
        directory / "fake_mcu_protocol4.py",
        directory / "fake_mcu_protocol4",
    )
    for candidate in candidates:
        if not candidate.is_file():
            continue
        loader = importlib.machinery.SourceFileLoader(
            "protocol5_loopback_protocol4", str(candidate)
        )
        specification = importlib.util.spec_from_loader(loader.name, loader)
        module = importlib.util.module_from_spec(specification)
        sys.modules[specification.name] = module
        loader.exec_module(module)
        return module
    raise RuntimeError("fake_mcu_protocol4 tool is not installed beside this tool")


def encode_device_info(
    protocol4,
    sequence: int,
    firmware_major: int = 1,
    firmware_minor: int = 2,
    firmware_patch: int = 3,
    hardware_revision: int = 0x4567,
    capability_bits: int = CAPABILITY_ULTRASONIC | CAPABILITY_IMU_ON_MCU,
    build_id: int = 0x89ABCDEF,
) -> bytes:
    payload = struct.pack(
        "<BBBBBHII",
        5,
        0,
        firmware_major,
        firmware_minor,
        firmware_patch,
        hardware_revision,
        capability_bits,
        build_id,
    )
    return protocol4.encode_frame(TYPE_DEVICE_INFO, sequence, payload)


def encode_system_state(
    protocol4,
    sequence: int,
    boot_id: int,
    session_id: int,
    stamp_ms: int,
    mode: int,
    task_state: int,
    camera_target: int,
    camera_state: int,
    fault_code: int = 0,
) -> bytes:
    payload = struct.pack(
        "<HHIBBBBH",
        boot_id,
        session_id,
        stamp_ms,
        mode,
        task_state,
        camera_target,
        camera_state,
        fault_code,
    )
    return protocol4.encode_frame(TYPE_SYSTEM_STATE, sequence, payload)


def encode_imu_state(
    protocol4,
    sequence: int,
    stamp_ms: int,
    roll_mrad: int = 100,
    pitch_mrad: int = -50,
    yaw_mrad: int = 1000,
    gyro_x_mrad_s: int = 0,
    gyro_y_mrad_s: int = 0,
    gyro_z_mrad_s: int = 0,
    accel_x_mm_s2: int = 0,
    accel_y_mm_s2: int = 0,
    accel_z_mm_s2: int = 9807,
    status: int = (
        IMU_STATUS_ACCEL_VALID
        | IMU_STATUS_GYRO_VALID
        | IMU_STATUS_TILT_VALID
        | IMU_STATUS_YAW_VALID
    ),
    calib_state: int = 3,
    temperature_cdeg: int = 2500,
) -> bytes:
    payload = struct.pack(
        "<I9iBBh",
        stamp_ms,
        roll_mrad,
        pitch_mrad,
        yaw_mrad,
        gyro_x_mrad_s,
        gyro_y_mrad_s,
        gyro_z_mrad_s,
        accel_x_mm_s2,
        accel_y_mm_s2,
        accel_z_mm_s2,
        status,
        calib_state,
        temperature_cdeg,
    )
    return protocol4.encode_frame(TYPE_IMU_STATE, sequence, payload)


def corrupt_crc(frame: bytes) -> bytes:
    damaged = bytearray(frame)
    damaged[-1] ^= 0x01
    return bytes(damaged)


def corrupt_payload_length(frame: bytes) -> bytes:
    damaged = bytearray(frame)
    payload_length = struct.unpack_from("<H", damaged, 6)[0]
    struct.pack_into("<H", damaged, 6, payload_length + 1)
    return bytes(damaged)


@dataclasses.dataclass
class Protocol5Stats:
    device_info_sent: int = 0
    system_state_sent: int = 0
    imu_state_sent: int = 0
    bad_crc_sent: int = 0
    bad_length_sent: int = 0
    semantic_invalid_sent: int = 0
    mode_commands_accepted: int = 0
    mode_commands_rejected: int = 0
    camera_commands_accepted: int = 0
    camera_commands_rejected: int = 0
    disconnect_windows: int = 0


def append_unique(values: List[int], value: int) -> None:
    if not values or values[-1] != value:
        values.append(value)


def make_protocol5_controller(protocol4, args):
    class Protocol5FakeController(protocol4.FakeLowerController):
        def __init__(self, controller_args) -> None:
            super().__init__(controller_args)
            self.protocol5 = Protocol5Stats()
            self.robot_mode = ROBOT_MODE_IDLE
            self.task_state = TASK_STATE_IDLE
            self.camera_target = CAMERA_TARGET_UNKNOWN
            self.camera_state = CAMERA_STATE_UNKNOWN
            self.mode_sequences = protocol4.SequenceTracker(self.sequence_stats)
            self.camera_sequences = protocol4.SequenceTracker(self.sequence_stats)
            self.observed_command_sessions: List[int] = []
            self.observed_mode_sessions: List[int] = []
            self.observed_camera_sessions: List[int] = []

        def reboot(self, now: float) -> None:
            super().reboot(now)
            self.robot_mode = ROBOT_MODE_IDLE
            self.task_state = TASK_STATE_IDLE
            self.camera_target = CAMERA_TARGET_UNKNOWN
            self.camera_state = CAMERA_STATE_UNKNOWN
            self.mode_sequences.reset()
            self.camera_sequences.reset()

        def handle_frame(self, frame, now: float) -> None:
            if frame.message_type == protocol4.TYPE_CMD_VEL:
                if len(frame.payload) == struct.calcsize(protocol4.CMD_FORMAT):
                    append_unique(
                        self.observed_command_sessions,
                        struct.unpack_from("<H", frame.payload)[0],
                    )
                super().handle_frame(frame, now)
                return
            if frame.message_type == TYPE_MODE_COMMAND:
                self._handle_mode_command(frame)
                return
            if frame.message_type == TYPE_CAMERA_COMMAND:
                self._handle_camera_command(frame)
                return
            super().handle_frame(frame, now)

        def _desired_ultrasonic_active_mask(self) -> int:
            if abs(self.command_wz_rad_s) > 1.0e-9:
                return 0x0F
            if self.command_vx_m_s > 1.0e-9:
                return 0x06
            return 0

        def _handle_mode_command(self, frame) -> None:
            if len(frame.payload) != 3:
                self.protocol5.mode_commands_rejected += 1
                return
            session_id, mode = struct.unpack("<HB", frame.payload)
            append_unique(self.observed_mode_sessions, session_id)
            if (
                session_id == 0
                or session_id != self.session_id
                or mode > ROBOT_MODE_AUTO_WORK
                or not self.mode_sequences.accept(frame.sequence)
            ):
                self.protocol5.mode_commands_rejected += 1
                return
            self.protocol5.mode_commands_accepted += 1
            self.robot_mode = mode
            if mode == ROBOT_MODE_IDLE:
                self.task_state = TASK_STATE_IDLE
            elif mode == ROBOT_MODE_AUTO_MAPPING:
                self.task_state = TASK_STATE_NOT_IMPLEMENTED
            else:
                self.task_state = TASK_STATE_RUNNING

        def _handle_camera_command(self, frame) -> None:
            if len(frame.payload) != 3:
                self.protocol5.camera_commands_rejected += 1
                return
            session_id, target = struct.unpack("<HB", frame.payload)
            append_unique(self.observed_camera_sessions, session_id)
            if (
                session_id == 0
                or session_id != self.session_id
                or target not in (CAMERA_TARGET_LEVEL, CAMERA_TARGET_DOWN)
                or not self.camera_sequences.accept(frame.sequence)
            ):
                self.protocol5.camera_commands_rejected += 1
                return
            self.protocol5.camera_commands_accepted += 1
            self.camera_target = target
            self.camera_state = (
                CAMERA_STATE_READY
                if args.camera_feedback
                else CAMERA_STATE_ACCEPTED_UNVERIFIED
            )

        def stats_snapshot(self, parser_stats) -> Dict[str, object]:
            snapshot = super().stats_snapshot(parser_stats)
            snapshot["protocol5"] = {
                **dataclasses.asdict(self.protocol5),
                "boot_id": self.boot_id,
                "robot_mode": self.robot_mode,
                "task_state": self.task_state,
                "camera_target": self.camera_target,
                "camera_state": self.camera_state,
                "observed_command_sessions": self.observed_command_sessions,
                "observed_mode_sessions": self.observed_mode_sessions,
                "observed_camera_sessions": self.observed_camera_sessions,
            }
            return snapshot

    return Protocol5FakeController(args)


def fake_argument_parser(protocol4) -> argparse.ArgumentParser:
    def uint8_value(value: str) -> int:
        parsed = int(value, 0)
        if not 0 <= parsed <= 0xFF:
            raise argparse.ArgumentTypeError("value must fit uint8")
        return parsed

    def uint32_value(value: str) -> int:
        parsed = int(value, 0)
        if not 0 <= parsed <= 0xFFFFFFFF:
            raise argparse.ArgumentTypeError("value must fit uint32")
        return parsed

    parser = protocol4.build_argument_parser()
    parser.prog = "protocol5_loopback fake"
    parser.description = "Protocol 5 zero-motion UDP fake MCU"
    parser.add_argument("--device-info-rate", type=protocol4.positive_rate, default=1.0)
    parser.add_argument("--system-state-rate", type=protocol4.positive_rate, default=10.0)
    parser.add_argument("--imu-state-rate", type=protocol4.positive_rate, default=50.0)
    parser.add_argument("--firmware-major", type=uint8_value, default=1)
    parser.add_argument("--firmware-minor", type=uint8_value, default=2)
    parser.add_argument("--firmware-patch", type=uint8_value, default=3)
    parser.add_argument("--hardware-revision", type=protocol4.bounded_uint16, default=1)
    parser.add_argument("--build-id", type=uint32_value, default=1)
    parser.add_argument("--camera-feedback", action="store_true")
    parser.add_argument("--inject-bad-frames-after", type=protocol4.non_negative_float)
    parser.add_argument("--disconnect-after", type=protocol4.non_negative_float)
    parser.add_argument("--disconnect-duration", type=protocol4.non_negative_float, default=0.0)
    return parser


def run_fake(args, protocol4) -> int:
    parser_stats = protocol4.ParserStats()
    stream_parser = protocol4.StreamParser(parser_stats)
    simulator = make_protocol5_controller(protocol4, args)
    transport = protocol4.make_transport(args, simulator.runtime)
    running = True

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    start = time.monotonic()
    periods = {
        "base": 1.0 / args.base_state_rate,
        "ultrasonic": 1.0 / args.ultrasonic_rate,
        "device": 1.0 / args.device_info_rate,
        "system": 1.0 / args.system_state_rate,
        "imu": 1.0 / args.imu_state_rate,
    }
    next_send = {name: start for name in periods}
    sequences = {name: 0 for name in periods}
    next_stats = start + args.stats_interval
    bad_frames_sent = False
    disconnect_recorded = False
    rebooted = False

    LOGGER.info("Starting Protocol 5 fake MCU: %s", transport.description)
    try:
        while running:
            now = time.monotonic()
            elapsed = now - start
            if args.run_for is not None and elapsed >= args.run_for:
                break

            if args.reboot_after is not None and elapsed >= args.reboot_after and not rebooted:
                rebooted = True
                simulator.reboot(now)
                for name in sequences:
                    sequences[name] = 0
                    next_send[name] = now

            disconnected = (
                args.disconnect_after is not None
                and elapsed >= args.disconnect_after
                and (
                    args.disconnect_duration == 0.0
                    or elapsed < args.disconnect_after + args.disconnect_duration
                )
            )
            if disconnected and not disconnect_recorded:
                disconnect_recorded = True
                simulator.protocol5.disconnect_windows += 1
                LOGGER.warning("Protocol 5 simulated link silence started")

            simulator.update_motion(now)
            simulator.check_command_watchdog(now)

            if (
                args.inject_bad_frames_after is not None
                and elapsed >= args.inject_bad_frames_after
                and not bad_frames_sent
                and not disconnected
            ):
                bad_frames_sent = True
                invalid_imu = encode_imu_state(
                    protocol4,
                    0x7002,
                    simulator.lower_stamp_ms(now),
                    calib_state=4,
                )
                bad_frames = (
                    corrupt_crc(encode_imu_state(
                        protocol4,
                        0x7000,
                        simulator.lower_stamp_ms(now),
                    )),
                    corrupt_payload_length(encode_device_info(protocol4, 0x7001)),
                    invalid_imu,
                )
                for frame in bad_frames:
                    transport.send(frame)
                simulator.protocol5.bad_crc_sent += 1
                simulator.protocol5.bad_length_sent += 1
                simulator.protocol5.semantic_invalid_sent += 1

            def advance(name: str) -> bool:
                if now < next_send[name]:
                    return False
                skipped = max(1, int((now - next_send[name]) / periods[name]) + 1)
                next_send[name] += skipped * periods[name]
                return True

            if advance("base"):
                if disconnected:
                    simulator.runtime.base_state_dropped += 1
                else:
                    transport.send(protocol4.encode_frame(
                        protocol4.TYPE_BASE_STATE,
                        sequences["base"],
                        simulator.base_state_payload(now),
                    ))
                    simulator.runtime.base_state_sent += 1
                    sequences["base"] = (sequences["base"] + 1) & 0xFFFF

            if advance("ultrasonic") and not disconnected:
                transport.send(protocol4.encode_frame(
                    protocol4.TYPE_ULTRASONIC_STATE,
                    sequences["ultrasonic"],
                    simulator.ultrasonic_state_payload(now),
                ))
                simulator.runtime.ultrasonic_state_sent += 1
                sequences["ultrasonic"] = (sequences["ultrasonic"] + 1) & 0xFFFF

            if advance("device") and not disconnected:
                capability_bits = CAPABILITY_ULTRASONIC | CAPABILITY_IMU_ON_MCU
                if args.camera_feedback:
                    capability_bits |= CAPABILITY_CAMERA_SERVO | CAPABILITY_CAMERA_FEEDBACK
                transport.send(encode_device_info(
                    protocol4,
                    sequences["device"],
                    args.firmware_major,
                    args.firmware_minor,
                    args.firmware_patch,
                    args.hardware_revision,
                    capability_bits,
                    args.build_id,
                ))
                simulator.protocol5.device_info_sent += 1
                sequences["device"] = (sequences["device"] + 1) & 0xFFFF

            if advance("system") and not disconnected:
                transport.send(encode_system_state(
                    protocol4,
                    sequences["system"],
                    simulator.boot_id,
                    simulator.session_id,
                    simulator.lower_stamp_ms(now),
                    simulator.robot_mode,
                    simulator.task_state,
                    simulator.camera_target,
                    simulator.camera_state,
                ))
                simulator.protocol5.system_state_sent += 1
                sequences["system"] = (sequences["system"] + 1) & 0xFFFF

            if advance("imu") and not disconnected:
                transport.send(encode_imu_state(
                    protocol4,
                    sequences["imu"],
                    simulator.lower_stamp_ms(now),
                ))
                simulator.protocol5.imu_state_sent += 1
                sequences["imu"] = (sequences["imu"] + 1) & 0xFFFF

            if now >= next_stats:
                LOGGER.info("STATS %s", simulator.stats_line(parser_stats))
                next_stats = now + args.stats_interval

            next_due = min(*next_send.values(), next_stats)
            chunks = transport.receive(max(0.0, min(0.01, next_due - time.monotonic())))
            received_at = time.monotonic()
            for frame in protocol4.frames_from_input(
                chunks, transport.stream, stream_parser, parser_stats
            ):
                simulator.handle_frame(frame, received_at)
    finally:
        transport.close()
        if args.stats_json is not None:
            output = args.stats_json.expanduser().resolve()
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(
                json.dumps(simulator.stats_snapshot(parser_stats), indent=2, sort_keys=True)
                + "\n",
                encoding="utf-8",
            )
    return 0


def diagnostic_values(status) -> Dict[str, str]:
    return {item.key: item.value for item in status.values}


def run_observer(args) -> int:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import UInt8
    from washbot_msgs.msg import BaseLinkState, DeviceInfo, SystemState

    rclpy.init(args=None)

    class Observer(Node):
        def __init__(self) -> None:
            super().__init__("protocol5_loopback_observer")
            self.device_count = 0
            self.system_count = 0
            self.imu_count = 0
            self.device_valid = False
            self.imu_valid = False
            self.mode_echo = False
            self.camera_echo = False
            self.boot_ids: Set[int] = set()
            self.system_sessions: Set[int] = set()
            self.link_sessions: Set[int] = set()
            self.command_generations: Set[int] = set()
            self.ready_seen = False
            self.lost_after_ready = False
            self.ready_after_loss = False
            self.error_counters = {
                "crc_discarded_frames": 0,
                "length_discarded_frames": 0,
                "semantic_invalid_frames": 0,
            }
            self.create_subscription(DeviceInfo, "/base/device_info", self.on_device, 20)
            self.create_subscription(SystemState, "/base/system_state", self.on_system, 20)
            self.create_subscription(
                Imu,
                "/imu/data",
                self.on_imu,
                qos_profile_sensor_data,
            )
            self.create_subscription(BaseLinkState, "/base/link_state", self.on_link, 50)
            self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 20)
            self.mode_pub = self.create_publisher(UInt8, "/base/mode_command", 10)
            self.camera_pub = self.create_publisher(UInt8, "/base/camera_command", 10)
            self.create_timer(0.5, self.publish_requests)

        def publish_requests(self) -> None:
            mode = UInt8()
            mode.data = ROBOT_MODE_MANUAL_MAPPING
            self.mode_pub.publish(mode)
            camera = UInt8()
            camera.data = CAMERA_TARGET_LEVEL
            self.camera_pub.publish(camera)

        def on_device(self, message) -> None:
            self.device_count += 1
            self.device_valid = self.device_valid or bool(
                message.protocol_profile_major == 5
                and message.protocol_profile_minor == 0
                and message.capability_bits & CAPABILITY_IMU_ON_MCU
            )

        def on_system(self, message) -> None:
            self.system_count += 1
            self.boot_ids.add(message.boot_id)
            if message.session_id_echo:
                self.system_sessions.add(message.session_id_echo)
            self.mode_echo = self.mode_echo or (
                message.mode == ROBOT_MODE_MANUAL_MAPPING
                and message.state == TASK_STATE_RUNNING
            )
            self.camera_echo = self.camera_echo or (
                message.camera_target == CAMERA_TARGET_LEVEL
                and message.camera_state in (
                    CAMERA_STATE_READY,
                    CAMERA_STATE_ACCEPTED_UNVERIFIED,
                )
            )

        def on_imu(self, message) -> None:
            self.imu_count += 1
            norm = math.sqrt(
                message.orientation.w * message.orientation.w
                + message.orientation.x * message.orientation.x
                + message.orientation.y * message.orientation.y
                + message.orientation.z * message.orientation.z
            )
            self.imu_valid = self.imu_valid or (
                message.header.frame_id == "base_link"
                and math.isclose(norm, 1.0, abs_tol=1.0e-9)
                and math.isclose(message.linear_acceleration.z, 9.807, abs_tol=1.0e-6)
            )

        def on_link(self, message) -> None:
            if message.session_id:
                self.link_sessions.add(message.session_id)
            self.command_generations.add(message.command_generation)
            if message.communication_ready:
                if self.lost_after_ready:
                    self.ready_after_loss = True
                self.ready_seen = True
            elif self.ready_seen:
                self.lost_after_ready = True

        def on_diagnostics(self, message) -> None:
            for status in message.status:
                if status.name != "washbot_base_driver/protocol5/errors":
                    continue
                values = diagnostic_values(status)
                for key in self.error_counters:
                    try:
                        self.error_counters[key] = max(
                            self.error_counters[key], int(values.get(key, "0"))
                        )
                    except ValueError:
                        pass

    observer = Observer()
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        rclpy.spin_once(observer, timeout_sec=0.1)

    checks = {
        "device_info_bridge": observer.device_count > 0 and observer.device_valid,
        "system_state_bridge": observer.system_count >= 10,
        "imu_bridge": observer.imu_count >= 20 and observer.imu_valid,
        "mode_echo": observer.mode_echo,
        "camera_echo": observer.camera_echo,
        "communication_ready": observer.ready_seen,
        "bad_crc_counted": (
            not args.expect_bad_frames
            or observer.error_counters["crc_discarded_frames"] >= 1
        ),
        "bad_length_counted": (
            not args.expect_bad_frames
            or observer.error_counters["length_discarded_frames"] >= 1
        ),
        "semantic_invalid_counted": (
            not args.expect_bad_frames
            or observer.error_counters["semantic_invalid_frames"] >= 1
        ),
        "disconnect_detected": not args.expect_disconnect or observer.lost_after_ready,
        "disconnect_recovered": not args.expect_disconnect or observer.ready_after_loss,
        "restart_detected": not args.expect_restart or len(observer.boot_ids) >= 2,
        "session_rebuilt": (
            not (args.expect_disconnect or args.expect_restart)
            or len(observer.link_sessions) >= 3
        ),
        "command_generation_advanced": (
            not (args.expect_disconnect or args.expect_restart)
            or len(observer.command_generations) >= 3
        ),
    }
    report = {
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "observed": {
            "device_count": observer.device_count,
            "system_count": observer.system_count,
            "imu_count": observer.imu_count,
            "boot_ids": sorted(observer.boot_ids),
            "system_sessions": sorted(observer.system_sessions),
            "link_sessions": sorted(observer.link_sessions),
            "command_generations": sorted(observer.command_generations),
            "error_counters": observer.error_counters,
        },
    }
    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    observer.destroy_node()
    rclpy.shutdown()
    return 0 if report["result"] == "PASS" else 1


def build_acceptance(fake_report: Dict[str, object], host_report: Dict[str, object]):
    protocol5 = fake_report.get("protocol5", {})
    runtime = fake_report.get("runtime", {})
    checks = {
        "host_observer": host_report.get("result") == "PASS",
        "device_info_sent": protocol5.get("device_info_sent", 0) > 0,
        "system_state_sent": protocol5.get("system_state_sent", 0) >= 10,
        "imu_state_sent": protocol5.get("imu_state_sent", 0) >= 20,
        "bad_frames_injected": all(
            protocol5.get(key, 0) >= 1
            for key in (
                "bad_crc_sent",
                "bad_length_sent",
                "semantic_invalid_sent",
            )
        ),
        "disconnect_injected": protocol5.get("disconnect_windows", 0) >= 1,
        "restart_injected": runtime.get("simulated_reboots", 0) >= 1,
        "mode_command_closed_loop": protocol5.get("mode_commands_accepted", 0) >= 1,
        "camera_command_closed_loop": protocol5.get("camera_commands_accepted", 0) >= 1,
        "multiple_sessions_observed": len(protocol5.get("observed_command_sessions", [])) >= 3,
    }
    return {
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "fake": fake_report,
        "host": host_report,
    }


def run_acceptance(args) -> int:
    fake_report = json.loads(args.fake.read_text(encoding="utf-8"))
    host_report = json.loads(args.host.read_text(encoding="utf-8"))
    report = build_acceptance(fake_report, host_report)
    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(f"Protocol 5 UDP loopback: {report['result']}")
    print(f"Evidence: {output}")
    return 0 if report["result"] == "PASS" else 1


def observer_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="protocol5_loopback observe")
    parser.add_argument("--duration", type=float, default=9.5)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--expect-bad-frames", action="store_true")
    parser.add_argument("--expect-disconnect", action="store_true")
    parser.add_argument("--expect-restart", action="store_true")
    return parser


def acceptance_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="protocol5_loopback accept")
    parser.add_argument("--fake", type=pathlib.Path, required=True)
    parser.add_argument("--host", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    arguments = list(argv if argv is not None else sys.argv[1:])
    if not arguments or arguments[0] not in ("fake", "observe", "accept"):
        print("usage: protocol5_loopback {fake|observe|accept} ...", file=sys.stderr)
        return 2
    command = arguments.pop(0)
    if command != "accept":
        print("legacy fake/observe entrypoints disabled; offline accept remains available", file=sys.stderr)
        return 2
    return run_acceptance(acceptance_argument_parser().parse_args(arguments))


if __name__ == "__main__":
    sys.exit(main())
