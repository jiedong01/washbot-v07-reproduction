#!/usr/bin/env python3
"""Loopback-safe user-space UDP fault proxy for Protocol 4.4 tests."""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import heapq
import ipaddress
import json
import pathlib
import re
import select
import signal
import socket
import struct
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple


HEAD = b"\xAA\x55"
VERSION = 0x01
TYPE_CMD_VEL = 0x01
PCAP_LINKTYPE_USER0 = 147


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def valid_protocol_frame(packet: bytes) -> bool:
    if len(packet) < 10 or packet[:2] != HEAD:
        return False
    payload_length = struct.unpack_from("<H", packet, 6)[0]
    if len(packet) != 10 + payload_length:
        return False
    return struct.unpack_from("<H", packet, len(packet) - 2)[0] == crc16_modbus(
        packet[:-2]
    )


def encode_test_cmd(sequence: int = 1, session_id: int = 0x1234) -> bytes:
    payload = struct.pack("<HhhHBB", session_id, 0, 0, 100, 0, 0x05)
    body = HEAD + struct.pack("<BBHH", VERSION, TYPE_CMD_VEL, sequence, len(payload))
    body += payload
    return body + struct.pack("<H", crc16_modbus(body))


@dataclasses.dataclass(frozen=True)
class ScheduledDatagram:
    due: float
    data: bytes


@dataclasses.dataclass(frozen=True)
class FaultConfig:
    drop_every: int = 0
    delay_ms: float = 0.0
    duplicate_every: int = 0
    reorder_every: int = 0
    corrupt_crc_every: int = 0
    wrong_version_every: int = 0
    wrong_session_every: int = 0


class FaultEngine:
    """Apply deterministic faults independently in each traffic direction."""

    def __init__(self, config: FaultConfig) -> None:
        self.config = config
        self.packet_counts: Dict[str, int] = {}
        self.actions: Dict[str, int] = {
            "dropped": 0,
            "delayed": 0,
            "duplicated": 0,
            "reordered": 0,
            "crc_corrupted": 0,
            "wrong_version": 0,
            "wrong_session": 0,
        }
        self._held: Dict[str, ScheduledDatagram] = {}

    @staticmethod
    def _matches(count: int, every: int) -> bool:
        return every > 0 and count % every == 0

    def _mutate(self, packet: bytes, count: int, direction: str) -> bytes:
        data = bytearray(packet)
        if (
            self._matches(count, self.config.wrong_version_every)
            and len(data) >= 10
            and data[:2] == HEAD
        ):
            data[2] = 0x44
            data[-2:] = struct.pack("<H", crc16_modbus(data[:-2]))
            self.actions["wrong_version"] += 1
        if (
            direction == "host_to_lower"
            and self._matches(count, self.config.wrong_session_every)
            and len(data) >= 20
            and data[:2] == HEAD
            and data[3] == TYPE_CMD_VEL
        ):
            session_id = struct.unpack_from("<H", data, 8)[0]
            struct.pack_into("<H", data, 8, (session_id ^ 0xFFFF) or 1)
            data[-2:] = struct.pack("<H", crc16_modbus(data[:-2]))
            self.actions["wrong_session"] += 1
        if self._matches(count, self.config.corrupt_crc_every) and len(data) >= 2:
            data[-1] ^= 0x01
            self.actions["crc_corrupted"] += 1
        return bytes(data)

    def process(self, direction: str, packet: bytes, now: float) -> List[ScheduledDatagram]:
        count = self.packet_counts.get(direction, 0) + 1
        self.packet_counts[direction] = count
        if self._matches(count, self.config.drop_every):
            self.actions["dropped"] += 1
            return []

        data = self._mutate(packet, count, direction)
        due = now + self.config.delay_ms / 1000.0
        if self.config.delay_ms > 0.0:
            self.actions["delayed"] += 1
        current = ScheduledDatagram(due, data)
        output: List[ScheduledDatagram] = []
        held = self._held.pop(direction, None)
        if held is not None:
            output.extend((current, held))
            self.actions["reordered"] += 2
        elif self._matches(count, self.config.reorder_every):
            self._held[direction] = current
            return []
        else:
            output.append(current)

        if self._matches(count, self.config.duplicate_every):
            output.append(current)
            self.actions["duplicated"] += 1
        return output

    def flush(self) -> List[Tuple[str, ScheduledDatagram]]:
        held = list(self._held.items())
        self._held.clear()
        return held


class PcapWriter:
    """Write Protocol datagrams as DLT_USER0 records with a direction byte."""

    def __init__(self, path: pathlib.Path) -> None:
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = path.open("wb")
        self._stream.write(
            struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, PCAP_LINKTYPE_USER0)
        )
        self.records = 0

    def write(self, direction: str, packet: bytes, timestamp: Optional[float] = None) -> None:
        stamp = time.time() if timestamp is None else timestamp
        seconds = int(stamp)
        micros = int((stamp - seconds) * 1_000_000)
        prefix = b"H" if direction == "host_to_lower" else b"L"
        record = prefix + packet
        self._stream.write(struct.pack("<IIII", seconds, micros, len(record), len(record)))
        self._stream.write(record)
        self.records += 1

    def close(self) -> None:
        self._stream.close()


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def content_hash(report: Dict[str, object]) -> str:
    payload = dict(report)
    payload.pop("content_sha256", None)
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def write_report(report: Dict[str, object], output: Optional[pathlib.Path]) -> None:
    report["content_sha256"] = content_hash(report)
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    print(rendered, end="")
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")


def self_test(args: argparse.Namespace) -> int:
    packet = encode_test_cmd()
    scenarios: Dict[str, Dict[str, object]] = {}

    dropped = FaultEngine(FaultConfig(drop_every=1))
    scenarios["packet_loss"] = {
        "pass": dropped.process("host_to_lower", packet, 1.0) == [],
        "reason": "proxy_drop_rule",
    }
    delayed = FaultEngine(FaultConfig(delay_ms=25.0))
    delayed_output = delayed.process("host_to_lower", packet, 1.0)
    scenarios["packet_delay"] = {
        "pass": len(delayed_output) == 1 and delayed_output[0].due >= 1.025,
        "reason": "proxy_delay_rule",
    }
    duplicated = FaultEngine(FaultConfig(duplicate_every=1))
    scenarios["packet_duplicate"] = {
        "pass": len(duplicated.process("host_to_lower", packet, 1.0)) == 2,
        "reason": "proxy_duplicate_rule",
    }
    reordered = FaultEngine(FaultConfig(reorder_every=2))
    first = encode_test_cmd(1)
    second = encode_test_cmd(2)
    third = encode_test_cmd(3)
    reorder_output = []
    reorder_output.extend(reordered.process("host_to_lower", first, 1.0))
    reorder_output.extend(reordered.process("host_to_lower", second, 1.1))
    reorder_output.extend(reordered.process("host_to_lower", third, 1.2))
    reorder_sequences = [struct.unpack_from("<H", item.data, 4)[0] for item in reorder_output]
    scenarios["packet_reorder"] = {
        "pass": reorder_sequences == [1, 3, 2],
        "reason": "proxy_reorder_rule",
    }
    corrupt = FaultEngine(FaultConfig(corrupt_crc_every=1))
    corrupt_packet = corrupt.process("host_to_lower", packet, 1.0)[0].data
    scenarios["crc_corruption"] = {
        "pass": not valid_protocol_frame(corrupt_packet),
        "reason": "proxy_crc_corruption",
    }
    wrong_version = FaultEngine(FaultConfig(wrong_version_every=1))
    version_packet = wrong_version.process("host_to_lower", packet, 1.0)[0].data
    scenarios["wrong_version"] = {
        "pass": version_packet[2] == 0x44 and valid_protocol_frame(version_packet),
        "reason": "proxy_wrong_version",
    }
    wrong_session = FaultEngine(FaultConfig(wrong_session_every=1))
    session_packet = wrong_session.process("host_to_lower", packet, 1.0)[0].data
    scenarios["wrong_session"] = {
        "pass": session_packet[8:10] != packet[8:10] and valid_protocol_frame(session_packet),
        "reason": "proxy_wrong_session",
    }

    pcap_metadata: Dict[str, object] = {
        "present": False,
        "link_type": "DLT_USER0",
        "record_prefix": "H=host_to_lower,L=lower_to_host",
    }
    if args.pcap is not None:
        writer = PcapWriter(args.pcap)
        writer.write("host_to_lower", packet, 1.0)
        writer.write("lower_to_host", encode_test_cmd(2), 1.1)
        writer.close()
        pcap_metadata.update(
            {
                "present": True,
                "path": str(args.pcap),
                "records": writer.records,
                "sha256": sha256_file(args.pcap),
            }
        )

    passed = all(bool(item["pass"]) for item in scenarios.values())
    reasons = [str(item["reason"]) for item in scenarios.values()]
    passed = passed and len(reasons) == len(set(reasons))
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.network-fault-proxy.v1",
        "result": "PASS" if passed else "FAIL",
        "software_git_sha": args.software_git_sha,
        "software_worktree_dirty": args.software_worktree_dirty == "true",
        "real_hardware": False,
        "real_motion": False,
        "loopback_only": True,
        "network_configuration_modified": False,
        "parameters": dataclasses.asdict(FaultConfig()),
        "scenarios": scenarios,
        "pcap": pcap_metadata,
    }
    write_report(report, args.output)
    return 0 if passed else 1


def loopback_address(value: str) -> bool:
    try:
        return ipaddress.ip_address(value).is_loopback
    except ValueError:
        return False


def validate_scope(args: argparse.Namespace, parser: argparse.ArgumentParser) -> None:
    addresses = (
        args.host_listen_ip,
        args.lower_listen_ip,
        args.host_target_ip,
        args.lower_target_ip,
    )
    if not args.allow_isolated_interface and not all(map(loopback_address, addresses)):
        parser.error("non-loopback endpoints require --allow-isolated-interface")


def run_proxy(args: argparse.Namespace) -> int:
    config = FaultConfig(
        drop_every=args.drop_every,
        delay_ms=args.delay_ms,
        duplicate_every=args.duplicate_every,
        reorder_every=args.reorder_every,
        corrupt_crc_every=args.corrupt_crc_every,
        wrong_version_every=args.wrong_version_every,
        wrong_session_every=args.wrong_session_every,
    )
    engine = FaultEngine(config)
    host_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    lower_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host_socket.bind((args.host_listen_ip, args.host_listen_port))
    lower_socket.bind((args.lower_listen_ip, args.lower_listen_port))
    host_socket.setblocking(False)
    lower_socket.setblocking(False)
    running = True
    queue: List[Tuple[float, int, socket.socket, Tuple[str, int], str, bytes]] = []
    queue_index = 0
    writer = PcapWriter(args.pcap) if args.pcap is not None else None

    def stop(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    started = time.monotonic()
    try:
        while running:
            now = time.monotonic()
            if args.run_for is not None and now - started >= args.run_for:
                break
            while queue and queue[0][0] <= now:
                _, _, output_socket, target, direction, data = heapq.heappop(queue)
                output_socket.sendto(data, target)
                if writer is not None:
                    writer.write(direction, data)
            timeout = 0.05
            if queue:
                timeout = max(0.0, min(timeout, queue[0][0] - now))
            readable, _, _ = select.select([host_socket, lower_socket], [], [], timeout)
            for input_socket in readable:
                packet, _peer = input_socket.recvfrom(65535)
                if input_socket is host_socket:
                    direction = "host_to_lower"
                    output_socket = lower_socket
                    target = (args.lower_target_ip, args.lower_target_port)
                else:
                    direction = "lower_to_host"
                    output_socket = host_socket
                    target = (args.host_target_ip, args.host_target_port)
                for scheduled in engine.process(direction, packet, time.monotonic()):
                    queue_index += 1
                    heapq.heappush(
                        queue,
                        (
                            scheduled.due,
                            queue_index,
                            output_socket,
                            target,
                            direction,
                            scheduled.data,
                        ),
                    )
    finally:
        for direction, scheduled in engine.flush():
            output_socket = lower_socket if direction == "host_to_lower" else host_socket
            target = (
                (args.lower_target_ip, args.lower_target_port)
                if direction == "host_to_lower"
                else (args.host_target_ip, args.host_target_port)
            )
            output_socket.sendto(scheduled.data, target)
        host_socket.close()
        lower_socket.close()
        if writer is not None:
            writer.close()

    pcap_metadata: Dict[str, object] = {"present": writer is not None}
    if writer is not None:
        pcap_metadata.update(
            {
                "path": str(args.pcap),
                "records": writer.records,
                "sha256": sha256_file(args.pcap),
                "link_type": "DLT_USER0",
            }
        )
    report: Dict[str, object] = {
        "schema": "washbot.protocol44.network-fault-proxy.v1",
        "result": "RECORDED",
        "software_git_sha": args.software_git_sha,
        "software_worktree_dirty": args.software_worktree_dirty == "true",
        "real_hardware": False,
        "real_motion": False,
        "loopback_only": not args.allow_isolated_interface,
        "network_configuration_modified": False,
        "parameters": dataclasses.asdict(config),
        "packet_counts": engine.packet_counts,
        "actions": engine.actions,
        "pcap": pcap_metadata,
    }
    write_report(report, args.output)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--host-listen-ip", default="127.0.0.1")
    parser.add_argument("--host-listen-port", type=int, default=25441)
    parser.add_argument("--lower-listen-ip", default="127.0.0.1")
    parser.add_argument("--lower-listen-port", type=int, default=25442)
    parser.add_argument("--host-target-ip", default="127.0.0.1")
    parser.add_argument("--host-target-port", type=int, default=25443)
    parser.add_argument("--lower-target-ip", default="127.0.0.1")
    parser.add_argument("--lower-target-port", type=int, default=25444)
    parser.add_argument("--drop-every", type=int, default=0)
    parser.add_argument("--delay-ms", type=float, default=0.0)
    parser.add_argument("--duplicate-every", type=int, default=0)
    parser.add_argument("--reorder-every", type=int, default=0)
    parser.add_argument("--corrupt-crc-every", type=int, default=0)
    parser.add_argument("--wrong-version-every", type=int, default=0)
    parser.add_argument("--wrong-session-every", type=int, default=0)
    parser.add_argument("--run-for", type=float)
    parser.add_argument("--allow-isolated-interface", action="store_true")
    parser.add_argument("--pcap", type=pathlib.Path)
    parser.add_argument("--output", type=pathlib.Path)
    parser.add_argument("--software-git-sha", default="unknown")
    parser.add_argument(
        "--software-worktree-dirty", choices=("true", "false"), default="true"
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.self_test:
        parser.error("legacy packet forwarding is disabled; only the offline --self-test remains")
    if any(
        value < 0
        for value in (
            args.drop_every,
            args.delay_ms,
            args.duplicate_every,
            args.reorder_every,
            args.corrupt_crc_every,
            args.wrong_version_every,
            args.wrong_session_every,
        )
    ):
        parser.error("fault intervals and delay must be non-negative")
    if args.software_git_sha != "unknown" and not re.fullmatch(
        r"[0-9a-fA-F]{40}", args.software_git_sha
    ):
        parser.error("--software-git-sha must be a 40-digit SHA")
    validate_scope(args, parser)
    return self_test(args) if args.self_test else run_proxy(args)


if __name__ == "__main__":
    sys.exit(main())
