"""Loopback-only transport for the test heading model.

This is not a complete firmware simulator. MODE startup and plan delay are
approximations; CAN, actual RTOS scheduling and MCU fault recovery are not
represented. GET_PARAM exposes only a fixed synthetic subset of defaults; it
does not model Flash persistence, SET_PARAM or the shared transaction cache. No serial transport or non-loopback UDP address is supported.
"""

import argparse
from collections import OrderedDict, deque
from dataclasses import dataclass
import ipaddress
import math
import select
import socket
import struct
import threading
import time
from typing import Optional

from protocol5_heading_model import HeadingModel, _crc16, _newer


@dataclass(frozen=True)
class FaultSchedule:
    bad_frames_at: Optional[float] = None
    reboot_at: Optional[float] = None
    imu_loss_at: Optional[float] = None
    disconnect_at: Optional[float] = None
    disconnect_duration: float = 0.0
    trace_only_at: Optional[float] = None
    feedback_freeze_at: Optional[float] = None
    feedback_delay_at: Optional[float] = None
    feedback_delay_s: float = 0.0
    system_delay_at: Optional[float] = None
    system_delay_s: float = 0.0
    ultrasonic_delay_at: Optional[float] = None
    ultrasonic_delay_s: float = 0.0
    imu_delay_at: Optional[float] = None
    imu_delay_s: float = 0.0

    def __post_init__(self):
        for value in (self.bad_frames_at, self.reboot_at, self.imu_loss_at,
                      self.disconnect_at, self.disconnect_duration, self.trace_only_at,
                      self.feedback_freeze_at, self.feedback_delay_at, self.feedback_delay_s,
                      self.system_delay_at, self.system_delay_s,
                      self.ultrasonic_delay_at, self.ultrasonic_delay_s,
                      self.imu_delay_at, self.imu_delay_s):
            if value is not None and (not math.isfinite(value) or value < 0):
                raise ValueError("fault times must be finite and nonnegative")
        if self.disconnect_at is not None and self.disconnect_duration <= 0:
            raise ValueError("disconnect duration must be positive")
        if ((self.feedback_delay_at is None) != (self.feedback_delay_s == 0)):
            raise ValueError("feedback delay requires a start time and positive duration")
        if ((self.system_delay_at is None) != (self.system_delay_s == 0)):
            raise ValueError("system delay requires a start time and positive duration")
        if ((self.ultrasonic_delay_at is None) != (self.ultrasonic_delay_s == 0)):
            raise ValueError("ultrasonic delay requires a start time and positive duration")
        if ((self.imu_delay_at is None) != (self.imu_delay_s == 0)):
            raise ValueError("IMU delay requires a start time and positive duration")


def encode_frame(kind, sequence, payload):
    head = struct.pack("<2sBBHH", b"\xaa\x55", 1, kind, sequence, len(payload))
    data = head + payload
    return data + struct.pack("<H", _crc16(data))


def _valid_frame(data):
    if len(data) < 10 or data[:3] != b"\xaa\x55\x01":
        return False
    length = struct.unpack_from("<H", data, 6)[0]
    return len(data) == length + 10 and _crc16(data[:-2]) == struct.unpack_from("<H", data, len(data) - 2)[0]


def _loopback_address(address):
    ip, port = address
    try:
        valid_ip = ipaddress.IPv4Address(ip).is_loopback
    except ipaddress.AddressValueError as error:
        raise ValueError("numeric IPv4 loopback address required") from error
    if not valid_ip or not 0 <= port <= 65535:
        raise ValueError("only IPv4 loopback endpoints are permitted")
    return ip, port


class HeadingUdpPeer:
    def __init__(self, listen, host, profile, plan_delay_s=0.01, faults=None):
        listen = _loopback_address(listen)
        self.host = _loopback_address(host)
        if self.host[1] == 0:
            raise ValueError("host port must be nonzero")
        self.profile = profile
        self.model = HeadingModel(profile, plan_delay_s=plan_delay_s)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(listen)
        self.address = self._socket.getsockname()
        self.boot_id = 1
        self._boot_started = 0.0
        self.faults = faults or FaultSchedule()
        self.fault_counts = {name: 0 for name in ("bad_crc", "bad_length", "trace", "reboot", "imu_loss")}
        self._stop = threading.Event()
        self._sequences = {kind: 0 for kind in (2, 3, 5, 6, 7, 0x11, 0x70, 0x7E, 0x7F)}
        self._mode_seq = None
        self._mode_request = None
        self._mode_ready_at = None
        self._origin = None
        self._last_base_frame = None
        self._delayed_base = deque(maxlen=256)
        self._delayed_system = deque(maxlen=256)
        self._delayed_ultrasonic = deque(maxlen=256)
        self._delayed_imu = deque(maxlen=256)
        # Fixed test values are not a statement about a real device's Flash.
        self._parameters = {0x0007: 750, 0x0011: 70, 0x0012: 150,
                            0x0013: 400, 0x0014: 100, 0x001E: 2}
        self._get_param_session = 0
        self._get_param_sequence = None
        self._get_param_cache = OrderedDict()

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()

    def stop(self):
        self._stop.set()

    def close(self):
        self._socket.close()

    def reboot(self, elapsed=0.0):
        """Approximate MCU reboot while the independently powered IMU stays on."""
        yaw = self.model.yaw_rad
        self.model = HeadingModel(self.profile, plan_delay_s=self.model.plan_delay_s)
        self.model.yaw_rad = yaw
        self.boot_id = ((self.boot_id + 1) & 0xFFFF) or 1
        self._boot_started = elapsed
        self._sequences = dict.fromkeys(self._sequences, 0)
        self._mode_seq, self._mode_request, self._mode_ready_at = None, None, None
        self._last_base_frame = None
        # Queued pre-reboot frames may still arrive late and must not be treated
        # as post-reboot evidence by the host.
        self._get_param_session = 0
        self._get_param_sequence = None
        self._get_param_cache.clear()

    def _frame(self, kind, payload):
        sequence = self._sequences[kind]
        self._sequences[kind] = (sequence + 1) & 0xFFFF
        return encode_frame(kind, sequence, payload)

    def _handle_mode(self, data, now):
        if len(data) != 13:
            return
        sequence = struct.unpack_from("<H", data, 4)[0]
        session, mode = struct.unpack_from("<HB", data, 8)
        request = (session, mode)
        if self._mode_request and self._mode_request[0] != self.model.session_id:
            self._mode_seq, self._mode_request = None, None
        detail = mode
        if not self.model.session_id:
            result = 3
        elif session != self.model.session_id:
            result = 4
        elif self._mode_seq == sequence:
            result = 0 if self._mode_request == request else 0x0E
            if result:
                detail = 0
        elif self._mode_seq is not None and not _newer(sequence, self._mode_seq):
            result = 5
        elif self.model.fault_code:
            result = 0x0B
            detail = self.model.fault_code
        elif not self.model.request_mode(session, mode):
            result = 6
        else:
            result = 0
            self._mode_seq, self._mode_request = sequence, request
            if self.model.task_state == 1:
                self._mode_ready_at = now + 0.1
        kind = 0x7E if result == 0 else 0x7F
        context = session if result not in (3, 0x0E) else 0
        self._socket.sendto(self._frame(kind, struct.pack("<BBHHH", 0x14, result, sequence, context, detail)), self.host)

    def _handle_get_parameter(self, data, now):
        if len(data) != 14:
            return
        sequence = struct.unpack_from("<H", data, 4)[0]
        transaction, parameter = struct.unpack_from("<HH", data, 8)
        session = self.model.session_id
        if session != self._get_param_session:
            self._get_param_session = session
            self._get_param_sequence = None
            self._get_param_cache.clear()
        # The firmware replays completed cached responses for at most 2 s and
        # keeps 32 slots. This model only shares slots across GET requests.
        for cached_sequence, cached in list(self._get_param_cache.items()):
            if now - cached[2] > 2.0:
                del self._get_param_cache[cached_sequence]
        cached = self._get_param_cache.get(sequence)
        detail, context, report = 0, 0, None
        if cached is not None:
            if cached[:2] == (transaction, parameter):
                result, context, detail, report = 0, transaction, parameter, cached[3]
            else:
                result = 0x0E
        elif not session:
            result = 3
        elif not transaction or transaction != (session ^ sequence):
            result = 4
        elif any(item[0] == transaction for item in self._get_param_cache.values()):
            result, context = 2, transaction
        elif parameter not in self._parameters:
            result, context, detail = 2, transaction, 2
        elif self._get_param_sequence is not None and not _newer(sequence, self._get_param_sequence):
            result, context = 5, transaction
        else:
            result, context, detail = 0, transaction, parameter
            report = self._parameters[parameter]
            self._get_param_sequence = sequence
            self._get_param_cache[sequence] = (transaction, parameter, now, report)
            if len(self._get_param_cache) > 32:
                self._get_param_cache.popitem(last=False)
        kind = 0x7E if result == 0 else 0x7F
        self._socket.sendto(self._frame(kind, struct.pack(
            "<BBHHH", 0x13, result, sequence, context, detail)), self.host)
        if report is not None:
            self._socket.sendto(self._frame(0x11, struct.pack(
                "<HHBBI", transaction, parameter, 1, 0, report)), self.host)

    def _sensor_payloads(self, elapsed):
        model = self.model
        stamp = round(max(0.0, elapsed - self._boot_started) * 1000) & 0xFFFFFFFF
        age = 0xFFFF if model.last_accepted_at is None else min(0xFFFF, max(0, round((elapsed - model.last_accepted_at) * 1000)))
        vx = round(model.actual_vx_m_s * 1000)
        wz = round(model.actual_wz_rad_s * 1000)
        left = round((model.actual_vx_m_s - 0.5782 * model.actual_wz_rad_s / 2.0) * 1000)
        right = round((model.actual_vx_m_s + 0.5782 * model.actual_wz_rad_s / 2.0) * 1000)
        status = 1 | (0 if model.odom_valid else 1 << 16) | (0 if model.motor_permitted else 1 << 17)
        base = struct.pack(
            "<HHHIHiii8hqqBBIH", self.boot_id, model.session_id, model._last_seq, stamp, age,
            round(model.x_m * 1000), round(model.y_m * 1000), round(model.odom_yaw_rad * 1000),
            vx, wz, vx, wz, vx, wz, left, right,
            0, 0, int(model.motor_permitted), 4 if model.fault_code else 0, status, 24000,
        )
        mask = model.ultrasonic_valid_mask
        distances = tuple(1000 if mask & (1 << index) else 0xFFFF for index in range(4))
        ultrasound = struct.pack("<I4H7B3H", stamp, *distances,
                                 mask, 0, 0, 0, 0, 0, 0, 200, 200, 750)
        return base, ultrasound

    def sensor_frames(self, elapsed):
        base, ultrasound = self._sensor_payloads(elapsed)
        return self._frame(2, base), self._frame(3, ultrasound)

    def _telemetry(self, elapsed, due):
        stamp = round(max(0.0, elapsed - self._boot_started) * 1000) & 0xFFFFFFFF
        base, ultrasound = self._sensor_payloads(elapsed)
        device = struct.pack("<BBBBBHII", 5, 0, 0, 0, 1, 0, 0x2B, 0x20261108)
        system = struct.pack("<HHIBBBBH", self.boot_id, self.model.session_id, stamp,
                             self.model.robot_mode, self.model.task_state, 0, 0,
                             self.model.fault_code)
        imu = struct.pack("<I9iBBh", stamp, 0, 0, round(self.model.yaw_rad * 1000),
                          0, 0, round(self.model.actual_wz_rad_s * 1000),
                          0, 0, 9807, 0x0F if self.model.imu_valid else 0, 3, 2500)
        payloads = {
            2: base,
            3: ultrasound,
            5: device,
            6: system,
            7: imu,
        }
        return {kind: self._frame(kind, payloads[kind]) for kind in due}

    def _inject_bad_frames(self, elapsed):
        imu = bytearray(self._telemetry(elapsed, [7])[7])
        imu[-1] ^= 1
        self._socket.sendto(imu, self.host)
        self.fault_counts["bad_crc"] += 1
        invalid_length = bytearray(self._telemetry(elapsed, [5])[5])
        length = struct.unpack_from("<H", invalid_length, 6)[0]
        struct.pack_into("<H", invalid_length, 6, length + 1)
        self._socket.sendto(invalid_length, self.host)
        self.fault_counts["bad_length"] += 1
        self._send_trace(elapsed)

    def _send_trace(self, elapsed):
        # Deliberately sparse synthetic schema-2 diagnostic; it grants no motion.
        trace = bytearray(162)
        struct.pack_into("<HHHI", trace, 0, 2, self.boot_id,
                         self.model.session_id, round(elapsed * 1000) & 0xFFFFFFFF)
        self._socket.sendto(self._frame(0x70, trace), self.host)
        self.fault_counts["trace"] += 1

    def serve(self, duration):
        if duration <= 0:
            raise ValueError("duration must be positive")
        self._origin = time.monotonic()
        deadline = self._origin + duration
        periods = {2: 0.02, 3: 0.05, 5: 1.0, 6: 0.1, 7: 0.02}
        next_state = {kind: self._origin for kind in periods}
        next_trace = self._origin
        try:
            while not self._stop.is_set() and time.monotonic() < deadline:
                now = time.monotonic() - self._origin
                if (self.faults.reboot_at is not None and now >= self.faults.reboot_at
                        and not self.fault_counts["reboot"]):
                    self.reboot(now)
                    self.fault_counts["reboot"] += 1
                imu_silent = self.faults.imu_loss_at is not None and now >= self.faults.imu_loss_at
                if imu_silent and now >= self.faults.imu_loss_at + 0.12:
                    self.model.imu_valid = False
                    self.fault_counts["imu_loss"] = 1
                self.model.tick(now)
                if self._mode_ready_at is not None and now >= self._mode_ready_at:
                    if self.model.task_state == 1 and self.model.session_id:
                        self.model.complete_mode_start()
                    self._mode_ready_at = None
                current = time.monotonic()
                trace_only = (self.faults.trace_only_at is not None and
                              now >= self.faults.trace_only_at)
                due = [kind for kind, deadline_at in next_state.items() if current >= deadline_at]
                if due and not trace_only:
                    frames = self._telemetry(now, due)
                    for kind in due:
                        quiet = (self.faults.disconnect_at is not None and
                                 self.faults.disconnect_at <= now <
                                 self.faults.disconnect_at + self.faults.disconnect_duration)
                        if not quiet and not (imu_silent and kind == 7):
                            packet = frames[kind]
                            if kind == 2:
                                freeze = (self.faults.feedback_freeze_at is not None and
                                          now >= self.faults.feedback_freeze_at)
                                if freeze and self._last_base_frame is not None:
                                    packet = self._last_base_frame
                                else:
                                    self._last_base_frame = packet
                                delay = (self.faults.feedback_delay_at is not None and
                                         now >= self.faults.feedback_delay_at)
                                if delay:
                                    self._delayed_base.append((
                                        current + self.faults.feedback_delay_s, packet))
                                else:
                                    self._socket.sendto(packet, self.host)
                            elif (kind == 6 and self.faults.system_delay_at is not None and
                                  now >= self.faults.system_delay_at):
                                self._delayed_system.append((
                                    current + self.faults.system_delay_s, packet))
                            elif (kind == 3 and self.faults.ultrasonic_delay_at is not None and
                                  now >= self.faults.ultrasonic_delay_at):
                                self._delayed_ultrasonic.append((
                                    current + self.faults.ultrasonic_delay_s, packet))
                            elif (kind == 7 and self.faults.imu_delay_at is not None and
                                  now >= self.faults.imu_delay_at):
                                self._delayed_imu.append((
                                    current + self.faults.imu_delay_s, packet))
                            else:
                                self._socket.sendto(packet, self.host)
                        next_state[kind] = current + periods[kind]
                quiet = (self.faults.disconnect_at is not None and
                         self.faults.disconnect_at <= now <
                         self.faults.disconnect_at + self.faults.disconnect_duration)
                while self._delayed_base and self._delayed_base[0][0] <= current:
                    _, delayed = self._delayed_base.popleft()
                    if not quiet and not trace_only:
                        self._socket.sendto(delayed, self.host)
                while self._delayed_system and self._delayed_system[0][0] <= current:
                    _, delayed = self._delayed_system.popleft()
                    if not quiet and not trace_only:
                        self._socket.sendto(delayed, self.host)
                for pending in (self._delayed_ultrasonic, self._delayed_imu):
                    while pending and pending[0][0] <= current:
                        _, delayed = pending.popleft()
                        if not quiet and not trace_only:
                            self._socket.sendto(delayed, self.host)
                if trace_only and not quiet and current >= next_trace:
                    self._send_trace(now)
                    next_trace = current + 0.05
                if (not quiet and not trace_only and self.faults.bad_frames_at is not None and
                        now >= self.faults.bad_frames_at and not self.fault_counts["bad_crc"]):
                    self._inject_bad_frames(now)
                readable, _, _ = select.select([self._socket], [], [], 0.005)
                if readable:
                    packet, sender = self._socket.recvfrom(512)
                    if quiet or trace_only or sender != self.host or not _valid_frame(packet):
                        continue
                    if packet[3] == 1:
                        self.model.receive(packet, now)
                    elif packet[3] == 0x14:
                        self._handle_mode(packet, now)
                    elif packet[3] == 0x13:
                        self._handle_get_parameter(packet, now)
        finally:
            self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen-ip", default="127.0.0.2")
    parser.add_argument("--listen-port", type=int, required=True)
    parser.add_argument("--host-ip", default="127.0.0.1")
    parser.add_argument("--host-port", type=int, required=True)
    parser.add_argument("--profile", choices=("bench", "synthetic"), required=True)
    parser.add_argument("--plan-delay-ms", type=float, default=10.0,
                        help="synthetic plan lag, not a measured firmware timing")
    parser.add_argument("--bad-frames-at", type=float)
    parser.add_argument("--reboot-at", type=float)
    parser.add_argument("--imu-loss-at", type=float)
    parser.add_argument("--disconnect-at", type=float)
    parser.add_argument("--disconnect-duration", type=float, default=0.0)
    parser.add_argument("--trace-only-at", type=float)
    parser.add_argument("--feedback-freeze-at", type=float)
    parser.add_argument("--feedback-delay-at", type=float)
    parser.add_argument("--feedback-delay-ms", type=float, default=0.0)
    parser.add_argument("--system-delay-at", type=float)
    parser.add_argument("--system-delay-ms", type=float, default=0.0)
    parser.add_argument("--ultrasonic-delay-at", type=float)
    parser.add_argument("--ultrasonic-delay-ms", type=float, default=0.0)
    parser.add_argument("--imu-delay-at", type=float)
    parser.add_argument("--imu-delay-ms", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=15.0)
    args = parser.parse_args()
    faults = FaultSchedule(bad_frames_at=args.bad_frames_at, reboot_at=args.reboot_at,
                           imu_loss_at=args.imu_loss_at, disconnect_at=args.disconnect_at,
                           disconnect_duration=args.disconnect_duration, trace_only_at=args.trace_only_at,
                           feedback_freeze_at=args.feedback_freeze_at,
                           feedback_delay_at=args.feedback_delay_at,
                           feedback_delay_s=args.feedback_delay_ms / 1000.0,
                           system_delay_at=args.system_delay_at,
                           system_delay_s=args.system_delay_ms / 1000.0,
                           ultrasonic_delay_at=args.ultrasonic_delay_at,
                           ultrasonic_delay_s=args.ultrasonic_delay_ms / 1000.0,
                           imu_delay_at=args.imu_delay_at,
                           imu_delay_s=args.imu_delay_ms / 1000.0)
    peer = HeadingUdpPeer((args.listen_ip, args.listen_port), (args.host_ip, args.host_port),
                          args.profile, plan_delay_s=args.plan_delay_ms / 1000.0, faults=faults)
    peer.serve(args.duration)


if __name__ == "__main__":
    main()
