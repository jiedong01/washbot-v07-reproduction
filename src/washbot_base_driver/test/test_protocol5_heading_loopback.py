"""Loopback transport checks: no hardware addresses or production ROS graph."""

import socket
import struct
import threading
import time

import pytest

from protocol5_heading_loopback import FaultSchedule, HeadingUdpPeer, encode_frame
from test_protocol5_heading_model import frame


def test_device_and_system_frames_match_mcu_golden_vectors():
    # Values and expected bytes are from MCU protocol5_production_test.c.
    device = struct.pack("<BBBBBHII", 5, 0, 1, 2, 3, 0x4567, 0x0B, 0x89ABCDEF)
    assert encode_frame(5, 0x1234, device) == bytes.fromhex(
        "aa55010534120f00050001020367450b000000efcdab89a39b"
    )
    system = struct.pack("<HHIBBBBH", 0x1122, 0x3344, 0x55667788, 1, 2, 1, 4, 0)
    assert encode_frame(6, 0x2345, system) == bytes.fromhex(
        "aa55010645230e0022114433887766550102010400006f44"
    )


def test_only_loopback_addresses_are_accepted():
    with pytest.raises(ValueError):
        HeadingUdpPeer(("0.0.0.0", 0), ("127.0.0.1", 10000), "bench")
    with pytest.raises(ValueError):
        HeadingUdpPeer(("127.0.0.1", 0), ("192.168.10.5", 20001), "bench")


def test_udp_handshake_mode_and_absolute_heading():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(2)
        peer = HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "synthetic")
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 1.0})
        worker.start()
        try:
            for seq in (1, 2, 3):
                host.sendto(frame(seq), peer.address)
            mode = encode_frame(0x14, 8, struct.pack("<HB", 0x1234, 1))
            host.sendto(mode, peer.address)
            saw_ack = False
            saw_running = False
            while not (saw_ack and saw_running):
                packet, _ = host.recvfrom(512)
                if packet[3] == 0x7E:
                    request_type, result, request_seq, context, detail = struct.unpack_from(
                        "<BBHHH", packet, 8
                    )
                    saw_ack = (request_type, result, request_seq, context, detail) == (
                        0x14, 0, 8, 0x1234, 1
                    )
                if packet[3] == 0x06 and packet[16:18] == bytes((1, 2)):
                    saw_running = True
            host.sendto(frame(4, heading=1571, mode=1), peer.address)
            saw_turn = False
            for _ in range(100):
                packet, _ = host.recvfrom(512)
                if packet[3] == 0x07 and struct.unpack_from("<i", packet, 20)[0] > 0:
                    saw_turn = True
                    break
            assert saw_turn
        finally:
            peer.stop()
            worker.join(timeout=2)
            assert not worker.is_alive()


def test_sensor_profiles_report_distinct_data():
    with HeadingUdpPeer(("127.0.0.1", 0), ("127.0.0.1", 10000), "bench") as bench:
        base, ultrasound = bench.sensor_frames(0.05)
        assert struct.unpack_from("<I", base, 66)[0] & (1 << 16)
        assert ultrasound[20] == 0
        assert struct.unpack_from("<4H", ultrasound, 12) == (0xFFFF,) * 4
    with HeadingUdpPeer(("127.0.0.1", 0), ("127.0.0.1", 10000), "synthetic") as synthetic:
        base, ultrasound = synthetic.sensor_frames(0.05)
        assert not struct.unpack_from("<I", base, 66)[0] & (1 << 16)
        assert ultrasound[20] == 0x0F


def test_wheel_odom_yaw_is_not_copied_from_imu():
    with HeadingUdpPeer(("127.0.0.1", 0), ("127.0.0.1", 10000), "bench") as peer:
        peer.model.yaw_rad = 1.0
        peer.model.odom_yaw_rad = -0.25
        frames = peer._telemetry(0.05, [2, 7])
        assert struct.unpack_from("<i", frames[2], 28)[0] == -250
        assert struct.unpack_from("<i", frames[7], 20)[0] == 1000


def test_cached_mode_response_cannot_authorize_expired_session():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        with HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench") as peer:
            for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
                peer.model.receive(frame(seq), now)
            request = encode_frame(0x14, 1, struct.pack("<HB", 0x1234, 1))
            peer._handle_mode(request, 0.05)
            assert host.recvfrom(128)[0][3] == 0x7E
            peer.model.tick(0.55)
            peer._handle_mode(request, 0.56)
            reply = host.recvfrom(128)[0]
            assert reply[3] == 0x7F
            assert reply[9] == 3  # SESSION_REQUIRED


def test_same_mode_sequence_with_changed_request_is_conflict():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        with HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench") as peer:
            for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
                peer.model.receive(frame(seq), now)
            peer._handle_mode(encode_frame(0x14, 8, struct.pack("<HB", 0x1234, 1)), 0.05)
            assert host.recvfrom(128)[0][3] == 0x7E
            peer._handle_mode(encode_frame(0x14, 8, struct.pack("<HB", 0x1234, 4)), 0.06)
            reply = host.recvfrom(128)[0]
            assert reply[3] == 0x7F
            assert reply[9] == 0x0E  # SEQ_CONFLICT


def test_reboot_drops_session_but_preserves_imu_heading_reference():
    with HeadingUdpPeer(("127.0.0.1", 0), ("127.0.0.1", 10000), "bench") as peer:
        for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
            peer.model.receive(frame(seq), now)
        peer.model.yaw_rad = 0.5
        peer.reboot()
        assert peer.boot_id == 2
        assert peer.model.session_id == 0
        assert peer.model.yaw_rad == 0.5
        assert not peer.model.active
        base, _ = peer.sensor_frames(0.05)
        assert struct.unpack_from("<H", base, 8)[0] == 2


def test_fault_schedule_rejects_negative_times():
    with pytest.raises(ValueError):
        FaultSchedule(imu_loss_at=-1)
    with pytest.raises(ValueError):
        FaultSchedule(disconnect_at=0.1, disconnect_duration=0)


def test_loopback_injects_crc_length_trace_and_reboot():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(0.2)
        faults = FaultSchedule(bad_frames_at=0.08, reboot_at=0.16)
        peer = HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench", faults=faults)
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 0.5})
        worker.start()
        packets = []
        try:
            while worker.is_alive():
                try:
                    packets.append(host.recvfrom(512)[0])
                except socket.timeout:
                    pass
        finally:
            peer.stop()
            worker.join(timeout=2)
        assert peer.fault_counts["bad_crc"] == 1
        assert peer.fault_counts["bad_length"] == 1
        assert peer.fault_counts["trace"] == 1
        assert peer.fault_counts["reboot"] == 1
        assert any(len(packet) == 172 and packet[3] == 0x70 for packet in packets)
        assert any(packet[3] == 2 and struct.unpack_from("<H", packet, 8)[0] == 2
                   for packet in packets)


def test_imu_loss_fault_stops_active_simulated_motion():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        faults = FaultSchedule(imu_loss_at=0.25)
        peer = HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "synthetic", faults=faults)
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 1.0})
        worker.start()
        try:
            for seq in (1, 2, 3):
                host.sendto(frame(seq), peer.address)
            host.sendto(encode_frame(0x14, 1, struct.pack("<HB", 0x1234, 1)), peer.address)
            deadline = time.monotonic() + 0.2
            while peer.model.task_state != 2 and time.monotonic() < deadline:
                time.sleep(0.005)
            assert peer.model.task_state == 2
            seq = 4
            deadline = time.monotonic() + 0.7
            while not peer.model.fault_code and time.monotonic() < deadline:
                host.sendto(frame(seq, vx=50, heading=1000, mode=1), peer.address)
                seq += 1
                time.sleep(0.02)
            assert peer.model.fault_code == 0x122
            assert not peer.model.active
            assert not peer.model.motor_permitted
        finally:
            peer.stop()
            worker.join(timeout=2)


def test_trace_only_does_not_emit_standard_feedback():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(0.15)
        faults = FaultSchedule(trace_only_at=0.08)
        peer = HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench", faults=faults)
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 0.4})
        worker.start()
        received = []
        try:
            while worker.is_alive():
                try:
                    packet, _ = host.recvfrom(512)
                    received.append(packet)
                except socket.timeout:
                    pass
        finally:
            peer.stop()
            worker.join(timeout=2)
        # The sender emits its first trace only after entering trace-only mode.
        # Receive time can lag queued normal frames under CPU scheduling, so use
        # the sender's ordered loopback datagrams as the transition boundary.
        first_trace = next((index for index, packet in enumerate(received) if packet[3] == 0x70), None)
        assert first_trace is not None
        after_transition = received[first_trace:]
        assert len(after_transition) >= 2
        assert all(packet[3] == 0x70 and len(packet) == 172 for packet in after_transition)


def test_get_parameter_requires_bound_session_and_replays_matching_request():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        with HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench") as peer:
            sequence, parameter = 0x25, 0x12
            transaction = 0x1234 ^ sequence
            request = encode_frame(0x13, sequence, struct.pack("<HH", transaction, parameter))
            peer._handle_get_parameter(request, 0)
            nack = host.recvfrom(512)[0]
            assert nack[3] == 0x7F and nack[9] == 3  # SESSION_REQUIRED
            for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
                peer.model.receive(frame(seq), now)
            peer._handle_get_parameter(request, 0.05)
            ack, report = host.recvfrom(512)[0], host.recvfrom(512)[0]
            assert ack[3] == 0x7E
            assert struct.unpack_from("<BBHHH", ack, 8) == (0x13, 0, sequence, transaction, parameter)
            assert report[3] == 0x11
            assert struct.unpack_from("<HHBBI", report, 8) == (transaction, parameter, 1, 0, 150)
            peer._handle_get_parameter(request, 0.06)
            assert host.recvfrom(512)[0][3] == 0x7E
            assert host.recvfrom(512)[0][3] == 0x11
            conflict = encode_frame(0x13, sequence, struct.pack("<HH", transaction, 0x13))
            peer._handle_get_parameter(conflict, 0.07)
            assert host.recvfrom(512)[0][9] == 0x0E  # SEQ_CONFLICT


def test_get_parameter_wrong_binding_and_unknown_are_rejected():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        with HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench") as peer:
            for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
                peer.model.receive(frame(seq), now)
            wrong = encode_frame(0x13, 7, struct.pack("<HH", 2, 0x12))
            peer._handle_get_parameter(wrong, 0.05)
            assert host.recvfrom(512)[0][9] == 4  # SESSION_MISMATCH
            unknown = encode_frame(0x13, 8, struct.pack("<HH", 0x1234 ^ 8, 0xFFFF))
            peer._handle_get_parameter(unknown, 0.06)
            assert host.recvfrom(512)[0][9] == 2  # INVALID_VALUE


def test_get_parameter_expired_duplicate_is_stale_and_reboot_clears_cache():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        with HeadingUdpPeer(("127.0.0.1", 0), host.getsockname(), "bench") as peer:
            for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
                peer.model.receive(frame(seq), now)
            request = encode_frame(0x13, 0x25, struct.pack("<HH", 0x1234 ^ 0x25, 0x12))
            peer._handle_get_parameter(request, 0.05)
            assert host.recvfrom(512)[0][3] == 0x7E
            assert host.recvfrom(512)[0][3] == 0x11
            peer._handle_get_parameter(request, 2.06)
            assert host.recvfrom(512)[0][9] == 5  # STALE_SEQUENCE
            peer.reboot(2.1)
            peer._handle_get_parameter(request, 2.11)
            assert host.recvfrom(512)[0][9] == 3  # SESSION_REQUIRED


def test_get_parameter_roundtrip_over_isolated_udp():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(1)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "synthetic")
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 1.0})
        worker.start()
        try:
            for seq in (1, 2, 3):
                host.sendto(frame(seq), peer.address)
            request_seq = 0x30
            transaction = 0x1234 ^ request_seq
            host.sendto(encode_frame(0x13, request_seq, struct.pack("<HH", transaction, 0x13)),
                        peer.address)
            received = []
            deadline = time.monotonic() + 0.5
            while len(received) < 2 and time.monotonic() < deadline:
                packet, _ = host.recvfrom(512)
                if packet[3] in (0x7E, 0x11):
                    received.append(packet)
            assert [packet[3] for packet in received] == [0x7E, 0x11]
            assert struct.unpack_from("<HHBBI", received[1], 8) == (transaction, 0x13, 1, 0, 400)
        finally:
            peer.stop()
            worker.join(timeout=2)
            assert not worker.is_alive()


def test_udp_stop_feedback_is_not_instantaneous_physical_stop():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(.05)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "synthetic")
        worker = threading.Thread(target=peer.serve, kwargs={"duration": 2.0})
        worker.start()
        try:
            for seq in (1, 2, 3):
                host.sendto(frame(seq), peer.address)
            host.sendto(encode_frame(0x14, 8, struct.pack("<HB", 0x1234, 1)), peer.address)
            deadline = time.monotonic() + .7
            while peer.model.task_state != 2 and time.monotonic() < deadline:
                time.sleep(.005)
            assert peer.model.task_state == 2
            seq, reached = 4, False
            deadline = time.monotonic() + .8
            while time.monotonic() < deadline and not reached:
                host.sendto(frame(seq, vx=50, heading=0, mode=1), peer.address)
                seq += 1
                until = time.monotonic() + .02
                while time.monotonic() < until:
                    try:
                        packet, _ = host.recvfrom(512)
                    except socket.timeout:
                        break
                    if packet[3] == 2 and struct.unpack_from("<h", packet, 40)[0] >= 25:
                        reached = True
                        break
            assert reached
            velocities = []
            deadline = time.monotonic() + .7
            while time.monotonic() < deadline:
                host.sendto(frame(seq, mode=0), peer.address)
                seq += 1
                until = time.monotonic() + .02
                while time.monotonic() < until:
                    try:
                        packet, _ = host.recvfrom(512)
                    except socket.timeout:
                        break
                    if packet[3] == 2 and packet[64] == 0:
                        velocities.append(abs(struct.unpack_from("<h", packet, 40)[0]))
                if velocities and velocities[-1] == 0:
                    break
            assert any(value > 0 for value in velocities), velocities
            assert velocities[-1] == 0, velocities
        finally:
            peer.stop()
            worker.join(timeout=2)
            assert not worker.is_alive()


def test_feedback_freeze_replays_same_base_frame_but_other_streams_continue():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(.1)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "bench",
                              faults=FaultSchedule(feedback_freeze_at=.08))
        started = time.monotonic()
        worker = threading.Thread(target=peer.serve, kwargs={"duration": .4})
        worker.start()
        received = []
        try:
            while worker.is_alive():
                try:
                    packet, _ = host.recvfrom(512)
                    received.append((time.monotonic() - started, packet))
                except socket.timeout:
                    pass
        finally:
            peer.stop()
            worker.join(timeout=2)
        later = [packet for elapsed, packet in received if elapsed >= .15]
        base = [packet for packet in later if packet[3] == 2]
        assert len(base) >= 3 and len(set(base)) == 1
        assert len([packet for packet in later if packet[3] == 7]) >= 3


def test_delayed_base_keeps_original_mcu_timestamp():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(.1)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "bench",
                              faults=FaultSchedule(feedback_delay_at=0, feedback_delay_s=.25))
        started = time.monotonic()
        worker = threading.Thread(target=peer.serve, kwargs={"duration": .7})
        worker.start()
        first_base = None
        try:
            deadline = time.monotonic() + .65
            while time.monotonic() < deadline:
                try:
                    packet, _ = host.recvfrom(512)
                except socket.timeout:
                    continue
                if packet[3] == 2:
                    first_base = (time.monotonic() - started, packet)
                    break
        finally:
            peer.stop()
            worker.join(timeout=2)
        assert first_base is not None and first_base[0] >= .23
        assert struct.unpack_from("<I", first_base[1], 14)[0] < 100


def test_uniformly_delayed_base_and_system_keep_old_source_timestamps():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(.1)
        faults = FaultSchedule(feedback_delay_at=0, feedback_delay_s=.25,
                               system_delay_at=0, system_delay_s=.25)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "bench", faults=faults)
        started = time.monotonic()
        worker = threading.Thread(target=peer.serve, kwargs={"duration": .7})
        worker.start()
        received = {}
        try:
            deadline = time.monotonic() + .65
            while time.monotonic() < deadline and len(received) < 2:
                try:
                    packet, _ = host.recvfrom(512)
                except socket.timeout:
                    continue
                if packet[3] in (2, 6) and packet[3] not in received:
                    received[packet[3]] = (time.monotonic() - started, packet)
        finally:
            peer.stop()
            worker.join(timeout=2)
        assert set(received) == {2, 6}
        assert all(item[0] >= .23 for item in received.values())
        assert struct.unpack_from("<I", received[2][1], 14)[0] < 100
        assert struct.unpack_from("<I", received[6][1], 12)[0] < 100


def test_delayed_ultrasonic_keeps_original_mcu_timestamp():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
        host.bind(("127.0.0.1", 0))
        host.settimeout(.1)
        faults = FaultSchedule(ultrasonic_delay_at=0, ultrasonic_delay_s=.25)
        peer = HeadingUdpPeer(("127.0.0.2", 0), host.getsockname(), "synthetic", faults=faults)
        started = time.monotonic()
        worker = threading.Thread(target=peer.serve, kwargs={"duration": .7})
        worker.start()
        first = None
        try:
            deadline = time.monotonic() + .65
            while time.monotonic() < deadline:
                try:
                    packet, _ = host.recvfrom(512)
                except socket.timeout:
                    continue
                if packet[3] == 3:
                    first = (time.monotonic() - started, packet)
                    break
        finally:
            peer.stop()
            worker.join(timeout=2)
        assert first is not None and first[0] >= .23
        assert struct.unpack_from("<I", first[1], 8)[0] < 100


def test_bench_valid_odom_does_not_convert_to_synthetic_on_reboot():
    with HeadingUdpPeer(("127.0.0.1", 0), ("127.0.0.1", 10000), "bench") as peer:
        peer.model.odom_valid = True
        base, ultrasound = peer.sensor_frames(0.05)
        assert not struct.unpack_from("<I", base, 66)[0] & (1 << 16)
        assert ultrasound[20] == 0
        peer.reboot()
        _, ultrasound_after = peer.sensor_frames(0.06)
        assert ultrasound_after[20] == 0
