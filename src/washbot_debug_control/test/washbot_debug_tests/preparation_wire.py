"""Finite passive AF_PACKET observer; no UDP bind, MCU send, or ROS publisher.

Reuses the production Protocol5 wire validator. The privileged socket is opened
once, then credentials are dropped before decoding or writing the report.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import socket
import struct
import time


def decode_fields(kind, sequence, payload):
    value = {'frame_seq': sequence}
    if kind == 5:
        names = ('protocol_profile_major', 'protocol_profile_minor', 'firmware_major',
                 'firmware_minor', 'firmware_patch', 'hardware_revision', 'capability_bits', 'build_id')
        value.update(zip(names, struct.unpack('<BBBBBHII', payload)))
    elif kind == 6:
        value.update(zip(('boot_id', 'session_id_echo', 'stamp_ms', 'mode', 'state',
                          'camera_target', 'camera_state', 'fault_code'), struct.unpack('<HHIBBBBH', payload)))
    elif kind == 2:
        value.update(zip(('boot_id', 'session_id_echo', 'cmd_seq_echo', 'stamp_ms', 'cmd_age_ms'), struct.unpack_from('<HHHIH', payload)))
        value.update(zip(('x_mm', 'y_mm', 'yaw_mrad'), struct.unpack_from('<iii', payload, 12)))
        value.update(zip(('vx_actual_mm_s', 'wz_actual_mrad_s', 'left_velocity_mm_s', 'right_velocity_mm_s'), struct.unpack_from('<hhhh', payload, 32)))
        value.update(control_mode=payload[56], safety_state=payload[57], status_flags=struct.unpack_from('<I', payload, 58)[0])
    elif kind == 7:
        value.update(zip(('stamp_ms', 'roll', 'pitch', 'yaw', 'gyro_x', 'gyro_y', 'gyro_z',
                          'accel_x', 'accel_y', 'accel_z', 'status', 'calib_state', 'temperature_cdeg'), struct.unpack('<I9iBBh', payload)))
    return value


def udp_payload(packet, address, spec):
    # SOCK_DGRAM AF_PACKET gives IP payload, not Ethernet headers.
    if address[2] == socket.PACKET_OUTGOING or len(packet) < 28 or packet[0] >> 4 != 4:
        return None
    ihl = (packet[0] & 15) * 4
    if ihl < 20 or len(packet) < ihl+8 or packet[9] != 17:
        return None
    if struct.unpack_from('!H', packet, 6)[0] & 0x3fff:
        return None  # fragmented IP cannot establish a complete datagram
    total = struct.unpack_from('!H', packet, 2)[0]
    src, dst = socket.inet_ntoa(packet[12:16]), socket.inet_ntoa(packet[16:20])
    sport, dport, size = struct.unpack_from('!HHH', packet, ihl)
    if (src, sport, dst, dport) != (spec['mcu_ip'], spec['mcu_port'], spec['local_ip'], spec['local_port']):
        return None
    if size < 8 or total != ihl+size or len(packet) < total:
        raise ValueError('UDP_LENGTH')
    return packet[ihl+8:total]


def capture(execution, seconds):
    spec = execution['base_parameters']
    if not 0 < seconds <= 15:
        raise ValueError('Finite observation window required')
    uid, gid = int(os.environ.get('SUDO_UID', os.getuid())), int(os.environ.get('SUDO_GID', os.getgid()))
    if uid == 0:
        raise ValueError('Real observer requires an unprivileged session owner')
    sock = socket.socket(socket.AF_PACKET, socket.SOCK_DGRAM, socket.htons(0x0800))
    try:
        sock.bind((execution['interface'], 0))
        sock.settimeout(.05)
        if os.geteuid() == 0:
            os.setgroups([])
            os.setgid(gid)
            os.setuid(uid)
        source = execution['decoder']
        path = Path(source['path'])
        if hashlib.sha256(path.read_bytes()).hexdigest() != source['sha256']:
            raise ValueError('Wire decoder source changed')
        module_spec = importlib.util.spec_from_file_location('reviewed_p5_decoder', path)
        module = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(module)
        start, wall = time.monotonic(), time.time()
        rows, errors, matched = [], {}, 0
        while time.monotonic()-start < seconds:
            try:
                packet, address = sock.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                data = udp_payload(packet, address, spec)
                if data is None:
                    continue
                matched += 1
                kind, sequence, payload = module.decode_wire(data)
                if kind in (2, 5, 6, 7):
                    if len(rows) >= 4096:
                        raise RuntimeError('Observation sample bound exceeded')
                    rows.append({'kind': kind, 'receive_monotonic': time.monotonic(),
                                 'receive_wall': time.time(), 'value': decode_fields(kind, sequence, payload)})
            except ValueError as error:
                name = str(error)
                errors[name] = errors.get(name, 0)+1
        return {'backend': 'real_passive_packet', 'interface': execution['interface'],
                'peer': [spec['mcu_ip'], spec['mcu_port']], 'local': [spec['local_ip'], spec['local_port']],
                'pid': os.getpid(), 'uid_after_socket_open': os.geteuid(), 'start_monotonic': start,
                'end_monotonic': time.monotonic(), 'start_wall': wall, 'end_wall': time.time(),
                'matched_datagrams': matched, 'errors': errors, 'samples': rows,
                'transmit_operations': [], 'generation': 'NOT_OBSERVED',
                'note': 'RX-only capture; MCU timestamps are not host ROS clock or motion authorization'}
    finally:
        sock.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execution', type=Path, required=True)
    parser.add_argument('--seconds', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    execution = json.loads(args.execution.read_text())
    result = capture(execution, args.seconds)
    # Only after dropping privileges; same atomic writer as the V2 session store.
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from washbot_debug_control.storage import atomic_json
    atomic_json(args.output, result)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
