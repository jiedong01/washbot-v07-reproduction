"""Isolated MCU simulator wire codec, derived from RC1 wire contracts.

This is test-only code, not the host driver encoder. One UDP datagram is one
frame. Payload validation is deliberately separate from envelope validation.
"""
from __future__ import annotations

import struct


HOST_LENGTHS = {0x15: 24, 0x16: 20, 0x20: 36, 0x21: 24}
MCU_LENGTHS = {0x15: 32, 0x16: 32, 0x21: 24, 0x22: 36,
               0x23: 24, 0x24: 36, 0x25: 64, 0x26: 58}


def _crc_entry(value):
    for _ in range(8):
        value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return value


_CRC_TABLE = tuple(_crc_entry(index) for index in range(256))


def crc16(data):
    value = 0xffff
    for byte in data:
        value = (value >> 8) ^ _CRC_TABLE[(value ^ byte) & 0xff]
    return value


def encode_frame(kind, seq, payload, direction='mcu'):
    sizes = MCU_LENGTHS if direction == 'mcu' else HOST_LENGTHS if direction == 'host' else {}
    if kind not in sizes or len(payload) != sizes[kind]:
        raise ValueError('unexpected type, direction or payload length')
    head = b'\xaa\x55\x06' + bytes((kind,)) + struct.pack('<HH', seq & 0xffff, len(payload))
    raw = head + payload
    return raw + struct.pack('<H', crc16(raw))


def decode_frame(raw, direction):
    sizes = MCU_LENGTHS if direction == 'mcu' else HOST_LENGTHS if direction == 'host' else {}
    if len(raw) < 10 or len(raw) > 74 or raw[:3] != b'\xaa\x55\x06':
        raise ValueError('bad envelope, version or length')
    kind = raw[3]
    seq, length = struct.unpack_from('<HH', raw, 4)
    if sizes.get(kind) != length or len(raw) != 10 + length:
        raise ValueError('unexpected type, direction or length')
    if struct.unpack_from('<H', raw, len(raw) - 2)[0] != crc16(raw[:-2]):
        raise ValueError('bad CRC')
    return kind, seq, raw[8:-2]


def validate_host_payload(kind, p):
    """Mirror RC1 host-side P6Wire_ValidatePayload, including silent drops."""
    if len(p) != HOST_LENGTHS.get(kind) or struct.unpack_from('<Q', p)[0] == 0:
        return False
    session, request = struct.unpack_from('<II', p, 8)
    if session == 0 or request == 0:
        return False
    if kind == 0x21:
        return (p[18:22] == b'\x22\x00\x00\x00' and p[22:24] == b'\x00\x00')
    if kind == 0x20:
        action, revision, target = struct.unpack_from('<IIi', p, 16)
        valid, op, flags, time_ref = struct.unpack_from('<HBBI', p, 28)
        if flags != 0 or not 1 <= op <= 7:
            return False
        if op in (2, 3):
            return action != 0 and revision != 0 and target != 0 and valid != 0
        if op == 4:
            return action != 0 and revision == 0 and target == 0 and valid != 0
        return action == revision == target == valid == time_ref == 0
    if kind == 0x16:
        return p[16] in (1, 2) and p[17:20] == b'\x00\x00\x00'
    mask, water, foam, reserved = p[16:20]
    height, pitch = struct.unpack_from('<Hh', p, 20)
    return (mask in (1, 2, 4, 8) and reserved == 0 and water in (0, 1)
            and foam in (0, 1) and (mask == 4 or water == 0)
            and (mask == 8 or foam == 0) and (mask == 1 or height == 0)
            and (mask == 2 or pitch == 0))


def validate_mcu_payload(kind, p):
    """Validate synthetic MCU telemetry using RC1's wire contract.

    CRC and frame envelope checks remain separate, as in MCU P6Wire_Decode.
    This validates what this test peer emits; it is not the host decoder.
    """
    if len(p) != MCU_LENGTHS.get(kind) or struct.unpack_from('<Q', p)[0] == 0:
        return False
    u16 = lambda i: struct.unpack_from('<H', p, i)[0]
    u32 = lambda i: struct.unpack_from('<I', p, i)[0]
    if kind == 0x21:
        return u32(8) != 0 and u32(12) != 0 and p[21] == 0 and u16(22) == 0
    if kind == 0x22:
        if (not u32(8) or not u32(12) or not u32(16)
                or not 1 <= p[32] <= 6 or p[33] > 7 or u16(34)):
            return False
        return (bool(u32(20)) and bool(u32(24))) if p[32] <= 4 else (u32(20) == u32(24) == 0)
    if kind == 0x23:
        return p[20] <= 3 and not p[21] & 0xe0 and p[22] <= 2 and p[23] == 0
    if kind == 0x24:
        return u16(32) <= 3 and u16(34) == 0 and (u16(32) == 0 or u32(12) != 0)
    if kind == 0x25:
        return not p[60] & 0x80 and p[61] <= 3 and (not p[60] & 0x40 or u16(62) != 0)
    if kind == 0x26:
        return p[48] in (0, 2, 3) and not p[49] & 0x80 and p[49] & 7 <= 4
    if kind == 0x16:
        if (p[26] > 2 or p[27] > 2 or p[28] > 3 or p[29] & 0xf8 or u16(30)):
            return False
        return (p[28] != 2 or
                ((p[29] & 7) == 7 and p[26] != 0 and p[26] == p[27]
                 and u16(24) != 0x8000 and u32(12) != 0 and u32(16) != 0))
    if kind == 0x15:
        return (p[24] <= 1 and p[25] <= 1 and not p[26] & 0xf0
                and not p[27] & 0xf0 and not p[27] & ~p[26]
                and not p[28] & 0xfc and not p[28] & ~p[27]
                and p[29] <= 2 and not p[30] & 0xf0
                and p[30] & 3 != 3 and (p[30] >> 2) & 3 != 3 and p[31] == 0)
    return False
