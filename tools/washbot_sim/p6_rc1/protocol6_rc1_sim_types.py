"""Deterministic, isolated P6 RC1 state and bounded synthetic motion model.

Times supplied to this model are integer monotonic milliseconds. Wire MCU times
are their low 32 bits. This model is an independently implemented software
test fixture, not an embedded firmware port or evidence of physical safety.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import ipaddress
import math
import struct

from .protocol6_rc1_sim_wire import crc16, decode_frame, encode_frame, validate_host_payload


def _age(now, previous):
    return (now - previous) & 0xffffffff


def _loopback(endpoint):
    try:
        address = ipaddress.ip_address(endpoint[0])
        port = int(endpoint[1])
    except (ValueError, TypeError, IndexError):
        return False
    return address.version == 4 and address.is_loopback and 0 <= port <= 65535


@dataclass
class Faults:
    """Test-only controls.  A default peer is a synthetic admissible bench."""
    resources_ready: bool = True
    reference_ready: bool = True
    safety_ready: bool = True
    motor_enabled: bool = True
    height_available: bool = True
    pitch_available: bool = True
    height_ready: bool = True
    pitch_ready: bool = True
    height_valid: bool = True
    pitch_valid: bool = True
    height_fault: bool = False
    pitch_fault: bool = False
    odom_valid: bool = True
    mcu_fault: bool = False
    freeze_feedback: bool = False
    stall_motion: bool = False
    block_stop_evidence: bool = False
    block_zero_delivery: bool = False
    zero_delivery_delay_ms: int = 20
    action_slots: int = 8
    stop_slots: int = 2
    drop_next: dict = field(default_factory=dict)
    duplicate_next: dict = field(default_factory=dict)
    delay_next_ms: dict = field(default_factory=dict)
    corrupt_next: dict = field(default_factory=dict)


@dataclass
class Event:
    event_id: int
    resource: str
    session: int
    request: int = 0
    action: int = 0
    revision: int = 0
    stamp: int = 0
    kind: int = 0
    reason: int = 0
    last_sent: int = -1
    closed_at: int = -1

    @property
    def published(self):
        return self.kind != 0


@dataclass
class Action:
    action_id: int
    revision: int
    request: int
    kind: int
    target: int
    event_id: int
    started: int
    last_advanced: int
    origin: float = 0.0
    odom_epoch: int = 1
    imu_epoch: int = 1
    pair_epoch: int = 1
    progress_ms: int = 0
    previous_travel_mm: float = 0.0
    previous_yaw_mrad: float = 0.0
    last_progress: float = 0.0
    progress: float = 0.0
    stable_since: int = -1
    phase: str = 'running'


@dataclass
class Stop:
    request: int
    event_id: int
    started: int
    odom_epoch: int
    imu_epoch: int
    zero_delivered_ms: int = -1
    observations: list = field(default_factory=list)


class RequestLedger:
    """RC1 bounded shared-ID ledger with per-operation freshness highwaters."""
    def __init__(self, open_id=0, capacity=24):
        self.capacity = capacity
        self.floor = open_id
        self.highwater = {}
        self.records = deque()

    def lookup(self, group, request, payload):
        for entry_id, content, result in self.records:
            if entry_id == request:
                return ('replay', result) if content == payload else ('conflict', 9)
        if request <= self.floor or request <= self.highwater.get(group, 0):
            return 'stale', 5
        return 'new', 0

    def record(self, group, request, payload, result):
        if len(self.records) >= self.capacity:
            self.floor = max(self.floor, self.records.popleft()[0])
        self.records.append((request, payload, result))
        self.highwater[group] = request


