"""Loopback-only P6 simulator transport with mandatory isolation checks."""
from __future__ import annotations

import errno
import fcntl
import glob
import select
import socket
import struct
import time

from .protocol6_rc1_sim_state import _loopback


def assert_isolated_environment():
    """Fail closed if any non-loopback interface is up or serial is visible."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        for _, name in socket.if_nameindex():
            request = struct.pack('256s', name.encode('ascii')[:15])
            flags = struct.unpack_from('H', fcntl.ioctl(probe.fileno(), 0x8913, request), 16)[0]
            if name != 'lo' and flags & 0x1:
                raise RuntimeError('simulated MCU requires an isolated network namespace')
        # UDP connect is a route lookup only; this code never sends to this IP.
        try:
            probe.connect(('192.168.10.5', 20001))
        except OSError as exc:
            if exc.errno != errno.ENETUNREACH:
                raise
        else:
            raise RuntimeError('physical MCU route exists')
    if any(glob.glob(pattern) for pattern in ('/dev/ttyUSB*', '/dev/ttyACM*',
                                               '/dev/ttyS[0-9]*', '/dev/serial*')):
        raise RuntimeError('physical serial nodes visible')


class SimulatedMCUServer:
    """Serve only the peer's loopback endpoints in the current isolated netns."""
    def __init__(self, peer):
        assert_isolated_environment()
        if not _loopback(peer.mcu_addr) or not _loopback(peer.host_addr) or peer.host_addr[1] == 0:
            raise ValueError('server endpoints must be explicit IPv4 loopback')
        self.peer = peer
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(peer.mcu_addr)
            self.socket.setblocking(False)
            self.peer.mcu_addr = self.socket.getsockname()
        except BaseException:
            self.socket.close()
            raise
        self.closed = False

    def _send(self, packets):
        if not _loopback(self.peer.host_addr) or self.peer.host_addr[1] == 0:
            raise RuntimeError('refusing a non-loopback peer')
        for raw in packets:
            self.socket.sendto(raw, self.peer.host_addr)

    def run(self, *, stop=None, duration_s=60):
        if not 0 < duration_s <= 3600:
            raise ValueError('simulator duration must be in (0, 3600] seconds')
        started = time.monotonic()
        original_ms = self.peer.now_ms
        while time.monotonic() - started < duration_s and not (stop and stop.is_set()):
            ready, _, _ = select.select([self.socket], [], [], 0.01)
            now = original_ms + int((time.monotonic() - started) * 1000)
            if ready:
                for _ in range(4):  # RC1 receive budget per loop
                    try:
                        raw, source = self.socket.recvfrom(256)
                    except BlockingIOError:
                        break
                    self._send(self.peer.receive(raw, source, now))
            self._send(self.peer.advance(now))

    def close(self):
        if not self.closed:
            self.socket.close()
            self.closed = True
