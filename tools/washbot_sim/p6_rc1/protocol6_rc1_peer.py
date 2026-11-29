"""P6 RC1 simulated MCU entrypoint. Test-only; never connect to a physical MCU."""
from __future__ import annotations

import argparse

from .protocol6_rc1_sim_state import Faults, P6Peer
from .protocol6_rc1_sim_transport import SimulatedMCUServer
from .protocol6_rc1_sim_wire import crc16, decode_frame

__all__ = ['Faults', 'P6Peer', 'SimulatedMCUServer', 'crc16', 'decode_frame']


def main():
    parser = argparse.ArgumentParser(description='Isolated, synthetic P6 RC1 MCU')
    parser.add_argument('--mcu-address', default='127.0.0.2')
    parser.add_argument('--mcu-port', type=int, default=20001)
    parser.add_argument('--host-address', default='127.0.0.1')
    parser.add_argument('--host-port', type=int, default=20001)
    parser.add_argument('--boot-id', type=lambda value: int(value, 0), default=0x0102030405060708)
    parser.add_argument('--duration-seconds', type=float, default=60.0)
    args = parser.parse_args()
    peer = P6Peer(boot_id=args.boot_id, mcu_addr=(args.mcu_address, args.mcu_port),
                  host_addr=(args.host_address, args.host_port))
    server = SimulatedMCUServer(peer)
    try:
        print('SIMULATED P6 MCU: {}:{} -> {}:{}'.format(*peer.mcu_addr, *peer.host_addr), flush=True)
        server.run(duration_s=args.duration_seconds)
    finally:
        server.close()


if __name__ == '__main__':
    main()
