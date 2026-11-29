"""Prove the sandbox can use loopback and cannot route to a physical MCU."""
import socket
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment


def main():
    # Route checks use UDP connect only; no datagram is sent to a real endpoint.
    assert_isolated_environment()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(('127.0.0.2', 0))
        receiver.settimeout(1.0)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.bind(('127.0.0.1', 0))
            sender.sendto(b'isolated-loopback-probe', receiver.getsockname())
            data, source = receiver.recvfrom(64)
        if data != b'isolated-loopback-probe' or source[0] != '127.0.0.1':
            raise RuntimeError('loopback probe failed')
    print('PASS: isolated network, loopback and device visibility', flush=True)


if __name__ == '__main__':
    main()
