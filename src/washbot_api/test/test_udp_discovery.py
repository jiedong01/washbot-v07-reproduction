import asyncio
import json
import socket

from washbot_api.config import ApiConfig
from washbot_api.udp_discovery import (
    DISCOVERY_MAGIC,
    DISCOVERY_VERSION,
    RESPONSE_MAGIC,
    UdpDiscoveryProtocol,
    UdpDiscoveryService,
)


class FakeTransport:
    def __init__(self):
        self.sent = []

    def sendto(self, data, address):
        self.sent.append((data, address))


def request(**overrides):
    payload = {
        'magic': DISCOVERY_MAGIC,
        'version': DISCOVERY_VERSION,
    }
    payload.update(overrides)
    return json.dumps(payload).encode('utf-8')


def protocol_fixture(clock=lambda: 10.0):
    protocol = UdpDiscoveryProtocol(
        ApiConfig(udp_discovery_throttle_s=0.2),
        clock=clock,
    )
    transport = FakeTransport()
    protocol.connection_made(transport)
    return protocol, transport


def test_valid_request_returns_expected_schema_to_source():
    protocol, transport = protocol_fixture()
    protocol.datagram_received(request(), ('10.10.32.39', 49152))

    assert len(transport.sent) == 1
    data, destination = transport.sent[0]
    response = json.loads(data.decode('utf-8'))
    assert destination == ('10.10.32.39', 49152)
    assert response == {
        'magic': RESPONSE_MAGIC,
        'version': 1,
        'service': 'washbot-api',
        'api_version': 'v1',
        'robot_id': 'washbot-001',
        'robot_name': 'WashBot',
        'api_port': 8000,
    }
    assert 'ip' not in response
    assert 'address' not in response


def test_wrong_magic_version_and_malformed_json_are_ignored():
    protocol, transport = protocol_fixture()
    protocol.datagram_received(request(magic='OTHER'), ('10.0.0.2', 1))
    protocol.datagram_received(request(version=2), ('10.0.0.2', 1))
    protocol.datagram_received(b'{broken', ('10.0.0.2', 1))
    protocol.datagram_received(b'[]', ('10.0.0.2', 1))
    assert transport.sent == []


def test_rate_limit_is_per_source_ip():
    now = [10.0]
    protocol, transport = protocol_fixture(clock=lambda: now[0])

    protocol.datagram_received(request(), ('10.0.0.2', 1000))
    protocol.datagram_received(request(), ('10.0.0.2', 1001))
    protocol.datagram_received(request(), ('10.0.0.3', 1002))
    assert len(transport.sent) == 2

    now[0] += 0.21
    protocol.datagram_received(request(), ('10.0.0.2', 1003))
    assert len(transport.sent) == 3


def test_shutdown_releases_port_and_restart_rebinds():
    async def run():
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
        probe.close()

        config = ApiConfig(udp_discovery_port=port)
        first = UdpDiscoveryService(config)
        await first.start()
        assert first.running
        await first.stop()
        assert not first.running

        second = UdpDiscoveryService(config)
        await second.start()
        assert second.running
        await second.stop()
        assert not second.running

    asyncio.run(run())
