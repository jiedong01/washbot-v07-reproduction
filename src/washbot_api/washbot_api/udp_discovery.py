"""Read-only UDP broadcast discovery for the WashBot API."""

import asyncio
import json
import logging
import time
from typing import Callable, Dict, Optional, Tuple

from .config import ApiConfig


LOGGER = logging.getLogger(__name__)

DISCOVERY_MAGIC = 'WASHBOT_DISCOVER'
RESPONSE_MAGIC = 'WASHBOT_DISCOVERY'
DISCOVERY_VERSION = 1
DISCOVERY_BIND_HOST = '0.0.0.0'


class UdpDiscoveryProtocol(asyncio.DatagramProtocol):
    """Validate discovery datagrams and reply to their source address only."""

    def __init__(
        self,
        config: ApiConfig,
        *,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config = config
        self._clock = clock
        self._transport: Optional[asyncio.DatagramTransport] = None
        self._last_reply_by_source: Dict[str, float] = {}
        self._closed = asyncio.Event()
        self._response = json.dumps(
            {
                'magic': RESPONSE_MAGIC,
                'version': DISCOVERY_VERSION,
                'service': 'washbot-api',
                'api_version': 'v1',
                'robot_id': config.robot_id,
                'robot_name': config.robot_name,
                'api_port': config.port,
            },
            ensure_ascii=False,
            separators=(',', ':'),
        ).encode('utf-8')

    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self._transport = transport  # type: ignore[assignment]

    def datagram_received(
        self,
        data: bytes,
        address: Tuple[str, int],
    ) -> None:
        try:
            request = json.loads(data.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(request, dict):
            return
        version = request.get('version')
        if (
            request.get('magic') != DISCOVERY_MAGIC
            or not isinstance(version, int)
            or isinstance(version, bool)
            or version != DISCOVERY_VERSION
        ):
            return

        source_ip = str(address[0])
        now = self._clock()
        last_reply = self._last_reply_by_source.get(source_ip)
        if (
            last_reply is not None
            and now - last_reply < self.config.udp_discovery_throttle_s
        ):
            return
        self._last_reply_by_source[source_ip] = now
        if len(self._last_reply_by_source) > 256:
            cutoff = now - 60.0
            self._last_reply_by_source = {
                source: timestamp
                for source, timestamp in self._last_reply_by_source.items()
                if timestamp >= cutoff
            }

        transport = self._transport
        if transport is None:
            return
        try:
            transport.sendto(self._response, address)
        except OSError:
            LOGGER.debug('UDP discovery reply failed', exc_info=True)

    def error_received(self, error: Exception) -> None:
        LOGGER.debug('UDP discovery socket error: %s', error)

    def connection_lost(self, error: Optional[Exception]) -> None:
        self._transport = None
        self._closed.set()
        if error is not None:
            LOGGER.debug('UDP discovery socket closed with error: %s', error)

    async def wait_closed(self) -> None:
        await self._closed.wait()


class UdpDiscoveryService:
    """Own one UDP responder on the FastAPI asyncio event loop."""

    def __init__(self, config: ApiConfig) -> None:
        self.config = config
        self._transport: Optional[asyncio.DatagramTransport] = None
        self._protocol: Optional[UdpDiscoveryProtocol] = None
        self.running = False

    async def start(self) -> None:
        if self.running:
            return
        if not self.config.udp_discovery_enabled:
            LOGGER.info('UDP discovery disabled')
            return
        loop = asyncio.get_running_loop()
        try:
            transport, protocol = await loop.create_datagram_endpoint(
                lambda: UdpDiscoveryProtocol(self.config),
                local_addr=(
                    DISCOVERY_BIND_HOST,
                    self.config.udp_discovery_port,
                ),
            )
        except OSError:
            LOGGER.exception(
                'UDP discovery failed to bind %s:%d',
                DISCOVERY_BIND_HOST,
                self.config.udp_discovery_port,
            )
            return
        self._transport = transport  # type: ignore[assignment]
        self._protocol = protocol  # type: ignore[assignment]
        self.running = True
        LOGGER.info(
            'UDP discovery listening on %s:%d',
            DISCOVERY_BIND_HOST,
            self.config.udp_discovery_port,
        )

    async def stop(self) -> None:
        transport = self._transport
        protocol = self._protocol
        self._transport = None
        self._protocol = None
        self.running = False
        if transport is None:
            return
        transport.close()
        if protocol is not None:
            try:
                await asyncio.wait_for(protocol.wait_closed(), timeout=1.0)
            except asyncio.TimeoutError:
                LOGGER.debug('UDP discovery close callback timed out')
        LOGGER.info('UDP discovery stopped')
