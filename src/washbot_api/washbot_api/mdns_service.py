"""Optional zero-configuration mDNS advertisement for the local API."""

import ipaddress
import logging
import socket
import struct
from typing import Any, List, Sequence, Tuple

from .config import ApiConfig


LOGGER = logging.getLogger(__name__)

try:  # Linux interface inspection; hostname fallback keeps tests portable.
    import fcntl
except ImportError:  # pragma: no cover - non-Unix hosts.
    fcntl = None


class MdnsService:
    """Register and unregister one ``_washbot._tcp.local.`` service."""

    def __init__(self, config: ApiConfig) -> None:
        self.config = config
        self._zeroconf: Any = None
        self._service_info: Any = None
        self.registered = False

    def start(self) -> None:
        if not self.config.mdns_enabled:
            LOGGER.info('mDNS advertisement disabled')
            return
        try:
            from zeroconf import ServiceInfo, Zeroconf
        except ImportError:
            LOGGER.warning(
                'zeroconf is unavailable; mDNS advertisement disabled'
            )
            return

        addresses = self._local_ipv4_addresses()
        if not addresses:
            LOGGER.warning(
                'no non-loopback IPv4 address found; mDNS not registered'
            )
            return
        service_name = self.config.mdns_service_name or (
            f'{self.config.robot_id}.{self.config.mdns_service_type}'
        )
        properties = {
            b'service': b'washbot-api',
            b'api_version': b'v1',
            b'robot_id': self.config.robot_id.encode('utf-8'),
            b'robot_name': self.config.robot_name.encode('utf-8'),
        }
        info = ServiceInfo(
            type_=self.config.mdns_service_type,
            name=service_name,
            addresses=[
                ipaddress.ip_address(address).packed for address in addresses
            ],
            port=self.config.port,
            properties=properties,
            server=f'{socket.gethostname()}.local.',
        )
        try:
            self._zeroconf = Zeroconf(interfaces=addresses)
            self._service_info = info
            self._zeroconf.register_service(info)
            self.registered = True
            LOGGER.info(
                'mDNS registered: %s port=%d addresses=%s',
                service_name,
                self.config.port,
                ','.join(addresses),
            )
        except Exception:
            LOGGER.exception('mDNS registration failed')
            self.stop()

    @staticmethod
    def _local_ipv4_addresses() -> List[str]:
        active_addresses = MdnsService._active_interface_ipv4_addresses()
        if active_addresses:
            return active_addresses

        addresses: List[str] = []
        try:
            candidates = socket.getaddrinfo(
                socket.gethostname(),
                None,
                family=socket.AF_INET,
                type=socket.SOCK_DGRAM,
            )
        except OSError:
            candidates = []
        for candidate in candidates:
            address = candidate[4][0]
            parsed = ipaddress.ip_address(address)
            if parsed.is_loopback or parsed.is_unspecified:
                continue
            if address not in addresses:
                addresses.append(address)
        return addresses

    @staticmethod
    def _active_interface_ipv4_addresses() -> List[str]:
        """Return IPv4 addresses on interfaces currently operational.

        Hostname resolution can include configured-but-down Ethernet/USB
        interfaces.  On Linux, inspect the interface state and address so a
        service advertisement does not point clients at an unreachable NIC.
        If that information is unavailable, the caller falls back to the
        portable hostname-based discovery above.
        """
        if fcntl is None or not hasattr(socket, 'if_nameindex'):
            return []
        try:
            interfaces = socket.if_nameindex()
        except OSError:
            return []

        interface_addresses: List[Tuple[str, str]] = []
        request_code = 0x8915  # Linux SIOCGIFADDR
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError:
            return []
        with sock:
            for _, interface in interfaces:
                if interface == 'lo':
                    continue
                try:
                    state_path = f'/sys/class/net/{interface}/operstate'
                    with open(state_path, 'r', encoding='ascii') as stream:
                        state = stream.read().strip().lower()
                except OSError:
                    state = ''
                if state and state != 'up':
                    continue
                try:
                    request = struct.pack(
                        '256s', interface.encode('ascii')[:15]
                    )
                    result = fcntl.ioctl(
                        sock.fileno(), request_code, request
                    )
                    address = socket.inet_ntoa(result[20:24])
                except (OSError, UnicodeEncodeError, ValueError):
                    continue
                parsed = ipaddress.ip_address(address)
                if parsed.is_loopback or parsed.is_unspecified:
                    continue
                if not any(
                    existing == address
                    for _, existing in interface_addresses
                ):
                    interface_addresses.append((interface, address))
        return MdnsService._prefer_default_route_addresses(
            interface_addresses,
            MdnsService._default_route_interfaces(),
        )

    @staticmethod
    def _prefer_default_route_addresses(
        interface_addresses: Sequence[Tuple[str, str]],
        default_interfaces: Sequence[str],
    ) -> List[str]:
        """Prefer the operational interface carrying the default route."""
        preferred = [
            address
            for interface, address in interface_addresses
            if interface in default_interfaces
        ]
        if preferred:
            return preferred
        return [address for _, address in interface_addresses]

    @staticmethod
    def _default_route_interfaces(
        route_table_path: str = '/proc/net/route',
    ) -> List[str]:
        """Return lowest-metric active IPv4 default-route interfaces."""
        try:
            with open(route_table_path, 'r', encoding='ascii') as stream:
                lines = stream.readlines()
        except OSError:
            return []

        routes: List[Tuple[int, str]] = []
        for line in lines[1:]:
            fields = line.split()
            if len(fields) < 8:
                continue
            interface, destination, _, flags_text = fields[:4]
            if destination != '00000000' or fields[7] != '00000000':
                continue
            try:
                flags = int(flags_text, 16)
                metric = int(fields[6])
            except ValueError:
                continue
            if not flags & 0x1:  # Linux RTF_UP
                continue
            routes.append((metric, interface))
        if not routes:
            return []
        minimum_metric = min(metric for metric, _ in routes)
        return [
            interface
            for metric, interface in routes
            if metric == minimum_metric
        ]

    def stop(self) -> None:
        """Unregister before closing the zeroconf socket."""
        zeroconf = self._zeroconf
        service_info = self._service_info
        self._zeroconf = None
        self._service_info = None
        if zeroconf is None:
            self.registered = False
            return
        try:
            if service_info is not None:
                zeroconf.unregister_service(service_info)
            LOGGER.info('mDNS unregistered')
        except Exception:
            LOGGER.debug('mDNS unregister raised', exc_info=True)
        finally:
            try:
                zeroconf.close()
            except Exception:
                LOGGER.debug('mDNS close raised', exc_info=True)
            self.registered = False
