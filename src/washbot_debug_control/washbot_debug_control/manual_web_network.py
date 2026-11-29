"""Advertise the manual web listener using the current network interfaces.

Only inspect local interface addresses; do not connect to any robot endpoint.
The per-session URL contains a secret and must not be put into persistent logs.
"""
import ipaddress
import json
import os
import pwd
import shlex
import socket
import subprocess
from urllib.parse import quote


def _usable_ipv4(value):
    try:
        address = ipaddress.IPv4Address(value)
    except ipaddress.AddressValueError:
        return False
    return not (address.is_loopback or address.is_link_local or address.is_multicast
                or address.is_unspecified or address.is_reserved)


def local_ipv4_addresses():
    """Return current usable IPv4 addresses, never assume a hotspot subnet."""
    addresses = set()
    try:
        result = subprocess.run(['ip', '-j', '-4', 'address', 'show', 'up'],
                                check=True, capture_output=True, text=True, timeout=2)
        for interface in json.loads(result.stdout):
            for info in interface.get('addr_info', []):
                address = info.get('local', '')
                if info.get('family') == 'inet' and _usable_ipv4(address):
                    addresses.add(address)
    except (OSError, subprocess.SubprocessError, ValueError, TypeError):
        # Some installations lack iproute2; hostname resolution is only a
        # fallback and is not guaranteed to list every interface.
        try:
            for item in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                address = item[4][0]
                if _usable_ipv4(address):
                    addresses.add(address)
        except OSError:
            pass
    return sorted(addresses, key=lambda value: int(ipaddress.IPv4Address(value)))


def listener_access(port, access_token):
    """Return URLs and SSH forwarding examples without printing credentials."""
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('invalid listening port')
    if (not isinstance(access_token, str) or not access_token.isascii()
            or not access_token or len(access_token) > 128):
        raise ValueError('invalid session token')
    fragment = quote(access_token, safe='')
    addresses = local_ipv4_addresses()
    username = pwd.getpwuid(os.getuid()).pw_name
    urls = [f'http://{address}:{port}/#{fragment}' for address in addresses]
    forward = f'ssh -N -L 127.0.0.1:{port}:127.0.0.1:{port} '
    # The laptop's SSH alias and identity may differ from its LAN address.
    tunnels = [forward + 'SUNRISE_SSH_HOST']
    tunnels.extend(forward + shlex.quote(username + '@' + address) for address in addresses)
    return {'urls': urls, 'ssh_tunnels': tunnels,
            'forwarded_url': f'http://127.0.0.1:{port}/#{fragment}'}
