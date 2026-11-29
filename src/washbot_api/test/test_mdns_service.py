import builtins
from io import StringIO

import washbot_api.mdns_service as mdns_module
from washbot_api.mdns_service import MdnsService


def test_prefer_default_route_address():
    addresses = [
        ('eth0', '192.168.10.2'),
        ('wlan0', '10.10.32.38'),
    ]

    assert MdnsService._prefer_default_route_addresses(
        addresses, ['wlan0']
    ) == ['10.10.32.38']


def test_fall_back_to_all_operational_addresses_without_default_route():
    addresses = [
        ('eth0', '192.168.10.2'),
        ('wlan0', '10.10.32.38'),
    ]

    assert MdnsService._prefer_default_route_addresses(
        addresses, []
    ) == ['192.168.10.2', '10.10.32.38']


def test_default_route_uses_lowest_metric(tmp_path):
    route_table = tmp_path / 'route'
    route_table.write_text(
        'Iface Destination Gateway Flags RefCnt Use Metric Mask MTU Window IRTT\n'
        'wlan0 00000000 01200A0A 0003 0 0 600 00000000 0 0 0\n'
        'usb0 00000000 0180A8C0 0003 0 0 800 00000000 0 0 0\n'
        'eth0 000AA8C0 00000000 0001 0 0 100 00FFFFFF 0 0 0\n',
        encoding='ascii',
    )

    assert MdnsService._default_route_interfaces(
        str(route_table)
    ) == ['wlan0']


def test_active_interfaces_are_filtered_to_default_route(monkeypatch):
    class FakeSocket:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

        def fileno(self):
            return 7

    addresses = {
        'eth0': '192.168.10.2',
        'wlan0': '10.10.32.38',
    }

    def fake_ioctl(_fd, _request_code, request):
        interface = request.split(b'\0', 1)[0].decode('ascii')
        return (
            b'\0' * 20
            + mdns_module.socket.inet_aton(addresses[interface])
            + b'\0' * 8
        )

    real_open = builtins.open

    def fake_open(path, *args, **kwargs):
        if str(path).endswith('/operstate'):
            return StringIO('up\n')
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr(
        mdns_module.socket,
        'if_nameindex',
        lambda: [(2, 'eth0'), (3, 'wlan0')],
    )
    monkeypatch.setattr(
        mdns_module.socket, 'socket', lambda *_args, **_kwargs: FakeSocket()
    )
    monkeypatch.setattr(
        mdns_module,
        'fcntl',
        type('FakeFcntl', (), {'ioctl': staticmethod(fake_ioctl)}),
    )
    monkeypatch.setattr(builtins, 'open', fake_open)
    monkeypatch.setattr(
        MdnsService,
        '_default_route_interfaces',
        staticmethod(lambda: ['wlan0']),
    )

    assert MdnsService._active_interface_ipv4_addresses() == [
        '10.10.32.38'
    ]
