from washbot_debug_control import manual_web_network


def test_ssh_forward_example_uses_users_existing_alias_even_without_advertised_ips(monkeypatch):
    monkeypatch.setattr(manual_web_network, 'local_ipv4_addresses', lambda: [])
    access = manual_web_network.listener_access(43567, 'test_session_token')
    assert access['urls'] == []
    assert any('ssh -N -L 127.0.0.1:43567:127.0.0.1:43567 SUNRISE_SSH_HOST' in command
               for command in access['ssh_tunnels'])
    assert 'test_session_token' not in repr(access['ssh_tunnels'])
    assert access['forwarded_url'] == 'http://127.0.0.1:43567/#test_session_token'
