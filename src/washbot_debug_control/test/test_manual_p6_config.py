"""P6 timing settings and preservation of existing user configuration."""
from pathlib import Path
import pytest

from washbot_debug_control.manual_p6_config import _parse, open_p6_user_config


DATA = b"""version: 2
input_timeout_ms: 800
feedback_timeout_s: 0.5
renewal_interval_ms: 100
disconnect_timeout_ms: 300
stop_timeout_s: 2.0
web_port: 0
owner_state_dir: ""
"""


def test_existing_user_configuration_is_required(tmp_path):
    user = tmp_path / 'manual_p6.yaml'
    with pytest.raises(ValueError, match='没有与P6协议适配的网页端的配置文件manual_p6.yaml'):
        open_p6_user_config(user)
    assert not user.exists()
    user.write_bytes(DATA)
    config = open_p6_user_config(user)
    assert config.applied.input_timeout_ms == 800
    assert config.applied.renewal_interval_ms == 100
    assert config.applied.disconnect_timeout_ms == 300
    user.write_bytes(DATA.replace(b'web_port: 0', b'web_port: 9000'))
    assert open_p6_user_config(user).applied.web_port == 9000
    assert user.read_bytes().endswith(b'owner_state_dir: ""\n')


@pytest.mark.parametrize('replacement', [
    (b'renewal_interval_ms: 100', b'renewal_interval_ms: 300'),
    (b'disconnect_timeout_ms: 300', b'disconnect_timeout_ms: 100'),
    (b'stop_timeout_s: 2.0', b'stop_timeout_s: 0'),
    (b'owner_state_dir: ""', b'owner_state_dir: relative'),
])
def test_rejects_invalid_timing_or_state_directory(replacement):
    with pytest.raises(ValueError):
        _parse(DATA.replace(*replacement))



def test_nul_in_owner_state_path_is_rejected():
    from washbot_debug_control.manual_p6_config import P6ManualSettings
    with pytest.raises(ValueError):
        P6ManualSettings(2, 100, 800, 0.5, 300, 2, 0, '/tmp/' + chr(0))
