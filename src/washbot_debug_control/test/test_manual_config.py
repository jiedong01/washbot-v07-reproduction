from pathlib import Path

import pytest

from washbot_debug_control import manual_config
from washbot_debug_control.manual_config import ManualConfigSession


DEFAULT = """version: 1
forward_mps: 0.05
reverse_mps: 0.05
turn_degrees_per_second: 5.0
lead_degrees: 10.0
renewal_interval_ms: 100
disconnect_timeout_ms: 300
stop_timeout_s: 2.0
web_port: 0
"""


def test_external_edit_applies_on_next_session_without_overwrite(tmp_path):
    path = tmp_path / 'manual.yaml'
    path.write_text(DEFAULT)
    first = ManualConfigSession(path)
    changed = DEFAULT.replace('forward_mps: 0.05', 'forward_mps: 0.11')
    path.write_text(changed)
    assert first.applied.forward_mps == .05
    assert not first.close(normal_exit=True, stop_confirmed=True)
    assert path.read_text() == changed
    assert ManualConfigSession(path).applied.forward_mps == .11


def test_invalid_timing_duplicate_keys_and_invalid_values_fail_closed(tmp_path):
    path = tmp_path / 'manual.yaml'
    for text in (
        DEFAULT.replace('disconnect_timeout_ms: 300', 'disconnect_timeout_ms: 100'),
        DEFAULT + 'forward_mps: 0.19' + chr(10),
        DEFAULT.replace('forward_mps: 0.05', 'forward_mps: .nan'),
        DEFAULT.replace('forward_mps: 0.05', 'forward_mps: true'),
        DEFAULT + 'unknown: 4' + chr(10),
    ):
        path.write_text(text)
        with pytest.raises(ValueError):
            ManualConfigSession(path)


def test_symlink_configuration_is_rejected(tmp_path):
    target = tmp_path / 'actual.yaml'
    target.write_text(DEFAULT)
    link = tmp_path / 'manual.yaml'
    link.symlink_to(target)
    with pytest.raises(OSError):
        ManualConfigSession(link)


def test_initial_config_copy_never_overwrites_existing_user_file(tmp_path):
    default = tmp_path / 'default.yaml'
    default.write_text(DEFAULT)
    destination = tmp_path / 'runtime' / 'manual.yaml'
    config = manual_config.open_user_config(default, destination)
    assert config.applied.forward_mps == .05
    changed = DEFAULT.replace('forward_mps: 0.05', 'forward_mps: 0.11')
    destination.write_text(changed)
    again = manual_config.open_user_config(default, destination)
    assert again.applied.forward_mps == .11
    assert destination.read_text() == changed
