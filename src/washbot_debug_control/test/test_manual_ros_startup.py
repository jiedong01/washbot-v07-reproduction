import pytest
from washbot_debug_control.manual_ros_startup import prepare_heading_driver


def base_values():
    return dict(state_timeout_ms=200, system_state_timeout_ms=300, cmd_timeout_ms=250,
                stopped_linear_threshold=.02, stopped_angular_threshold=.03,
                stopped_confirm_frames=3)


def extra_values():
    return dict(valid_ms=100, imu_stale_threshold_ms=200, base_state_topic='/base/state',
                base_link_state_topic='/base/link_state', system_state_topic='/base/system_state',
                imu_topic='/imu/data', diagnostics_topic='/diagnostics',
                mode_command_topic='/base/mode_command',
                communication_rearm_ack_topic='/base/communication_rearm_ack')


def test_prepare_uses_driver_actual_topics_and_checks_lease_bounds():
    settings, topics = prepare_heading_driver(base_values(), extra_values())
    assert settings['cmd_timeout_ms'] == 250 and settings['valid_ms'] == 100
    assert topics['base'] == '/base/state' and topics['command'] == '/base/heading_command'
    bad = extra_values(); bad['valid_ms'] = 250
    with pytest.raises(ValueError): prepare_heading_driver(base_values(), bad)
    bad = extra_values(); bad['imu_stale_threshold_ms'] = 201
    with pytest.raises(ValueError): prepare_heading_driver(base_values(), bad)
    bad = extra_values(); bad['imu_topic'] = 'relative/topic'
    with pytest.raises(ValueError): prepare_heading_driver(base_values(), bad)


def test_rejects_missing_or_nonfinite_stopped_thresholds():
    bad = base_values(); bad['stopped_linear_threshold'] = float('nan')
    with pytest.raises(ValueError): prepare_heading_driver(bad, extra_values())
    bad = base_values(); del bad['stopped_confirm_frames']
    with pytest.raises(ValueError): prepare_heading_driver(bad, extra_values())
