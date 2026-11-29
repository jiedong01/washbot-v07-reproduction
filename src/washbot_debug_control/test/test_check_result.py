import pytest
from washbot_debug_control.model import CheckResult, CheckStatus
from washbot_debug_control.readiness.checks import evaluate, nav2


def test_unavailable_ros_is_never_pass():
    assert all(result.status == CheckStatus.SKIP for result in evaluate(["lidar", "odom", "imu", "tf", "nav2", "protocol5_base"]))


def test_log_text_is_not_a_check_result():
    with pytest.raises(ValueError):
        CheckResult("sensor", "READY")


def test_nav2_checks_actual_outputs():
    observed = {"node_outputs": {"controller_server": "/cmd_vel_nav", "behavior_server": "/cmd_vel_nav"}, "lifecycle": {"controller_server": "active", "behavior_server": "active"}, "action_servers": ["/follow_path", "/spin", "/drive_on_heading"]}
    assert nav2(observed).status == CheckStatus.PASS
    observed["node_outputs"]["controller_server"] = "/cmd_vel_real_test"
    assert nav2(observed).status == CheckStatus.FAIL
    assert nav2({"topics": {}}).status == CheckStatus.WARN


def test_mode48_does_not_weaken_existing_positive_readiness():
    observed = {"node_outputs": {"controller_server": "/mode48/nav2/cmd_vel", "behavior_server": "/mode48/nav2/cmd_vel"}, "lifecycle": {"controller_server": "active", "behavior_server": "active"}, "action_servers": ["/follow_path", "/spin", "/drive_on_heading"]}
    assert nav2(observed, mode48=True).status == CheckStatus.WARN
    observed["mode48_existing_readiness"] = CheckResult("existing", CheckStatus.SKIP, "unavailable")
    assert nav2(observed, mode48=True).status == CheckStatus.SKIP
