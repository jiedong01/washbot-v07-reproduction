import builtins
from washbot_debug_control.readiness.ros import observe_runtime
from washbot_debug_control.model import CheckStatus


def test_no_ros_returns_not_available_without_import_failure(monkeypatch):
    original = builtins.__import__
    def absent(name, *args, **kwargs):
        if name == 'rclpy' or name.startswith('rclpy.'):
            raise ImportError('synthetic absent ROS')
        return original(name, *args, **kwargs)
    monkeypatch.setattr(builtins, '__import__', absent)
    result = observe_runtime({'topics': {'/scan': 'sensor_msgs/msg/LaserScan'}})
    assert result.status == CheckStatus.SKIP and 'NOT_AVAILABLE' in result.reason
