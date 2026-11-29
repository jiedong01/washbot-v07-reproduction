from washbot_debug_control.readiness.ros import observe_runtime
from washbot_debug_control.model import CheckStatus
import pytest


def test_structured_observations_cover_all_runtime_surfaces():
    class Ros:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def graph(self): return {'nodes': ['/driver'], 'topics': {'/scan': {'publishers': 1, 'subscribers': 2}}, 'services': {'/stop': ['std_srvs/srv/Trigger']}}
        def observe(self, topics, duration): return {'/scan': {'age_sec': .1, 'rate_hz': 10, 'samples': 10}}
        def lifecycle(self, name): return {'id': 3, 'label': 'active'}
        def parameters(self, name, values): return [{'type': 1, 'bool_value': False}]
        def action_available(self, name, typ): return True
        def tf_available(self, edges): return {'odom->base_link': True}
    result = observe_runtime({'topics': {'/scan': 'sensor_msgs/msg/LaserScan'}, 'lifecycle': ['/controller_server'],
                              'parameters': {'/controller_server': ['use_sim_time']}, 'actions': {'/follow_path': 'nav2_msgs/action/FollowPath'},
                              'tf': [('odom', 'base_link')]}, Ros)
    assert result.status == CheckStatus.PASS and 'not motion authorization' in result.reason
    assert result.observed['topics']['/scan']['subscribers'] == 2
    assert result.observed['observations']['/scan']['age_sec'] == .1
    assert result.observed['lifecycle']['/controller_server']['id'] == 3
    assert result.observed['actions']['/follow_path']


def test_service_timeout_cancels_future_and_releases_client():
    from types import SimpleNamespace
    from washbot_debug_control.readiness.ros import RosAdapter
    from washbot_debug_control.model import ControlError, FailureCode
    events = []
    future = SimpleNamespace(done=lambda: False, cancel=lambda: events.append('cancel'))
    client = SimpleNamespace(wait_for_service=lambda **kw: True, call_async=lambda request: future,
                             remove_pending_request=lambda item: events.append('remove'))
    adapter = RosAdapter()
    adapter.get_service = lambda name: SimpleNamespace(Request=lambda: object())
    adapter.set_fields = lambda request, values: None
    adapter.node = SimpleNamespace(create_client=lambda *args: client, destroy_client=lambda value: events.append('destroy'))
    adapter.executor = SimpleNamespace(spin_until_future_complete=lambda *a, **k: None)
    with pytest.raises(ControlError) as error:
        adapter.call('/existing', 'std_srvs/srv/Trigger')
    assert error.value.code == FailureCode.TIMEOUT
    assert events == ['cancel', 'remove', 'destroy']
