"""Execution boundary checks run in ordinary offline CI, without ROS imports."""
from copy import deepcopy
from dataclasses import replace
import json
import pytest
from washbot_debug_tests.workbay import IsolatedBackend, WorkbayRunner, compile_execution, MODES
from washbot_debug_control.model import ControlError
from washbot_debug_control.session.manifest import SessionStore


@pytest.mark.parametrize('name',['washbot_debug_control','washbot_bringup','washbot_api'])
def test_only_verified_candidate_python_develop_paths_are_accepted(tmp_path,name):
    from washbot_debug_tests.workbay import reviewed_develop_path
    root=tmp_path;candidate=root/'install_v2';path=root/'build_v2'/name
    source=root/'src'/name/name
    source.mkdir(parents=True);path.mkdir(parents=True)
    (path/name).symlink_to(source,target_is_directory=True)
    original=source.parent/'package.xml';original.write_text('verified package')
    installed=candidate/name/'share'/name/'package.xml'
    installed.parent.mkdir(parents=True);installed.write_bytes(original.read_bytes())
    record={'package':name,'source':str(source)}
    proof={'python_develop_paths':{str(path):record}}
    assert reviewed_develop_path(path,candidate,proof)
    assert not reviewed_develop_path(path,candidate,{})
    record['source']=str(root/'unreviewed')
    assert not reviewed_develop_path(path,candidate,proof)
    record['source']=str(source)
    installed.write_text('different candidate package')
    assert not reviewed_develop_path(path,candidate,proof)
    installed.write_bytes(original.read_bytes())
    (path/name).unlink();(path/name).symlink_to(tmp_path/'other',target_is_directory=True)
    assert not reviewed_develop_path(path,candidate,proof)
    unknown=root/'build_v2/unreviewed'
    proof['python_develop_paths'][str(unknown)]={'package':'unreviewed','source':str(source)}
    assert not reviewed_develop_path(unknown,candidate,proof)


@pytest.fixture
def isolated_env(monkeypatch):
    for key, value in {'WASHBOT_V2_ROS_TEST': '1', 'ROS_DOMAIN_ID': '187', 'ROS_LOCALHOST_ONLY': '1',
                       'FINAL_MOTION_CHAIN_READY': '0'}.items():
        monkeypatch.setenv(key, value)


@pytest.mark.parametrize('mode', MODES)
def test_single_typed_contract_no_compatibility_view(planner, isolated_env, mode, tmp_path):
    plan = planner.plan(mode, environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'nfc': True, 'start': 'START'})
    assert plan.runtime_program is None
    bound = compile_execution(planner, plan, IsolatedBackend())
    argv = bound['source_argv']['workbay_mapping']
    assert 'start_nfc_sim:=true' in argv
    assert 'serial_port:=/dev/washbot_debug_fake' in argv
    assert ('start_nav2:=true' in argv) == (mode == '48.1')
    assert ('start_semantic:=true' in argv) == (mode == '48.2')
    launch = next(s for s in plan.steps if s.action == 'start_launch')
    assert launch.details['args'] == dict(v.split(':=', 1) for v in argv[4:])
    cmd = IsolatedBackend().command('follow_bridge', bound, tmp_path / 'execution.json')
    assert cmd[3:cmd.index('-r')] == bound['source_argv']['follow_bridge'][4:]
    assert all('/washbot_debug_test/workbay' in cmd[i+1] for i, v in enumerate(cmd) if v == '-r')


@pytest.mark.parametrize('change', ['condition', 'operation', 'argv', 'cleanup', 'service', 'program'])
def test_unreviewed_contract_rejected_before_side_effect(planner, isolated_env, change):
    plan = planner.plan('48.1', environment={}, inputs={'serial': '/dev/washbot_debug_fake'})
    contract = deepcopy(plan.static_contract)
    if change == 'condition':
        contract['stages'][0]['when'] = {'unknown': True}
    elif change == 'operation':
        contract['stages'].append({'operation': 'unknown'})
    elif change == 'argv':
        next(s for s in contract['stages'] if 'argv' in s)['argv'].append('max_mapping_linear_speed:=99')
    elif change == 'cleanup':
        contract['cleanup']['on_success'] = 'ignore'
    elif change == 'service':
        next(s for s in contract['stages'] if s['operation'] == 'service')['name'] = '/production/start'
    else:
        plan = replace(plan, runtime_program={'archetype': 'workbay_follow'})
    with pytest.raises(ControlError):
        compile_execution(planner, replace(plan, static_contract=contract), IsolatedBackend())


def test_changed_profile_condition_is_unimplemented(planner, isolated_env):
    plan = planner.plan('48.1', environment={}, inputs={'serial': '/dev/washbot_debug_fake'})
    planner.registry.static_profiles['48.1']['stages'][0]['when'] = {'new': True}
    with pytest.raises(ControlError, match='Unreviewed'):
        compile_execution(planner, plan, IsolatedBackend())


@pytest.mark.parametrize('key,value', [('ROS_DOMAIN_ID', '0'), ('ROS_LOCALHOST_ONLY', '0'),
                                      ('WASHBOT_V2_ROS_TEST', '0'), ('FINAL_MOTION_CHAIN_READY', '1'),
                                      ('AMENT_PREFIX_PATH', '/home/sunrise/ros2_ws/install')])
def test_isolation_cannot_fall_back(planner, isolated_env, monkeypatch, tmp_path, key, value):
    monkeypatch.setenv(key, value)
    plan = planner.plan('48.1', environment={}, inputs={'serial': '/dev/washbot_debug_fake'})
    runner = WorkbayRunner(SessionStore(tmp_path))
    session = runner.execute(planner, plan, backend=IsolatedBackend())
    assert session.result == 'CONFIG_ERROR'
    assert session.processes == []
    assert session.state.value == 'CLEANED'
    assert json.loads((tmp_path / session.session_id / 'result.json').read_text())['result'] == 'CONFIG_ERROR'


def test_device_production_and_retention_are_explicitly_blocked(planner, isolated_env):
    for serial in ('/dev/ttyUSB0', None):
        plan = planner.plan('48.2', environment={}, inputs={'serial': serial} if serial else {})
        with pytest.raises(ControlError, match='serial='):
            compile_execution(planner, plan, IsolatedBackend())
    with pytest.raises(ControlError, match='NOT_IMPLEMENTED'):
        IsolatedBackend(retention='durable_handoff')
    with pytest.raises(ControlError, match='Explicit reviewed'):
        compile_execution(planner, plan, None)


def test_failed_ros_open_does_not_cleanup_an_unopened_context(planner, isolated_env, tmp_path, monkeypatch):
    import washbot_debug_tests.workbay_ros as transport
    calls = []
    class MissingROS:
        def __init__(self, *args):
            pass
        def __enter__(self):
            calls.append('enter')
            from washbot_debug_control.model import FailureCode
            raise ControlError(FailureCode.DEPENDENCY_MISSING, 'ROS interfaces unavailable')
        def __exit__(self, *args):
            pytest.fail('Unopened transport was closed again')
    monkeypatch.setattr(transport, 'WorkbayROS', MissingROS)
    plan = planner.plan('48.2', environment={}, inputs={'serial': '/dev/washbot_debug_fake'})
    result = WorkbayRunner(SessionStore(tmp_path)).execute(planner, plan, backend=IsolatedBackend())
    assert calls == ['enter']
    assert result.result == 'DEPENDENCY_MISSING'
    assert result.state.value == 'CLEANED' and result.processes == []


def test_unimplemented_nfc_branch_refused_before_ros_or_processes(planner, isolated_env, tmp_path, monkeypatch):
    import washbot_debug_tests.workbay_ros as transport
    monkeypatch.setattr(transport.WorkbayROS, '__enter__', lambda self: pytest.fail('Unimplemented NFC started ROS'))
    plan = planner.plan('48.1', environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'nfc': True, 'start': 'START'})
    result = WorkbayRunner(SessionStore(tmp_path)).execute(planner, plan, backend=IsolatedBackend())
    assert result.result == 'CONFIG_ERROR'
    assert 'NOT_IMPLEMENTED: isolated NFC node adapter' in result.failure_reason['reason']
    assert result.state.value == 'CLEANED' and result.processes == []
