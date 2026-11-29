import json
from pathlib import Path
import pytest
from washbot_debug_control.model import ControlError
from washbot_debug_control.photo import plan_photo
from washbot_debug_tests.stack_preparation import compile_stack, assert_isolation
from washbot_debug_control.profiles.loader import safe_yaml




@pytest.mark.parametrize('value',[{'motion':True},{'capture_keys':'wq'},{'capture_keys':'rc'},{'capture_keys':'$(evil)q'}])
def test_photo_motion_and_invalid_keys_fail(registry,value):
    with pytest.raises((ControlError,ValueError)):plan_photo(registry,value)


@pytest.mark.parametrize('mode',['48.1','48.1-legacy','48.2'])
def test_real_software_stack_preserves_controller_without_actuator(planner,mode):
    p,r=compile_stack(planner,mode)
    argv=json.dumps(r['stack_argv'])
    assert p.runtime_program is None and not p.motion_capable
    assert r['fake_data_used'] is False
    assert 'base_driver_node' not in argv and 'follow_debug_motion_bridge' not in argv
    assert 'autostart:=true' not in argv
    if mode=='48.1':
        assert 'mode48_1_nav2:=true' in argv and 'start_protocol5_task_coordinator:=false' in argv
        assert 'max_nav_linear_speed:=0.025' in argv
    elif mode=='48.1-legacy':assert 'vehicle_geometry_follow_node' in argv
    else:assert 'vehicle_lidar_follow_node' in argv and 'tagged_keyframe.launch.py' in argv


def test_real_stack_cannot_run_in_host_namespace():
    with pytest.raises((ControlError,OSError,ValueError)):assert_isolation()


def test_safe_loader_rejects_python_constructors():
    import yaml
    with pytest.raises(yaml.constructor.ConstructorError):safe_yaml('!!python/object/apply:os.system ["false"]')


def test_isolation_rejects_physical_or_active_tunnel():
    from washbot_debug_tests.isolation import verify_links
    lo={'ifname':'lo','link_type':'loopback'}
    tunnel={'ifname':'tunl0','link_type':'ipip','operstate':'DOWN','flags':['NOARP'],'address':'0.0.0.0'}
    assert verify_links([lo,tunnel])==[lo,tunnel]
    for bad in [dict(tunnel,ifname='eth0'),dict(tunnel,flags=['UP']),dict(tunnel,address='192.168.10.5')]:
        with pytest.raises(ValueError):verify_links([lo,bad])








def test_photo_backend_rechecks_motion_and_actual_argv(registry,tmp_path):
    from washbot_debug_control.photo import execute_photo
    from washbot_debug_control.session.manifest import SessionStore
    plan=plan_photo(registry,{'capture_keys':'q'})
    plan.static_contract['inputs']['motion']=True
    with pytest.raises(ControlError,match='未授权运动'):
        execute_photo(SessionStore(tmp_path/'sessions'),registry,plan)
    plan=plan_photo(registry,{'capture_keys':'q'})
    plan.static_contract['argv'].append('--motion')
    with pytest.raises(ControlError,match='contract changed'):
        execute_photo(SessionStore(tmp_path/'sessions'),registry,plan)
    assert not (tmp_path/'sessions').exists()


def test_stack_backend_rechecks_launch_before_any_import_or_process(planner,tmp_path,monkeypatch):
    import washbot_debug_tests.stack_preparation as backend
    from washbot_debug_control.session.manifest import SessionStore
    plan,relation=compile_stack(planner,'48.1')
    relation['stack_argv']['navigation'].append('start_protocol5_task_coordinator:=true')
    monkeypatch.setattr(backend,'assert_isolation',lambda:None)
    with pytest.raises(ControlError,match='contract changed'):
        backend.execute_stack(SessionStore(tmp_path/'sessions'),planner,plan,relation)
    assert not (tmp_path/'sessions').exists()
