"""Workflow lifecycle tests use finite local children, never robot I/O."""
import os
import sys
from types import SimpleNamespace
import pytest
from washbot_debug_control.model import CommandPlan,CheckResult,CheckStatus
from washbot_debug_control.safety.client import SafetyClient
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.supervisor.process import Supervisor


def test_dependency_start_cannot_bypass_mcu_inhibit_and_is_cleaned(root,tmp_path):
    events=[]
    def startup(supervisor):
        events.append('base')
        supervisor.start('base',[sys.executable,'-c','import time;time.sleep(30)'])
    def safety(operation,args):
        events.append(operation)
        return CheckResult(operation,CheckStatus.FAIL,'MCU reports fault 1793')
    plan=CommandPlan('manual','manual','manual_control','native_v2',True,(),runtime_supported=True)
    result=SessionRunner(SessionStore(tmp_path),SafetyClient(safety)).execute(
        plan,{},root,{},[],[],start_dependencies=startup,
        workload=lambda _:pytest.fail('inhibited worker must never start'),
        confirm=lambda:pytest.fail('fault must not be acknowledged automatically'))
    assert events==['base','query','stop']
    assert result.motion_capable and result.result=='SAFETY_NOT_READY'
    assert result.state.value=='CLEANED'
    assert result.processes[0]['state']=='stopped'


def test_ros_component_logs_belong_to_session(tmp_path):
    sup=Supervisor('logs',tmp_path)
    script="import os,pathlib; p=pathlib.Path(os.environ['ROS_LOG_DIR']); p.mkdir(parents=True); (p/'node.log').write_text('ERROR sensor disconnected')"
    sup.start('camera',[sys.executable,'-c',script],{})
    assert sup.wait('camera',5)==0
    assert sup.rollback()==[]
    assert (tmp_path/'logs/camera/node.log').read_text()=='ERROR sensor disconnected'


class CapturingSupervisor:
    def __init__(self):self.calls=[]
    def start(self,name,command,env):self.calls.append((name,command))


def test_rtab_starts_only_missing_inputs_and_uses_original_stack(root,tmp_path,monkeypatch):
    import washbot_debug_control.camera as camera
    import washbot_debug_control.environment as environment
    from washbot_debug_control.rtab import start_inputs
    starts=[]
    monkeypatch.setattr(camera,'ensure_camera',lambda *a:starts.append('camera'))
    monkeypatch.setattr(environment,'robot_state_command',lambda *a:(['existing-urdf'],{}))
    serial=tmp_path/'lidar';serial.touch();monkeypatch.setenv('C1_SERIAL_PORT',str(serial))
    ros=SimpleNamespace(node=SimpleNamespace(
        get_node_names_and_namespaces=lambda:[],
        get_publishers_info_by_topic=lambda topic:[]))
    sup=CapturingSupervisor()
    start_inputs(sup,SimpleNamespace(root=root),ros,tmp_path,start_driver=lambda *_: starts.append('base'))
    assert starts==['base','camera']
    assert [n for n,_ in sup.calls]==['robot_description','lidar','mapping_support']
    support=sup.calls[-1][1]
    assert 'washbot_mapping.launch.py' in support
    assert 'start_slam:=false' in support
    assert 'protocol_profile:=6.0-rc1' in support
    assert 'start_lidar:=false' in support and 'start_robot_state_publisher:=false' in support
    assert all('nav2' not in ' '.join(cmd) for _,cmd in sup.calls)
    assert 'serial_port:='+str(serial) in sup.calls[1][1]


def test_rtab_reuses_existing_inputs_without_owning_or_stopping_them(root,tmp_path,monkeypatch):
    import washbot_debug_control.camera as camera
    from washbot_debug_control.rtab import start_inputs
    monkeypatch.setattr(camera,'ensure_camera',lambda *a:None)
    ros=SimpleNamespace(node=SimpleNamespace(
        get_node_names_and_namespaces=lambda:[('robot_state_publisher','/'),('ekf_filter_node','/')],
        get_publishers_info_by_topic=lambda _: [object()]))
    sup=CapturingSupervisor()
    start_inputs(sup,SimpleNamespace(root=root),ros,tmp_path,start_driver=lambda *_: None)
    assert sup.calls==[]


def test_duplicate_odom_cannot_start_mapping(root,tmp_path,monkeypatch):
    import washbot_debug_control.camera as camera
    from washbot_debug_control.rtab import start_inputs
    monkeypatch.setattr(camera,'ensure_camera',lambda *a:None)
    ros=SimpleNamespace(node=SimpleNamespace(
        get_node_names_and_namespaces=lambda:[('robot_state_publisher','/')],
        get_publishers_info_by_topic=lambda t:[object()]*(2 if t=='/odom' else 1)))
    sup=CapturingSupervisor()
    with pytest.raises(ValueError,match='里程计'):
        start_inputs(sup,SimpleNamespace(root=root),ros,tmp_path,start_driver=lambda *_: None)
    assert sup.calls==[]


def test_product_registry_and_install_sources_have_no_historical_dispatch(root):
    from washbot_debug_control.profiles.loader import Registry
    registry=Registry.load(root)
    for name in ('47','48.1','48.1-legacy','48.2','32.8','51'):
        with pytest.raises(Exception):registry.resolve(name)
    assert not hasattr(registry,'component_profiles')
    runtime=root/'src/washbot_debug_control/washbot_debug_control'
    for module in ('workbay','workbay_fake','workbay_ros','preparation','preparation_ros',
                   'preparation_wire','stack_preparation','isolation','planner','static_profiles','bindings'):
        assert not (runtime/(module+'.py')).exists()
    assert not (root/'src/washbot_debug_control/config/static_profiles.yaml').exists()


def test_rtab_drive_without_mapping_does_not_start_base(registry,tmp_path,monkeypatch):
    from washbot_debug_control import workflows
    monkeypatch.setattr(workflows,'manual_drive',lambda *a:pytest.fail('mapping is not active'))
    with pytest.raises(ValueError,match='先开始建图'):
        workflows.execute(SessionStore(tmp_path),registry,'rtab',{'action':'drive'})
