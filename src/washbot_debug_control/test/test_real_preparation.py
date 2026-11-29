import copy
import struct
import pytest
from washbot_debug_tests.preparation import compile_preparation
from washbot_debug_tests.preparation_ros import Series, assess_wire, PreparationROS
from washbot_debug_tests.preparation_wire import decode_fields, udp_payload
from washbot_debug_control.model import ControlError


def test_readonly_io_rejects_mutation_without_ros(planner):
    _, relation = compile_preparation(planner, '48.1', backend='real_readonly', interface='test0')
    adapter = PreparationROS(relation)
    for typ in ('std_srvs/srv/Trigger', 'nav2_msgs/action/FollowPath', 'rcl_interfaces/srv/SetParameters'):
        with pytest.raises(ValueError): adapter.call('/base/communication_rearm_ack', typ)


@pytest.mark.parametrize('mode', ['48.1', '48.1-legacy', '48.2'])
def test_preparation_keeps_bound_profile_and_has_no_task(planner, mode):
    plan, relation = compile_preparation(planner, mode, backend='real_readonly', interface='test0')
    assert plan.runtime_program is None and not plan.motion_capable
    assert plan.static_contract is relation
    assert relation['mode'] == mode and relation['fake_data_used'] is False
    assert relation['motion_authority_granted_by_session'] is False
    assert 'follow_bridge' in relation['blocked_starts']
    assert relation['deadlines']['task'] == 'NOT_RESOLVED_AND_NOT_EXECUTABLE'


@pytest.mark.parametrize('kwargs', [{'backend':'isolated_ros_fake'}, {'backend':'real_readonly','starts':['base_driver']}, {'backend':'real_readonly','seconds':float('nan')}, {'backend':'real_readonly','seconds':0}])
def test_invalid_boundary_rejected(planner, kwargs):
    with pytest.raises(ControlError): compile_preparation(planner, '48.1', interface='test0', **kwargs)


@pytest.mark.parametrize('relative',[
    'src/washbot_base_driver/src/base_driver_node.cpp',
    'src/washbot_base_driver/src/protocol5_runtime.cpp',
    'src/washbot_base_driver/include/washbot_base_driver/protocol5_runtime.hpp',
])
def test_preparation_rejects_changed_parallel_chassis_bytes(planner,monkeypatch,relative):
    from pathlib import Path
    target=planner.registry.root/relative
    original=Path.read_bytes
    def read(path):
        return b'unknown chassis change\n' if path==target else original(path)
    monkeypatch.setattr(Path,'read_bytes',read)
    with pytest.raises(ControlError,match='Preparation source requires review'):
        compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')


def test_distinct_sequence_header_and_freshness():
    s=Series()
    s.add({'boot_id':1,'session_id':2,'command_generation':3}, 10., 100., token=65535, modulus=65536, stamp=10)
    s.add({'boot_id':1,'session_id':2,'command_generation':3}, 10.1, 100.1, token=0, modulus=65536, stamp=110)
    assert s.summary(10.11,.2)['status']=='READY'
    s.add({},10.12,100.12,token=0,modulus=65536,stamp=120)
    assert 'DUPLICATE_OR_REVERSED_SEQUENCE' in s.summary(10.13,.2)['reasons']
    assert 'STALE_OR_FRESHNESS_UNRESOLVED' in s.summary(11.,.2)['reasons']
    t=Series();t.add({},1.,100.,token=1,header_ns=90_000_000_000);t.add({},1.1,100.1,token=2,header_ns=90_100_000_000)
    assert 'HEADER_STALE' in t.summary(1.11,.2)['reasons']


def test_identity_changes_reject():
    s=Series()
    s.add({'boot_id':1,'session_id':2,'command_generation':3}, 1.,100.,token=1)
    s.add({'boot_id':1,'session_id':2,'command_generation':4}, 1.1,100.1,token=2)
    assert 'BOOT_SESSION_GENERATION_CHANGED' in s.summary(1.11,.2)['reasons']


def wire_data():
    samples=[]
    for n, t in enumerate((10.,10.05,10.1)):
        for kind,v in [(5,dict(protocol_profile_major=5,protocol_profile_minor=0,firmware_major=0,firmware_minor=0,firmware_patch=1,hardware_revision=0,capability_bits=11,build_id=17)),
                       (2,dict(boot_id=17,session_id_echo=0,stamp_ms=100+n*50,status_flags=6,safety_state=3)),
                       (6,dict(boot_id=17,session_id_echo=0,stamp_ms=100+n*50,mode=0,state=0,fault_code=0)),
                       (7,dict(stamp_ms=100+n*50,status=3))]:
            v['frame_seq']=n
            samples.append(dict(kind=kind,value=v,receive_monotonic=t,receive_wall=100+t))
    return {'samples':samples,'end_monotonic':10.12,'errors':{}}


def test_passive_communication_does_not_authorize_motion(planner):
    _,e=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    result=assess_wire(wire_data(),e)
    assert result['communication']=='READY'
    assert result['motion_authorization']=='DENIED'
    assert result['host_command_generation']=='NOT_OBSERVED'
    assert result['host_rearm_required']=='NOT_OBSERVED'
    assert not result['motion_authority_granted_by_session']


@pytest.mark.parametrize('field,value', [('capability_bits',0),('protocol_profile_major',4),('firmware_patch',0)])
def test_wire_identity_rejects_incompatible_device(planner,field,value):
    _,e=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    w=wire_data()
    for s in w['samples']:
        if s['kind']==5:s['value'][field]=value
    assert assess_wire(w,e)['device_identity']=='REJECTED'
    assert assess_wire(w,e)['communication']=='NOT_READY'


def test_wire_session_mismatch_and_stopped_data(planner):
    _,e=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    w=wire_data()
    for s in w['samples']:
        if s['kind']==6:s['value']['session_id_echo']=19
    assert not assess_wire(w,e)['boot_session_consistent']
    w=wire_data();w['end_monotonic']=13.
    assert assess_wire(w,e)['communication']=='NOT_READY'


def test_wire_decoder_uses_real_message_layouts():
    b=struct.pack('<BBBBBHII',5,0,0,0,1,7,11,123)
    assert decode_fields(5,3,b)['build_id']==123
    assert decode_fields(7,1,struct.pack('<I9iBBh',10,*range(9),3,1,2500))['temperature_cdeg']==2500


def test_modified_preparation_relation_rejected_before_processes(planner,tmp_path):
    from washbot_debug_tests.preparation import execute_preparation
    from washbot_debug_control.session.manifest import SessionStore
    plan,relation=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    relation['preparation_argv']['lidar'].append('unreviewed:=true')
    with pytest.raises(ControlError,match='relation changed'):
        execute_preparation(SessionStore(tmp_path/'sessions'),planner,plan,relation)
    assert not (tmp_path/'sessions').exists()


def test_task_observation_has_own_source_period_not_base_safety_lease(planner,tmp_path):
    from washbot_debug_tests.preparation import task_publish_period
    _,relation=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    source=relation['task_observation_contract']['source']['path']
    assert relation['freshness']['task']==task_publish_period(source)==.5
    assert relation['freshness']['system']==.3
    samples=Series()
    samples.add({'state':0},10.,100.)
    samples.add({'state':0},10.5,100.5)
    assert samples.summary(10.9,relation['freshness']['task'],continuity_required=False)['status']=='READY'
    assert samples.summary(11.1,relation['freshness']['task'],continuity_required=False)['status']=='NOT_READY'
    assert samples.summary(10.9,relation['freshness']['system'])['status']=='NOT_READY'
    assert samples.summary(10.9,relation['freshness']['task'],continuity_required=False)['max_gap_s']==.5
    path=tmp_path/'unresolved.py'
    path.write_text('self.create_timer(runtime_value, self._publish_state)')
    with pytest.raises(ControlError,match='period unresolved'):task_publish_period(path)
