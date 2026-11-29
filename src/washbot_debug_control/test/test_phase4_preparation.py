from copy import deepcopy
from washbot_debug_tests.preparation_ros import assess_host_protocol, topic_readiness, assess_wire
from washbot_debug_tests.preparation import compile_preparation
from test_real_preparation import wire_data


def host():
    common={'boot_id':3,'session_id_echo':4,'status_flags':0,'safety_state':0}
    return {k:{'status':'READY','reasons':[],'last':dict(common,**extra)} for k,extra in {
        'base':{},'system':{'fault_code':0},'link':{'session_id':4,'command_generation':5,
        'communication_ready':True,'communication_rearm_required':True,'motion_allowed':False}}.items()}


def test_communication_and_health_never_clear_motion_inhibit(planner):
    data=host();data['system']['last']['fault_code']=1793
    value=assess_host_protocol(data)
    assert value['communication']=='READY' and value['device_health']=='FAULT_REPORTED'
    assert value['motion_authorization']=='DENIED' and not value['motion_authority_granted_by_session']
    _,relation=compile_preparation(planner,'48.1',backend='real_readonly',interface='test0')
    wire=wire_data()
    for row in wire['samples']:
        if row['kind']==6:row['value']['fault_code']=1793
    value=assess_wire(wire,relation)
    assert value['communication']=='READY' and value['device_health']=='FAULT_REPORTED'
    assert value['fault_code_hex']=='0x0701' and value['motion_authorization']=='DENIED'
    assert relation['base_runtime']['cold_start_status']=='BLOCKED_INITIALIZATION_SIDE_EFFECTS'


def test_host_context_and_safety_state_mismatch():
    for mutate,reason in [(lambda d:d['system']['last'].update(session_id_echo=9),'BOOT_SESSION_MISMATCH_OR_NOT_OBSERVED'),
        (lambda d:d['base']['last'].update(safety_state=2),'BASE_LINK_SAFETY_STATE_MISMATCH'),
        (lambda d:d['link']['reasons'].append('BOOT_SESSION_GENERATION_CHANGED'),'GENERATION_OR_SESSION_CHANGED')]:
        data=host();mutate(data);result=assess_host_protocol(data)
        assert reason in result['reasons'] and result['communication']=='NOT_READY'


def test_stale_header_and_missing_sensor_are_not_graph_readiness():
    assert topic_readiness({'reasons':['HEADER_STALE'],'sample_count':50,'status':'NOT_READY'})=='STALE_SOURCE_DATA'
    assert topic_readiness({'reasons':[],'sample_count':0,'status':'NOT_OBSERVED'})=='INPUT_NOT_READY'
