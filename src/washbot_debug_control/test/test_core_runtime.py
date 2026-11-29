import copy
import hashlib
import json
import pytest
from washbot_debug_tests.stack_preparation import compile_stack
from washbot_debug_control.mapping_runtime import check_map
from washbot_debug_control.navigation_runtime import transition
from washbot_debug_tests.workbay_ros import correlate_real_completion
from washbot_debug_control.model import ControlError
from washbot_debug_control.artifacts.manager import ArtifactManager


@pytest.mark.parametrize('mode',['47','48.1','48.1-legacy','48.2'])
def test_core_plan_keeps_source_controller_and_motion_boundary(planner,mode):
    plan,relation=compile_stack(planner,mode)
    assert plan.runtime_program is None and not plan.motion_capable
    assert relation['mode']==mode and relation['task']=='NOT_STARTED'
    assert relation['backend']=='isolated_real_components'
    assert 'follow_bridge' not in relation['stack_argv'] and 'base_driver' not in relation['stack_argv']
    for argv in relation['stack_argv'].values():
        assert not any(x in argv for x in ['start_protocol5_task_coordinator:=true','autostart:=true'])
    if mode=='47':assert relation['mapping_engine']=='rtabmap' and 'rtabmap' in relation['stack_argv']


def test_mapping_uses_original_pipeline_and_explicit_test_inputs(planner):
    _,relation=compile_stack(planner,'48.1-legacy',with_mapping=True,fixture_inputs=True)
    assert relation['fake_data_used'] and relation['fixture_source']['sha256']
    assert 'start_slam:=true' in relation['stack_argv']['mapping_support']
    assert 'start_protocol5_task_coordinator:=false' in relation['stack_argv']['mapping_support']
    with pytest.raises(ValueError):compile_stack(planner,'49',with_mapping=True)
    with pytest.raises(ValueError):compile_stack(planner,'48.2',fixture_inputs=True)


def test_map_data_and_frame_required():
    good={'header':{'frame_id':'map'},'info':{'width':2,'height':1},'data':[0,100]}
    assert check_map(good,'map')==[]
    assert 'MAP_FRAME_MISMATCH' in check_map(good,'odom')
    assert 'MAP_NOT_OBSERVED' in check_map(None,'map')
    bad=copy.deepcopy(good);bad['data']=[-1,-1]
    assert 'NO_OBSERVED_MAP_CELLS' in check_map(bad,'map')


def test_map_artifact_requires_observed_acquisition_proof(tmp_path):
    path=tmp_path/'map.posegraph';path.write_text('serialized output')
    evidence={'session_id':'s','producer':'slam_toolbox','frame_id':'map','observation_kind':'ISOLATED_SYNTHETIC_INPUT',
        'observation':{'status':'MAP_OBSERVED'},'outputs':{str(path):hashlib.sha256(path.read_bytes()).hexdigest()}}
    proof=tmp_path/'source.json';proof.write_text(json.dumps(evidence))
    manager=ArtifactManager(tmp_path,'s','48.1')
    result=manager.register('posegraph',path,'slam_toolbox','map',frame_proof='observed_map',frame_evidence=proof,
        source_session_id='s',observation_kind='ISOLATED_SYNTHETIC_INPUT')
    assert result.valid and result.validation_status=='VALIDATED'
    assert result.observation_kind=='ISOLATED_SYNTHETIC_INPUT'
    evidence['session_id']='other';proof.write_text(json.dumps(evidence))
    result=manager.register('posegraph',path,'slam_toolbox','map',frame_proof='observed_map',frame_evidence=proof,
        source_session_id='s',observation_kind='ISOLATED_SYNTHETIC_INPUT')
    assert not result.valid and result.frame_id=='UNKNOWN'


def test_unbound_legacy_completion_is_never_current_task_success():
    assert correlate_real_completion('48.2','COMPLETED','task',{})['status']=='UNVERIFIED_COMPLETION'
    assert correlate_real_completion('48.1',{'state':'COMPLETED','task_uuid':'old'},'new',{'generation':3})['status']=='UNVERIFIED_COMPLETION'
    assert correlate_real_completion('48.2',{'state':'COMPLETED','task_uuid':'task','source_context':{'generation':3}},'task',{'generation':3})['status']=='UNVERIFIED_COMPLETION'


def test_lifecycle_rejection_and_unexpected_state_are_not_success():
    class ROS:
        service_allowlist=set()
        state=1
        def lifecycle(self,name):return {'id':self.state}
        def call(self,*args):return {'success':False}
    class Supervisor:
        def status(self):return []
    ros=ROS()
    with pytest.raises(ControlError,match='rejected'):transition(ros,'controller_server',2,Supervisor(),.01)
    ros.state=4
    with pytest.raises(ControlError,match='Unexpected'):transition(ros,'controller_server',3,Supervisor(),.01)


def test_humble_launch_array_tag_is_data_not_python_execution():
    import yaml
    from washbot_debug_control.navigation_runtime import load_launch_parameters
    assert load_launch_parameters('nodes: !!python/tuple [controller_server, planner_server]')['nodes']==['controller_server','planner_server']
    with pytest.raises(yaml.constructor.ConstructorError):
        load_launch_parameters('x: !!python/object/apply:os.system [echo forbidden]')


def test_missing_sample_gid_never_uses_isolated_proof_on_real_backend():
    from types import SimpleNamespace
    from washbot_debug_control.mapping_runtime import source_binding
    endpoint=SimpleNamespace(endpoint_gid=bytes([1,2]),node_name='sensor',node_namespace='/')
    ros=SimpleNamespace(node=SimpleNamespace(get_publishers_info_by_topic=lambda topic:[endpoint]))
    metric={'publisher_gids':[],'endpoint_gids_before':['0102'],'samples':10}
    result=source_binding(ros,{'backend':'real_readonly'},None,'/scan',metric)
    assert not result['verified'] and result['message_gids']==[]
    metric['publisher_gids']=['0102']
    assert source_binding(ros,{'backend':'real_readonly'},None,'/scan',metric)['method']=='MESSAGE_GID'
    metric['samples']=0
    assert not source_binding(ros,{'backend':'real_readonly'},None,'/scan',metric)['verified']


def test_mapping_service_rejection_timeout_and_missing_output_are_not_success(tmp_path):
    from types import SimpleNamespace
    from washbot_debug_control.mapping_runtime import save_mapping
    from washbot_debug_control.model import FailureCode
    class ROS:
        service_allowlist=set()
        failure=None
        result=1
        def get_service(self,typ):return SimpleNamespace(Response=SimpleNamespace(RESULT_SUCCESS=0))
        def call(self,*args):
            if self.failure:raise self.failure
            return {'result':self.result}
    observed={'status':'MAP_OBSERVED','frame':'map'}
    supervisor=SimpleNamespace(start=lambda *args:None,wait=lambda *args,**kwargs:0)
    for name in ('rejected','timeout','missing'):(tmp_path/name).mkdir()
    ros=ROS()
    with pytest.raises(ControlError,match='rejected'):
        save_mapping(ros,{},tmp_path/'rejected','s',observed,supervisor=supervisor)
    ros.failure=ControlError(FailureCode.TIMEOUT,'service deadline')
    with pytest.raises(ControlError,match='deadline'):
        save_mapping(ros,{},tmp_path/'timeout','s',observed,supervisor=supervisor)
    ros.failure=None;ros.result=0
    with pytest.raises(ControlError,match='without map YAML'):
        save_mapping(ros,{},tmp_path/'missing','s',observed,supervisor=supervisor)
