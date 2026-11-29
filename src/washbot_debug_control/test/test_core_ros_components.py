"""Opt-in actual installed ROS components, each in a fresh network namespace.

Synthetic scan/wheel/IMU inputs are explicit. TF/EKF/SLAM/Nav2/controllers are
original installed nodes. No MCU endpoint, authorization bridge or task goal.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import pytest

pytestmark=pytest.mark.skipif(os.environ.get('WASHBOT_V2_CORE_ROS_TEST')!='1',
    reason='Requires reviewed candidate ARM/Humble packages and isolated network namespaces')


def run_preparation(root,directory,mode,*options):
    command=[sys.executable,str(root/'src/washbot_debug_control/test/core_session.py'),'--workspace',str(root),
        '--session-dir',str(directory),'prepare-stack',mode,'--backend','isolated_real_components',
        '--observe-seconds','2',*options]
    directory.mkdir()
    with (directory/'cli.log').open('w') as output:
        completed=subprocess.run(command,stdout=output,stderr=subprocess.STDOUT,timeout=180)
    files=list(directory.glob('*/stack-preparation.json'))
    assert len(files)==1,(completed.returncode,directory)
    result=json.loads(files[0].read_text())
    assert result['session']['state']=='CLEANED',result['session'].get('failure_reason')
    assert result['session']['result']=='STACK_PREPARATION_PARTIAL',result['session'].get('failure_reason')
    assert result['motion_authorization']=='NOT_GRANTED' and result['task']=='NOT_STARTED'
    assert result['cleanup']['external_processes_terminated'] is False
    assert all(p['state'] in ('stopped','exited') for p in result['cleanup']['processes'])
    assert result['source_install_identity']
    return result,files[0].parent


@pytest.fixture(scope='module')
def mapping_session(tmp_path_factory):
    root=Path(__file__).resolve().parents[3]
    result,folder=run_preparation(root,tmp_path_factory.mktemp('core')/'mapping','48.1-legacy',
        '--with-mapping','--fixture-inputs')
    assert result['core_inputs']['status']=='READY'
    assert result['mapping']['status']=='MAP_OBSERVED'
    assert result['fake_data_used'] is True
    outputs=result['mapping_save']['artifacts']
    assert len(outputs)==4 and all(a['valid'] and a['frame_id']=='map' for a in outputs)
    assert json.loads((folder/'artifacts.json').read_text())==outputs
    assert result['session']['artifacts']==outputs
    assert all(a['observation_kind']=='ISOLATED_SYNTHETIC_INPUT' for a in outputs)
    assert result['workbay']['software_interfaces']=='OBSERVED'
    return root,result,folder


def test_original_mapping_save_posegraph_and_cleanup(mapping_session):
    _,result,_=mapping_session
    assert 'rtabmap' not in result['actual_argv']
    assert result['mapping_save']['physical_acceptance']=='NOT_TESTED'


@pytest.mark.parametrize('mode',['48.1','48.2'])
def test_original_workbay_components_and_nav2_lifecycle(mapping_session,tmp_path,mode):
    root,_,_=mapping_session
    flags=['--with-mapping','--fixture-inputs']
    if mode=='48.1':flags+=['--exercise-lifecycle']
    result,_=run_preparation(root,tmp_path/'stack',mode,*flags)
    assert result['mapping']['status']=='MAP_OBSERVED'
    assert result['core_inputs']['status']=='READY'
    assert result['workbay']['software_interfaces']=='OBSERVED'
    if mode=='48.1':
        nav=result['navigation']
        assert nav['lifecycle_status']=='NAV2_LIFECYCLE_ACTIVE'
        assert nav['action_status']=='ACTION_SERVERS_READY'
        assert nav['output_owner_status']=='MOTION_OUTPUT_OWNER_VERIFIED'
        assert 'robot_state_publisher' not in result['execution']['lifecycle_nodes']
        assert all(v['after']==2 for v in result['deactivation'].values())
    else:
        assert result['workbay']['completion']['status']=='UNVERIFIED_COMPLETION'




def test_missing_camera_does_not_become_rtabmap_ready(mapping_session,tmp_path):
    root,_,_=mapping_session
    result,_=run_preparation(root,tmp_path/'rtabmap','47','--fixture-inputs')
    assert result['mapping']['status']=='INPUT_NOT_READY'
    assert any('camera' in r for r in result['mapping']['reasons'])
    assert result['mapping']['database_export']=='BLOCKED_INPUT_AND_FRAME_PROOF'
