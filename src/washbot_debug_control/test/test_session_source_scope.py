import subprocess
from washbot_debug_control.session.manifest import git_state


def test_runtime_git_scope_preserves_declared_source_and_excludes_history(tmp_path):
    subprocess.run(['git','init',str(tmp_path)],check=True,capture_output=True)
    (tmp_path/'src/washbot_debug_control').mkdir(parents=True)
    (tmp_path/'src/washbot_debug_control/runtime.py').write_text('candidate')
    (tmp_path/'src/device.yaml').write_text('declared configuration')
    (tmp_path/'old-run').mkdir();(tmp_path/'old-run/large.log').write_text('historical evidence')
    state=git_state(tmp_path,['src/device.yaml'])
    assert 'src/washbot_debug_control/runtime.py' in state['working_tree_state']
    assert 'src/device.yaml' in state['working_tree_state']
    assert 'old-run' not in state['working_tree_state']
    assert state['working_tree_state_scope']==['src/washbot_debug_control','tools/debug_control_plane_baseline',
        'docs/debug_control_plane_v2','.github','src/device.yaml']
    assert state['source_commit']=='UNKNOWN'
