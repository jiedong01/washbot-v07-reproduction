import json,sqlite3
from pathlib import Path
import pytest
from washbot_debug_control.ui import menu,MENU
from washbot_debug_control.workflows import execute,plan_workflow
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.logs import read_recent
from washbot_debug_control.rtab import validate_database,save_database


def test_menu_has_exactly_six_no_startup_io(registry,tmp_path,monkeypatch):
    import subprocess
    monkeypatch.setattr(subprocess,'Popen',lambda *a,**k:pytest.fail('menu has side effects'))
    outputs=[];keys=iter(['0'])
    assert menu(registry,SessionStore(tmp_path),read=lambda _:next(keys),write=outputs.append)==0
    assert outputs==[MENU]
    assert all(w not in MENU for w in ['STATIC','LEGACY','Profile','48.','诊断'])


def test_bad_feature_action_and_input_rejected(registry):
    for feature,values in [('auto',{'action':'rearm'}),('manual',{'velocity':99}),('camera',{'action':'START'}),('49',{})]:
        with pytest.raises(ValueError):plan_workflow(registry,feature,values)


def test_noninteractive_auto_and_unimplemented_apply_never_start(registry,tmp_path,monkeypatch):
    import subprocess
    monkeypatch.setattr(subprocess,'Popen',lambda *a,**k:pytest.fail('unconfirmed real adapter started'))
    for feature,action in [('auto','start'),('camera','apply')]:
        with pytest.raises(RuntimeError):execute(SessionStore(tmp_path),registry,feature,{'action':action})
    assert not list(tmp_path.iterdir())


def test_log_reads_bounded_and_refuses_symlink(tmp_path):
    store=SessionStore(tmp_path/'sessions');logs=store.directory/'s/logs';logs.mkdir(parents=True)
    (logs/'base.log').write_text('line\n'*50000+'ERROR MCU disconnected\n')
    private=tmp_path/'private';private.write_text('must not read')
    (logs/'camera.log').symlink_to(private)
    result=read_recent(tmp_path,store,'base',True,2)
    assert result[0]['lines']==['ERROR MCU disconnected']
    assert read_recent(tmp_path,store,'camera')==[]
    with pytest.raises(ValueError):read_recent(tmp_path,store,'../private')


def test_rtab_database_save_rejects_empty_unknown_and_live_sessions(tmp_path):
    folder=tmp_path/'s';folder.mkdir();path=folder/'rtab_test.db'
    with sqlite3.connect(path) as d:
        for name in ('Node','Data','Admin'):d.execute('CREATE TABLE '+name+'(id INTEGER)')
    with pytest.raises(ValueError,match='观测节点'):validate_database(path)
    with sqlite3.connect(path) as d:d.execute('INSERT INTO Node VALUES(1)')
    assert validate_database(path)['nodes']==1  # MOCK SQLite schema only, no physical map claim
    (folder/'session.json').write_text(json.dumps({'requested_mode':'rtab','state':'RUNNING','end_time':None}))
    with pytest.raises(ValueError,match='收尾'):save_database(SessionStore(tmp_path),'s')
    with pytest.raises(ValueError):save_database(SessionStore(tmp_path),'../escape')


def test_component_logs_include_ros_files_without_starting_components(tmp_path,monkeypatch):
    monkeypatch.setenv('HOME',str(tmp_path/'home'))
    ros=Path.home()/'.ros/log';ros.mkdir(parents=True)
    (ros/'base_driver_node.log').write_text('ERROR MCU fault 1793\n')
    (ros/'camera_node.log').write_text('camera connected\n')
    rows=read_recent(tmp_path,SessionStore(tmp_path/'sessions'),'base',True)
    assert len(rows)==1 and rows[0]['lines']==['ERROR MCU fault 1793']
    assert read_recent(tmp_path,SessionStore(tmp_path/'sessions'),'camera')[0]['lines']==['camera connected']


def test_rtab_save_requires_normal_owned_writer_exit(tmp_path):
    folder=tmp_path/'s';folder.mkdir()
    with sqlite3.connect(folder/'rtab_test.db') as db:
        for name in ('Node','Data','Admin'):db.execute('CREATE TABLE '+name+'(id INTEGER)')
        db.execute('INSERT INTO Node VALUES(1)')
    record={'component':'rtabmap','session_id':'s','started_by_session':True,
            'state':'stopped','exit_code':0,'shutdown_signals':[2]}
    state={'requested_mode':'rtab','state':'CLEANED','result':'COMPLETED',
           'end_time':'2026-10-21T00:00:00Z','processes':[record]}
    for changes in ({'exit_code':-9},{'shutdown_signals':[2,15]},{'started_by_session':False},
                    {'session_id':'other'},{'state':'running'}):
        state['processes']=[dict(record,**changes)]
        (folder/'session.json').write_text(json.dumps(state))
        with pytest.raises(ValueError,match='写入进程'):save_database(SessionStore(tmp_path),'s')
    state['processes']=[record];(folder/'session.json').write_text(json.dumps(state))
    mapping = {'map_frame': 'map', 'save_requested': True, 'configuration_sources': {'test': 'fixture'}}
    (folder/'rtab-session.json').write_text(json.dumps(mapping))
    manifest = save_database(SessionStore(tmp_path),'s')
    assert manifest['validation_status'] == 'DATABASE_INTEGRITY_VERIFIED'
    assert manifest['source_frame'] == 'map' and manifest['session_id'] == 's'
    assert manifest['mapping_configuration'] == mapping['configuration_sources']


def test_current_task_reads_worker_logs_and_prefers_running_session(tmp_path):
    import os
    store=SessionStore(tmp_path/'sessions')
    for name,state in [('active','RUNNING'),('newer','CLEANED')]:
        folder=store.directory/name;(folder/'logs').mkdir(parents=True)
        (folder/'session.json').write_text(json.dumps({'state':state}))
        (folder/'logs/worker.log').write_text(name+' worker output\n')
    os.utime(store.directory/'active/session.json',(1,1))
    rows=read_recent(tmp_path,store,'task')
    assert any(row['lines']==['active worker output'] and row['path'].endswith('logs/worker.log')
               for row in rows)
    assert any(row['path'].endswith('active/session.json') for row in rows)
    assert not any('/newer/' in row['path'] for row in rows)



def test_manual_session_evidence_visible_in_task_logs(tmp_path):
    store = SessionStore(tmp_path / 'sessions')
    folder = store.directory / 'manual_session'
    (folder / 'logs').mkdir(parents=True)
    record = {'state': 'CLEANED', 'requested_mode': 'manual', 'readiness_results': [
        {'name': 'manual_stop', 'observed': {'events': [{
            'target_heading_rad': 0.3, 'actual_heading_rad': 0.2,
            'heading_error_rad': 0.1, 'feedback_age_s': 0.02,
            'stopped_confirmed': True}], 'configuration': 'unchanged'}}]}
    (folder / 'session.json').write_text(json.dumps(record, indent=2))
    rows = read_recent(tmp_path, store, 'task')
    text = '\n'.join(line for row in rows for line in row['lines'])
    for field in ('target_heading_rad', 'actual_heading_rad', 'heading_error_rad',
                  'feedback_age_s', 'stopped_confirmed', 'configuration'):
        assert field in text
