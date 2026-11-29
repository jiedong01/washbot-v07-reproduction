import json
from types import SimpleNamespace
from pathlib import Path
import pytest
from washbot_debug_control.artifacts.export import ArtifactExportRunner,save_map_image
from washbot_debug_control.model import CheckStatus


def test_native_saver_uses_existing_budget_and_is_owned(tmp_path):
    calls=[]
    supervisor=SimpleNamespace(start=lambda name,argv:calls.append((name,argv)),
        wait=lambda name,timeout:0)
    save_map_image(supervisor,tmp_path/'map',SimpleNamespace(timeout=10.),map_topic='/map')
    assert calls[0][0]=='map_saver'
    argv=calls[0][1]
    assert argv[:4]==['ros2','run','nav2_map_server','map_saver_cli']
    assert 'save_map_timeout:=10.0' in argv and 'map:=/map' in argv


@pytest.mark.parametrize('timeout',[0.,float('nan'),61.])
def test_native_saver_refuses_invalid_operation_budget(tmp_path,timeout):
    supervisor=SimpleNamespace(start=lambda *a:pytest.fail('invalid budget started saver'))
    with pytest.raises(ValueError):save_map_image(supervisor,tmp_path/'map',SimpleNamespace(timeout=timeout))


def test_native_saver_failure_cannot_be_an_export_pass(tmp_path):
    from washbot_debug_control.model import ControlError
    supervisor=SimpleNamespace(start=lambda *a:None,wait=lambda *a,**k:1)
    with pytest.raises(ControlError,match='Map saver failed'):
        save_map_image(supervisor,tmp_path/'map',SimpleNamespace(timeout=10.))


@pytest.mark.parametrize('scenario,outcome', [('mapping', 'MAP_AND_POSEGRAPH_SAVED'), ('completed', 'MAP_AND_POSEGRAPH_SAVED'), ('demo', 'EXPORT_FAILED'), ('serialize_failed', 'EXPORT_FAILED'), ('localize_failed', 'MAP_AND_POSEGRAPH_SAVED'), ('demo_missing', 'EXPORT_FAILED')])
def test_export_branches_prove_files_without_geometry_changes(tmp_path, scenario, outcome):
    prefix = tmp_path/'workbay_map'
    source = tmp_path/'source'
    source.mkdir()
    wheel = source/'original.yaml'
    wheel.write_text('wheels: []\n', encoding='utf-8')
    calls = []
    class Supervisor:
        def start(self, name, argv):
            calls.append(name)
            if name == 'map_saver':
                prefix.with_suffix('.yaml').write_text('image: workbay_map.pgm')
                prefix.with_suffix('.pgm').write_bytes(b'grid')
        def wait(self, *args, **kwargs):
            return 0
    class Ros:
        def graph(self):
            return {'services': {} if scenario.startswith('demo') else {'/slam_toolbox/serialize_map': [], '/washbot/semantic/localize_wheels': []}, 'topics': {'/map': {'publishers': 1}}}
        def call(self, name, typ, fields=None):
            calls.append(name)
            if 'serialize' in name:
                if scenario == 'serialize_failed':
                    return {'result': 1}
                for suffix in ('.posegraph', '.data'):
                    prefix.with_suffix(suffix).write_bytes(b'unchanged serialized data')
                return {'result': 0}
            return {'success': scenario != 'localize_failed'}
        def observe(self, topics, duration=1, before=None):
            if before:
                before()
            messages = {'/workbay_mapping/state': {'data': 'COMPLETED' if scenario in {'completed', 'localize_failed'} else 'MAPPING'},
                        '/washbot/map/wheel_stop_poses': {'header': {'frame_id': 'map'}, 'poses': [{'position': {'x': 1}}]},
                        '/washbot/map/wheel_stop_snapshot': {'data': json.dumps({'snapshot_path': str(wheel)})},
                        '/washbot/map/vehicle_envelope': None if scenario == 'demo_missing' else {'data': '{"length":4}'}}
            return {name: {'message': messages[name]} for name in topics}
    session = SimpleNamespace(session_id='test', artifacts=[])
    result = ArtifactExportRunner(Ros())({}, {'session': session, 'supervisor': Supervisor(), 'directory': tmp_path, 'snapshot_directory': source})
    assert result.observed['outcome'] == outcome
    assert result.status == (CheckStatus.FAIL if outcome == 'EXPORT_FAILED' else CheckStatus.PASS)
    assert 'demo' not in calls and '/washbot/semantic/localize_wheels' not in calls
    assert not (tmp_path/'wheel_stops.yaml').exists()
