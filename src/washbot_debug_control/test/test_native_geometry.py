import json
import pytest
from washbot_debug_control.camera import plan_measurement,confirm_candidate
from washbot_debug_control.native_geometry import geometry_options,run_worker
from washbot_debug_control.session.manifest import SessionStore


def test_only_reviewed_mount_options(registry):
    p=plan_measurement(registry,['--timeout','1'])
    assert p.static_contract['options']['timeout']==1
    assert p.static_contract['calibration_applied'] is False
    for argv in (['--apply'],['--timeout','nan'],['--timeout','0'],['--depth-topic','relative']):
        with pytest.raises((ValueError,RuntimeError)):plan_measurement(registry,argv)


def test_worker_failure_has_no_success_status(root,tmp_path):
    report=tmp_path/'result.json'
    assert run_worker(root,'removed',{},report)==1
    data=json.loads(report.read_text());assert data['status']=='FAIL' and not data['calibration_applied']


def test_candidate_confirmation_requires_unchanged_measurement(tmp_path):
    import hashlib
    folder=tmp_path/'s';folder.mkdir();measurement=folder/'geometry-result.json';measurement.write_text('{}')
    candidate={'measurement_sha256':hashlib.sha256(measurement.read_bytes()).hexdigest()}
    (folder/'calibration-candidate.json').write_text(json.dumps(candidate))
    store=SessionStore(tmp_path)
    with pytest.raises(ValueError):confirm_candidate(store,'s','yes')
    assert confirm_candidate(store,'s','CONFIRM')['applied'] is False
    measurement.write_text('{"changed":true}')
    with pytest.raises(ValueError):confirm_candidate(store,'s','CONFIRM')
    with pytest.raises(ValueError):confirm_candidate(store,'../other','CONFIRM')
