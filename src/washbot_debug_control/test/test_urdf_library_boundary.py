import hashlib
import json
from pathlib import Path
import pytest
from washbot_debug_control.environment import robot_state_command
from washbot_debug_control.model import ControlError


def test_unknown_library_is_refused_outside_isolation_and_substitute_stays_exact(tmp_path,monkeypatch):
    from washbot_debug_control.profiles import loader
    from washbot_debug_tests import stack_preparation
    from washbot_debug_control import environment
    bad=tmp_path/'bad.so';bad.write_bytes(b'changed unverified library')
    good=tmp_path/'good.so';good.write_bytes(b'reviewed substitute')
    original_manifest=tmp_path/'original.md5';original_manifest.write_text('0'*32+'  '+str(bad).lstrip('/')+'\n')
    substitute_manifest=tmp_path/'substitute.md5';substitute_manifest.write_text(hashlib.md5(good.read_bytes()).hexdigest()+'  '+str(good).lstrip('/')+'\n')
    rules={'observed_path':str(bad),'observed_bad_sha256':'previous',
        'original_package_manifest':str(original_manifest),'verified_substitute':str(good),
        'verified_sha256':hashlib.sha256(good.read_bytes()).hexdigest(),'substitute_package_manifest':str(substitute_manifest)}
    (tmp_path/'runtime_bindings.yaml').write_text(json.dumps({'runtime_compatibility':{'urdfdom_model':rules}}))
    monkeypatch.setattr(loader,'config_directory',lambda:tmp_path)
    monkeypatch.setattr('platform.machine',lambda:'aarch64')
    with pytest.raises(ControlError,match='Unreviewed'):robot_state_command(tmp_path,tmp_path)
    def forbidden():raise ControlError(__import__('washbot_debug_control.model',fromlist=['FailureCode']).FailureCode.CONFIG_ERROR,'not isolated')
    monkeypatch.setattr(stack_preparation,'assert_isolation',forbidden)
    with pytest.raises(ControlError,match='not isolated'):robot_state_command(tmp_path,tmp_path,isolated=True)
    monkeypatch.setattr(stack_preparation,'assert_isolation',lambda:None)
    source=tmp_path/'src/washbot_description/urdf/washbot_navigation.urdf.xacro';source.parent.mkdir(parents=True);source.write_text('<robot/>')
    monkeypatch.setattr(environment.subprocess,'check_output',lambda *args,**kw:'<robot/>')
    command,evidence=robot_state_command(tmp_path,tmp_path,isolated=True)
    assert command[:2]==['env','LD_PRELOAD='+str(good)]
    assert evidence['selection']=='EXPLICIT_ISOLATED_VERIFIED_SUBSTITUTE'
    good.write_bytes(b'unreviewed substitute')
    with pytest.raises(ControlError,match='verification failed'):robot_state_command(tmp_path,tmp_path,isolated=True)
