import os
import sys
import pytest
from washbot_debug_control.supervisor.process import Supervisor
from washbot_debug_control.model import ControlError


def test_reuse_requires_same_command_environment_and_identity(tmp_path):
    sup = Supervisor('a', tmp_path)
    command = [sys.executable, '-c', 'import time; time.sleep(30)']
    env = dict(os.environ, ROS_DOMAIN_ID='31')
    record = sup.start('child', command, env)
    try:
        assert sup.ensure('child', command, env) is record
        with pytest.raises(ControlError):
            sup.ensure('child', command, dict(env, ROS_DOMAIN_ID='32'))
        with pytest.raises(ControlError):
            sup.ensure('child', command+['different'], env)
    finally:
        sup.stop(record)


def test_explicit_handle_transfer_changes_only_current_owner(tmp_path):
    source, receiver = Supervisor('source', tmp_path/'source'), Supervisor('receiver', tmp_path/'receiver')
    record = source.start('child', [sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        source.transfer('child', receiver)
        assert not source.owns(record) and receiver.owns(record)
        assert record.created_by_session == 'source'
        assert source.rollback() == []
        assert receiver.poll('child') is None
    finally:
        (receiver if 'child' in receiver.records else source).stop(record)


def test_transfer_records_identity_and_refuses_detached_owner(tmp_path):
    import json
    from washbot_debug_control.model import FailureCode
    source=Supervisor('source',tmp_path/'source');receiver=Supervisor('receiver',tmp_path/'receiver')
    record=source.start('child',[sys.executable,'-c','import time; time.sleep(30)'])
    try:
        with pytest.raises(ControlError) as error:source.transfer('child',None)
        assert error.value.code==FailureCode.HANDOFF_FAILED and source.owns(record)
        source.transfer('child',receiver)
        evidence=json.loads((tmp_path/'source/handoff.json').read_text())
        assert evidence['status']=='TRANSFERRED' and evidence['birth_identity']==record.birth_identity
        assert record.ownership=='TRANSFERRED' and receiver.owns(record)
    finally:
        (receiver if 'child' in receiver.records else source).stop(record)
