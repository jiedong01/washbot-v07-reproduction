from dataclasses import replace
import pytest
from washbot_debug_control.supervisor.process import Supervisor
from washbot_debug_control.supervisor.ownership import Identity
from washbot_debug_control.model import ControlError


def test_external_identity_verified_but_never_killed(tmp_path):
    identity = Identity(100, 'birth', 'boot', 1000, '/bin/ros', 'hash', 100, 100)
    observed = [identity]
    sup = Supervisor('a', tmp_path)
    external = sup.reuse('existing', identity, observer=lambda pid: observed[0])
    assert sup.poll('existing') is None
    with pytest.raises(ControlError):
        sup.stop(external)
    assert sup.rollback() == []
    assert external.alive()
    observed[0] = replace(identity, birth='reused-pid')
    assert sup.poll('existing') == 'IDENTITY_LOST'
    with pytest.raises(ControlError):
        Supervisor('b', tmp_path).reuse('existing', identity, observer=lambda pid: observed[0])
