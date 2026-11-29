"""Lost read responses may be retried; state changes are never replayed."""
from types import SimpleNamespace
import pytest
from washbot_debug_control.model import ControlError,FailureCode
from washbot_debug_control.navigation_runtime import transition


class Ros:
    def __init__(self,states,change_error=False):
        self.states=iter(states);self.reads=0;self.changes=[]
        self.service_allowlist=set();self.change_error=change_error
    def lifecycle(self,name):
        self.reads+=1;state=next(self.states)
        if isinstance(state,Exception):raise state
        return {'id':state}
    def call(self,name,typ,fields):
        self.changes.append((name,typ,fields))
        if self.change_error:raise ControlError(FailureCode.TIMEOUT,'lost change response')
        return {'success':True}
    def spin(self,*args):pass


def timeout():return ControlError(FailureCode.TIMEOUT,'lost read response')


def test_one_lost_read_requires_real_response_and_confirmed_target():
    ros=Ros([timeout(),1,2])
    result=transition(ros,'controller_server',2,SimpleNamespace(status=lambda:[]),1.)
    assert result['before']==1 and result['after']==2
    assert len(result['read_retries'])==1 and ros.reads==3
    assert ros.changes==[('/controller_server/change_state','lifecycle_msgs/srv/ChangeState',{'transition':{'id':1}})]


def test_persistent_read_timeout_never_changes_state():
    ros=Ros([timeout(),timeout()])
    with pytest.raises(ControlError,match='lost read response'):
        transition(ros,'controller_server',2,SimpleNamespace(status=lambda:[]),1.)
    assert ros.reads==2 and ros.changes==[]


def test_lost_change_response_never_replays_or_infers_success():
    ros=Ros([1],change_error=True)
    with pytest.raises(ControlError,match='lost change response'):
        transition(ros,'controller_server',2,SimpleNamespace(status=lambda:[]),1.)
    assert ros.reads==1 and len(ros.changes)==1


def test_non_timeout_read_failure_is_not_retried():
    ros=Ros([ControlError(FailureCode.READINESS_FAILED,'invalid state response')])
    with pytest.raises(ControlError,match='invalid state response'):
        transition(ros,'controller_server',2,SimpleNamespace(status=lambda:[]),1.)
    assert ros.reads==1 and ros.changes==[]
