"""Actual Protocol5 driver cold-start. Never runs on the robot network."""
import os
import time
from pathlib import Path
import pytest
pytestmark=pytest.mark.skipif(os.environ.get('WASHBOT_V2_ROS_TEST')!='1',reason='Explicit isolated ROS opt-in')


@pytest.fixture
def cold(root,tmp_path,monkeypatch,request):
    from washbot_debug_tests.manual_wire import WireMCU,loopback_command
    from washbot_debug_control.supervisor.process import Supervisor
    from washbot_debug_control.manual import ensure_driver,open_keyboard,close_keyboard
    options=dict(getattr(request,'param',{}));reuse=options.pop('reuse',False);rearm=options.pop('rearm',False)
    create_keyboard=options.pop('keyboard',True);create_driver=options.pop('driver',True)
    mcu=WireMCU(root,**options);sup=Supervisor('cold-start',tmp_path/'owned')
    original=Supervisor.start
    def start(self,name,command,*args,**kwargs):
        if name=='base_driver':command=loopback_command(command,mcu)
        return original(self,name,command,*args,**kwargs)
    monkeypatch.setattr(Supervisor,'start',start)
    module=node=None;external=None;evidence={}
    try:
        if create_driver:ensure_driver(sup,root)
        if reuse:
            external=sup;sup=Supervisor('reuse',tmp_path/'reused')
            ensure_driver(sup,root)
        if rearm:
            mcu.connected=False;time.sleep(.5);mcu.connected=True;time.sleep(.5)
        if create_keyboard:module,node,evidence=open_keyboard(root)
        yield mcu,sup,module,node,evidence
    finally:
        if node is not None:close_keyboard(module,node)
        errors=sup.rollback()
        if external:errors+=external.rollback()
        mcu.close()
        assert not errors


def spin(module,node,seconds):
    until=time.monotonic()+seconds
    while time.monotonic()<until:module.rclpy.spin_once(node,timeout_sec=.02)


@pytest.mark.parametrize('cold',[{}, {'ack':'echo_first'}],indirect=True)
def test_cold_zero_handshake_and_confirmed_stop(cold):
    mcu,sup,module,node,evidence=cold
    assert node.phase=='INITIALIZING'
    assert node.initialize(),node.failure
    assert node.link.motion_allowed and not node.link.fresh_twist_required
    assert node.driver_gate['motion_allowed']=='true'
    assert mcu.modes and mcu.acks
    assert all(vx==wz==0 for _,_,_,vx,wz,_ in mcu.commands)
    node._handle_key('w');spin(module,node,.12)
    assert any(vx>0 for _,_,_,vx,_,_ in mcu.commands)
    spin(module,node,.4)
    assert mcu.commands[-1][3:5]==(0,0)
    assert node.confirm_stop()
    assert node.events[-1]['event']=='MCU_REPORTED_STOP'


@pytest.mark.parametrize('cold',[{'ack':'missing'},{'ack':'stale'},{'fault':1793},{'odom':False},{'estop':True}],indirect=True)
def test_cold_refuses_without_real_protocol_conditions(cold):
    mcu,sup,module,node,_=cold
    assert not node.initialize(3.)
    assert node.phase=='FAILED'
    node._handle_key('w');spin(module,node,.1)
    assert all(vx==wz==0 for _,_,_,vx,wz,_ in mcu.commands)
    assert not any(e['event']=='ZERO_AND_ACK_CONFIRMED' for e in node.events)
    assert not any(e['event']=='CONDITIONAL_REARM' for e in node.events)


def test_runtime_loss_and_duplicate_owner_reject(cold):
    mcu,sup,module,node,_=cold
    assert node.initialize(),node.failure
    from geometry_msgs.msg import Twist
    other=node.create_publisher(Twist,'/cmd_vel_real_test',10)
    spin(module,node,.2)
    assert node.failure and node.phase=='FAILED'
    node.destroy_publisher(other)
    node._handle_key('w');spin(module,node,.1)
    assert mcu.commands[-1][3:5]==(0,0)


def test_runtime_transport_loss_never_rearms_or_restores_key(cold):
    mcu,sup,module,node,_=cold
    assert node.initialize(),node.failure
    initialized_events=len(node.events)
    node._handle_key('w');spin(module,node,.1)
    mcu.connected=False;spin(module,node,.5)
    assert node.failure
    mcu.connected=True;spin(module,node,.6)
    assert not any(e['event']=='CONDITIONAL_REARM' for e in node.events[initialized_events:])
    assert node.phase=='FAILED' and node.control.motion=='stop'
    assert mcu.commands[-1][3:5]==(0,0)


@pytest.mark.parametrize('cold',[{'reuse':True}],indirect=True)
def test_reused_driver_handshake_preserves_external_process(cold):
    mcu,sup,module,node,_=cold
    assert 'base_driver' in sup.external and not sup.records
    assert node.initialize(),node.failure
    assert node.confirm_stop()
    assert sup.rollback()==[]
    assert sup.poll('base_driver') is None


@pytest.mark.parametrize('cold',[{'rearm':True}],indirect=True)
def test_stale_rearm_rejected_then_current_generation_zero_confirmed(cold):
    from std_msgs.msg import UInt64
    mcu,sup,module,node,_=cold
    spin(module,node,.3)
    assert node.link.communication_rearm_required
    stale=UInt64();stale.data=node.link.command_generation-1
    node._communication_rearm_publisher.publish(stale);spin(module,node,.2)
    assert node.link.communication_rearm_required
    assert node.initialize(),node.failure
    acknowledgements=[e for e in node.events if e['event']=='CONDITIONAL_REARM']
    assert len(acknowledgements)==1
    assert acknowledgements[0]['identity']==node.identity
    assert all(vx==wz==0 for _,_,_,vx,wz,_ in mcu.commands)
    assert node.confirm_stop()


@pytest.mark.parametrize('cold',[{'keyboard':False,'driver':False}],indirect=True)
@pytest.mark.parametrize('disconnect',[False,True])
def test_full_workflow_pty_old_keys_and_disconnect(cold,root,tmp_path,disconnect):
    import pty,select,subprocess,sys,json
    mcu,sup,module,node,_=cold
    master,slave=pty.openpty();folder=tmp_path/'sessions'
    script='from washbot_debug_tests.manual_wire import workflow_child; import sys; workflow_child(*sys.argv[1:])'
    child=subprocess.Popen([sys.executable,'-B','-c',script,str(root),str(folder),str(mcu.host_port),str(mcu.port)],
        stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
    os.close(slave);output=b''
    def wait_for(predicate,seconds=18):
        nonlocal output
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if master is not None and select.select([master],[],[],.02)[0]:
                try:output+=os.read(master,65536)
                except OSError:pass
            else:time.sleep(.02)
            if predicate():return
            if child.poll() is not None:
                # Exit may occur between the predicate and this second poll.
                # A successful exit must satisfy an exit-wait predicate.
                if predicate():return
                break
        pytest.fail('PTY workflow did not reach condition: '+output.decode(errors='replace'))
    try:
        os.write(master,b'wwww')  # Buffered before MODE/ACK/zero admission.
        wait_for(lambda:'W 前进'.encode() in output)
        time.sleep(.15)
        assert all(vx==wz==0 for _,_,_,vx,wz,_ in mcu.commands)
        os.write(master,b'w')
        wait_for(lambda:any(vx>0 for _,_,_,vx,_,_ in mcu.commands),3)
        if disconnect:
            os.close(master);master=None
        else:
            os.write(master,b' q')
        wait_for(lambda:child.poll() is not None,8)
        if not disconnect:assert child.returncode==0,output.decode(errors='replace')
        manifests=list(folder.glob('*/session.json'))
        assert len(manifests)==1
        report=json.loads(manifests[0].read_text())
        assert report['state']=='CLEANED'
        assert all(p['state'] in ('stopped','exited') for p in report['processes'])
        assert mcu.commands[-1][3:5]==(0,0)
        if not disconnect:assert any(r['name']=='manual_stop' and r['status']=='PASS' for r in report['readiness_results'])
    finally:
        if child.poll() is None:child.send_signal(2);child.wait(timeout=8)
        if master is not None:os.close(master)
