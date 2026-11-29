"""Original keyboard gates with real typed Protocol5 inputs, isolated DDS only."""
import os,time
import pytest
pytestmark=pytest.mark.skipif(os.environ.get('WASHBOT_V2_ROS_TEST')!='1',reason='Explicit isolated ROS opt-in')


from test_manual_cold_start import cold,spin


@pytest.mark.parametrize('fault',['fault','estop','odom','owner'])
def test_runtime_fault_and_healthy_recovery_never_rearm_or_restore_keys(cold,fault):
    # Real Protocol5 driver and loopback-only simulator; no hardware fault-clear.
    mcu,sup,module,node,_=cold
    assert node.initialize(),node.failure
    initialized_events=len(node.events)
    node._handle_key('w');spin(module,node,.1)
    assert any(vx>0 for _,_,_,vx,_,_ in mcu.commands)
    spin(module,node,.4)
    assert mcu.commands[-1][3:5]==(0,0)
    other=None
    if fault=='owner':
        from geometry_msgs.msg import Twist
        other=node.create_publisher(Twist,'/cmd_vel_real_test',10)
    else:setattr(mcu,fault,1793 if fault=='fault' else fault=='estop')
    try:
        spin(module,node,.35)
        assert node.failure and node.phase=='FAILED'
        stopped=len(mcu.commands)
        if other is not None:node.destroy_publisher(other);other=None
        else:setattr(mcu,fault,0 if fault=='fault' else fault=='odom')
        spin(module,node,.4)
        node._handle_key('w');spin(module,node,.1)
        assert node.phase=='FAILED' and node.control.motion=='stop'
        assert mcu.commands[stopped:]
        assert all(vx==wz==0 for _,_,_,vx,wz,_ in mcu.commands[stopped:])
        assert not any(e['event']=='CONDITIONAL_REARM' for e in node.events[initialized_events:])
        node._handle_key('q');assert node._stop_requested
    finally:
        if other is not None:node.destroy_publisher(other)


def test_auto_permission_bridge_never_rearms_and_revokes_on_owner_loss(root):
    from washbot_debug_tests.stack_preparation import assert_isolation
    assert_isolation()
    from washbot_debug_control.auto import original_module,make_bridge
    from washbot_msgs.msg import BaseLinkState
    module=original_module(root,'follow_debug_motion_bridge')
    module.rclpy.init(args=[]);owner=[True]
    node=make_bridge(module,lambda:owner[0])
    def link(rearm=False):
        message=BaseLinkState();message.header.stamp=node.get_clock().now().to_msg()
        for name in ('communication_ready','transport_connected','base_state_fresh',
                     'ultrasonic_state_fresh','motion_allowed'):
            setattr(message,name,True)
        message.odom_availability=message.imu_availability=message.ultrasonic_availability=1
        message.communication_rearm_required=rearm;node._on_link(message)
    try:
        assert node.mode_pub is None and node.rearm_pub is None
        link(True);node._tick();assert not node._motion_allowed()
        link();node._tick();assert node._motion_allowed()
        owner[0]=False;assert not node._motion_allowed()
        owner[0]=True;node._link_received-=1.;assert not node._motion_allowed()
        assert not node.get_publishers_info_by_topic('/base/communication_rearm_ack')
        assert not node.get_publishers_info_by_topic('/base/mode_command')
    finally:
        node.destroy_node();module.rclpy.shutdown()
