"""Missing RMW source metadata must remain missing with real TF interfaces."""
import os,pytest
pytestmark=pytest.mark.skipif(os.environ.get('WASHBOT_V2_ROS_TEST')!='1',reason='Explicit isolated ROS opt-in')

def test_direct_tf_unknown_gid_does_not_synthesize_unique_owner():
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster
    from washbot_debug_control.readiness.ros import RosAdapter
    from washbot_debug_control.mapping_runtime import source_binding
    assert os.environ['ROS_DOMAIN_ID']=='187' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    context=Context();rclpy.init(context=context);node=Node('tf_fixture',context=context)
    broadcaster=StaticTransformBroadcaster(node)
    msg=TransformStamped();msg.header.frame_id='test_parent';msg.child_frame_id='test_child';msg.transform.rotation.w=1.
    broadcaster.sendTransform(msg)
    try:
        with RosAdapter(read_only=True,service_allowlist=set()) as ros:
            metric=ros.observe({'/tf_static':'tf2_msgs/msg/TFMessage'},1.,transient_topics=('/tf_static',))['/tf_static']
            assert metric['samples']>=1
            proof=source_binding(ros,{'backend':'real_readonly'},None,'/tf_static',metric)
            if not metric['publisher_gids']:assert proof['verified'] is False
            else:assert proof['method']=='MESSAGE_GID'
    finally:node.destroy_node();context.shutdown()
