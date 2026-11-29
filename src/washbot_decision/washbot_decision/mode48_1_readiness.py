"""Positive lifecycle/action proof, without starting or commanding any robot."""
import json
import time
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import Spin, DriveOnHeading, FollowPath
from washbot_mode48_interfaces.action import FollowVehicleSide
from lifecycle_msgs.srv import GetState
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('mode48_1_readiness')
    output_topic = node.declare_parameter('output_topic', '/cmd_vel_real_test').value
    names = ('controller_server', 'behavior_server', 'bt_navigator', 'mode48_1_perception', 'mode48_1_bt_runner')
    clients = {name: node.create_client(GetState, '/'+name+'/get_state') for name in names}
    actions = [ActionClient(node, typ, name) for typ, name in (
        (Spin, '/spin'), (DriveOnHeading, '/drive_on_heading'),
        (FollowPath, '/follow_path'), (FollowVehicleSide, '/follow_vehicle_side'))]
    state, pending = {}, {}
    deadline = time.monotonic()+45
    next_poll = 0.
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() > next_poll:
                next_poll = time.monotonic()+.5
                for name, client in clients.items():
                    if name not in pending and client.service_is_ready():
                        pending[name] = (client.call_async(GetState.Request()), time.monotonic())
            for name, (future, sent_at) in list(pending.items()):
                if future.done():
                    state[name] = (future.result().current_state.id, time.monotonic())
                    del pending[name]
                elif time.monotonic()-sent_at > 2.:
                    # A lost service reply must not occupy this slot forever.
                    clients[name].remove_pending_request(future)
                    del pending[name]
            if (all(name in state and state[name][0] == 3 and time.monotonic()-state[name][1] < 2 for name in names)
                    and all(client.server_is_ready() for client in actions)):
                graph_names = node.get_node_names()
                counts = [graph_names.count(name) for name in names + (
                    'planner_server', 'waypoint_follower', 'lifecycle_manager_navigation')]
                writers = node.get_publishers_info_by_topic(output_topic)
                if any(count > 1 for count in counts) or len(writers) > 1 or any(
                        writer.node_name != 'mode48_safety_gate' for writer in writers):
                    raise RuntimeError('duplicate server or command publisher: START blocked')
                # Graph discovery can lag the already-responsive services. Missing
                # entries are not positive readiness, and are not duplicates.
                if any(count == 0 for count in counts) or not writers:
                    continue
                print('Mode48.1 lifecycle ACTIVE; Spin/Drive/FollowPath/FollowSide ready; single output owner')
                return 0
        print('Mode48.1 readiness timeout; START blocked: '+repr(state))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
