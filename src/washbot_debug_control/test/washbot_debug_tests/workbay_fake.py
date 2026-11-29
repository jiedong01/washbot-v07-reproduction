"""Finite, foreground fake peers using the real ROS interface definitions.

Only the reviewed isolated backend launches these peers. No hardware I/O,
algorithm implementation or motion generation occurs here. The original bridge
is a separate real process. These peers model state transitions and failures.
"""
import argparse
import json
import os
from pathlib import Path
import threading
import time

from .workbay import IsolatedBackend, NS, SCENARIOS, digest, reject


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--component', choices=['base_driver', 'workbay_mapping'], required=True)
    parser.add_argument('--contract', type=Path, required=True)
    args = parser.parse_args(argv)
    IsolatedBackend().validate()
    contract = json.loads(args.contract.read_text())
    if (contract.get('schema') != 'washbot.workbay.execution.v1' or contract.get('backend') != 'isolated_ros_fake'
            or contract.get('namespace') != NS or contract.get('domain_id') != 187
            or contract.get('scenario') not in SCENARIOS):
        reject('Invalid isolated peer execution contract')
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
    from rclpy.callback_groups import ReentrantCallbackGroup
    from std_msgs.msg import String, UInt8, UInt64
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import Twist
    from washbot_msgs.msg import BaseLinkState, SystemState
    rclpy.init(args=[])
    node = Node('fake_protocol5' if args.component == 'base_driver' else 'mode48_safety_gate', namespace=NS)
    from rcl_interfaces.msg import ParameterDescriptor
    node.declare_parameter('execution_sha256', digest(contract), ParameterDescriptor(read_only=True))
    node.declare_parameter('reviewed_launch_arguments', json.dumps(contract['source_argv']), ParameterDescriptor(read_only=True))
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    nodes, actions = [node], []
    scenario, mode = contract['scenario'], contract['mode']
    state = {'task': 'IDLE', 'started': None, 'armed': False, 'mode': 0, 'seq': 0,
             'frozen_stamp': None, 'fault': False}
    finish = threading.Event()
    group = ReentrantCallbackGroup()
    started_at = time.monotonic()
    # Hard lifetime bounds protect against a broken test supervisor. No daemon,
    # fork, terminal launcher or external helper is created.
    node.create_timer(45., finish.set)

    def task_state(msg):
        if msg.data == 'FOLLOW' and state['started'] is None:
            state['started'] = time.monotonic()
        state['task'] = msg.data

    if args.component == 'base_driver':
        link_pub = node.create_publisher(BaseLinkState, NS + '/base/link_state', 10)
        system_pub = node.create_publisher(SystemState, NS + '/base/system_state', 10)
        node.create_subscription(String, NS + '/workbay_mapping/state', task_state, 10)
        node.create_subscription(UInt8, NS + '/base/mode_command', lambda msg: state.update(mode=msg.data), 10)

        def rearm(msg):
            if msg.data == 7 and state['mode'] == 1:
                state['armed'] = True
        node.create_subscription(UInt64, NS + '/base/communication_rearm_ack', rearm, 10)

        def publish_base():
            fault = state['started'] is not None and time.monotonic() - state['started'] > .45
            if fault and scenario == 'data_stop':
                return
            link = BaseLinkState()
            stamp = node.get_clock().now().to_msg()
            if fault and scenario == 'stale_header':
                stamp = state['frozen_stamp']
            else:
                state['frozen_stamp'] = stamp
            link.header.stamp = stamp
            link.state = BaseLinkState.LINK_READY
            link.boot_id, link.session_id, link.command_generation = 11, 23, 7
            if fault and scenario == 'generation_mismatch':
                link.command_generation = 8
            link.transport_connected = link.base_state_fresh = link.ultrasonic_state_fresh = True
            link.session_ready = link.communication_ready = True
            link.communication_rearm_required = not state['armed']
            link.motion_inhibited = not state['armed']
            link.motion_inhibit_reasons = 0 if state['armed'] else BaseLinkState.MOTION_INHIBIT_COMMUNICATION_REARM_REQUIRED
            link.motion_allowed = state['armed']
            link.odom_availability = link.imu_availability = link.ultrasonic_availability = BaseLinkState.AVAILABILITY_AVAILABLE
            if scenario == 'readiness_reject' and mode != '48.1':
                link.imu_availability = BaseLinkState.AVAILABILITY_STALE
            link.requested_control_mode = link.observed_control_mode = BaseLinkState.CONTROL_MODE_VELOCITY
            link.mode_request_completed = link.mode_command_echoed = True
            state['seq'] = (state['seq'] + 1) % 65536
            link.last_tx_seq = link.cmd_seq_echo = state['seq']
            system = SystemState()
            system.frame_seq = state['seq']
            system.boot_id, system.session_id_echo = 11, 23
            if fault and scenario == 'session_mismatch':
                system.session_id_echo = 24
            system.mode = state['mode']
            link_pub.publish(link)
            system_pub.publish(system)
        node.create_timer(.04, publish_base)
    else:
        source = contract['source_argv']['workbay_mapping']
        params = dict(arg.split(':=', 1) for arg in source[4:])
        expected = {'48.1': 'mode48_1_nav2', '48.1-legacy': 'mode48_1_geometry', '48.2': 'legacy'}[mode]
        if params.get('follow_controller_profile', 'legacy') != expected:
            reject('Fake controller/source profile mismatch')
        if (params.get('start_nav2') == 'true') != (mode == '48.1') or (params.get('start_semantic') == 'true') != (mode == '48.2'):
            reject('Fake topology/source parameters mismatch')
        state_pub = node.create_publisher(String, NS + '/workbay_mapping/state', 10)
        geometry_pub = node.create_publisher(String, NS + '/workbay_mapping/geometry', 10)
        cmd_pub = node.create_publisher(Twist, NS + '/cmd_vel_real_test', 10)
        canceled_request = threading.Event()

        def start(req, response):
            if scenario == 'service_timeout':
                time.sleep(1.2)
            if scenario == 'service_reject':
                response.success = False
                response.message = 'injected task rejection'
                return response
            # An abort arriving before a delayed START prevents resurrection.
            if canceled_request.is_set():
                response.success = False
                response.message = 'start superseded by abort'
                return response
            state['task'], state['started'] = 'FOLLOW', time.monotonic()
            response.success = True
            response.message = 'fake task accepted: ' + expected
            return response

        def abort(req, response):
            canceled_request.set()
            response.success = scenario != 'abort_reject'
            response.message = 'fake abort response'
            if scenario not in ('cancel_unconfirmed', 'abort_reject'):
                state['task'] = 'ABORTED'
            return response
        node.create_service(Trigger, NS + '/workbay_mapping/start', start, callback_group=group)
        node.create_service(Trigger, NS + '/workbay_mapping/abort', abort, callback_group=group)

        def publish_stack():
            elapsed = time.monotonic() - state['started'] if state['started'] is not None else 0
            if scenario == 'process_exit' and elapsed > .45:
                os._exit(7)  # Explicit test injection, never a production node.
            if scenario == 'complete' and elapsed > 1.2 and state['task'] == 'FOLLOW':
                state['task'] = 'COMPLETED'
            if scenario == 'status_stop' and elapsed > .45 and state['task'] == 'FOLLOW':
                return
            state_pub.publish(String(data=state['task']))
            if mode != '48.2':
                geometry_pub.publish(String(data=json.dumps({
                    'profile': expected, 'state': state['task'], 'phase': state['task'],
                    'status_stamp_ns': node.get_clock().now().nanoseconds,
                    'execution_state': 'RUNNING', 'corner_count': 4 if state['task'] == 'COMPLETED' else 0,
                    'lateral_valid': True, 'heading_valid': True, 'lateral_m': .4,
                    'heading_error_deg': 0.})))
            command = Twist()
            if scenario == 'cancel_nonzero' and state['task'] == 'ABORTED':
                command.linear.x = .01  # Namespaced DDS fault input; no actuator/driver exists.
            cmd_pub.publish(command)
        node.create_timer(.04, publish_stack)
        if mode == '48.1':
            from lifecycle_msgs.srv import GetState
            from rclpy.action import ActionServer, GoalResponse
            from nav2_msgs.action import Spin, DriveOnHeading, FollowPath
            from washbot_mode48_interfaces.action import FollowVehicleSide
            names = ('controller_server', 'behavior_server', 'bt_navigator', 'mode48_1_perception',
                     'mode48_1_bt_runner', 'planner_server', 'waypoint_follower', 'lifecycle_manager_navigation')
            for name in names:
                child = Node(name, namespace=NS)
                nodes.append(child)
                executor.add_node(child)
                if name in names[:5]:
                    def lifecycle(req, response):
                        response.current_state.id = 2 if scenario == 'readiness_reject' else 3
                        response.current_state.label = 'inactive' if scenario == 'readiness_reject' else 'active'
                        return response
                    child.create_service(GetState, NS + '/' + name + '/get_state', lifecycle)
            def forbidden_execution(handle):
                raise RuntimeError('No fake navigation execution adapter; goals are forbidden')
            for name, typ in (('spin', Spin), ('drive_on_heading', DriveOnHeading), ('follow_path', FollowPath), ('follow_vehicle_side', FollowVehicleSide)):
                # Readiness discovers actual typed servers. This orchestration
                # path sends no navigation goals; accidental goals are rejected.
                actions.append(ActionServer(node, typ, NS + '/' + name,
                    execute_callback=forbidden_execution, goal_callback=lambda request: GoalResponse.REJECT))
    print(json.dumps({'component': args.component, 'mode': mode, 'backend': 'isolated_ros_fake',
                      'contract_sha256': contract['contract_sha256'],
                      'source_argv': contract['source_argv'].get(args.component),
                      'pid': os.getpid()}), flush=True)
    try:
        while rclpy.ok() and not finish.is_set():
            executor.spin_once(timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown(timeout_sec=2.)
        for action in actions:
            action.destroy()
        for child in reversed(nodes):
            child.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
