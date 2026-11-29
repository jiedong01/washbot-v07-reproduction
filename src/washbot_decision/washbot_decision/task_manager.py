"""Product-layer wash task manager: five-lap orchestration, no safety re-eval.

First version consumes /motion_gate/allow_motion directly. When
protocol5_task_coordinator lands, switch admission to
/protocol5/task_admission/* without duplicating gate logic here.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from washbot_msgs.msg import TaskState
from washbot_msgs.srv import GotoWaypoint, SetString

from . import task_state_machine as tsm


class TaskManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('task_manager')
        self.declare_parameter('motion_gate_allow_topic', '/motion_gate/allow_motion')
        self.declare_parameter('motion_gate_reason_topic', '/motion_gate/reason')
        self.declare_parameter('skip_navigate_to_start', True)
        self.declare_parameter('start_waypoint', 'WASH_START')
        self.declare_parameter('default_after_finish', 'HOME')
        self.declare_parameter('require_wheel_stops_before_pre_wash', True)
        self.declare_parameter(
            'wheel_localize_service', '/washbot/semantic/localize_wheels'
        )
        self.declare_parameter('wheel_localize_timeout_sec', 15.0)

        self.cb_group = ReentrantCallbackGroup()
        self.machine = tsm.TaskStateMachine()
        self.machine.set_after_finish(
            str(self.get_parameter('default_after_finish').value)
        )
        self.motion_allowed: Optional[bool] = None
        self.motion_reason = 'motion_gate_unknown'
        self.mapping_state = ''
        self.patrol_state = ''
        self.waiting_mapping = False
        self.waiting_patrol = False
        self.waiting_home = False
        self.waiting_wheel_localize = False
        self._wheel_localize_timer = None

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(
            TaskState, '/task/state', latched
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('motion_gate_allow_topic').value),
            self._on_motion_allow,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('motion_gate_reason_topic').value),
            self._on_motion_reason,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            String,
            '/workbay_mapping/state',
            self._on_mapping_state,
            latched,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            String,
            '/wash_patrol/state',
            self._on_patrol_state,
            latched,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Float32,
            '/wash_patrol/progress',
            self._on_patrol_progress,
            latched,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Float32,
            '/workbay_mapping/progress',
            self._on_mapping_progress,
            latched,
            callback_group=self.cb_group,
        )

        self.create_service(
            Trigger, '/task/start', self._on_start, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, '/task/pause', self._on_pause, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, '/task/resume', self._on_resume, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, '/task/cancel', self._on_cancel, callback_group=self.cb_group
        )
        self.create_service(
            SetString,
            '/task/set_after_finish',
            self._on_set_after_finish,
            callback_group=self.cb_group,
        )
        self.create_service(
            GotoWaypoint,
            '/task/goto_waypoint',
            self._on_goto_waypoint,
            callback_group=self.cb_group,
        )

        self.mapping_start = self.create_client(
            Trigger, '/workbay_mapping/start', callback_group=self.cb_group
        )
        self.mapping_abort = self.create_client(
            Trigger, '/workbay_mapping/abort', callback_group=self.cb_group
        )
        self.patrol_start = self.create_client(
            SetString, '/wash_patrol/start', callback_group=self.cb_group
        )
        self.patrol_abort = self.create_client(
            Trigger, '/wash_patrol/abort', callback_group=self.cb_group
        )
        self.waypoint_goto = self.create_client(
            GotoWaypoint, '/waypoint/goto', callback_group=self.cb_group
        )
        self.wheel_localize = self.create_client(
            Trigger,
            str(self.get_parameter('wheel_localize_service').value),
            callback_group=self.cb_group,
        )

        self.create_timer(0.5, self._publish_state, callback_group=self.cb_group)
        self._publish_state()
        self.get_logger().info(
            'task_manager ready (admission=/motion_gate/allow_motion)'
        )

    def _on_motion_allow(self, message: Bool) -> None:
        self.motion_allowed = bool(message.data)

    def _on_motion_reason(self, message: String) -> None:
        self.motion_reason = str(message.data)

    def _admitted(self) -> bool:
        return self.motion_allowed is True

    def _admission_reason(self) -> str:
        if self.motion_allowed is None:
            return 'motion_gate_unavailable'
        if not self.motion_allowed:
            return self.motion_reason or 'motion_gate_denied'
        return ''

    def _to_msg(self) -> TaskState:
        snap = self.machine.snapshot
        message = TaskState()
        message.state = int(snap.state)
        message.task_type = str(snap.task_type)
        message.progress = float(snap.progress)
        message.lap_index = int(snap.lap_index)
        message.lap_total = int(snap.lap_total)
        message.stage = str(snap.stage)
        message.target_waypoint = str(snap.target_waypoint)
        message.error = str(snap.error)
        return message

    def _publish_state(self) -> None:
        self.state_pub.publish(self._to_msg())

    def _on_start(self, request, response):
        del request
        ok, reason = self.machine.start(
            admitted=self._admitted(),
            reason=self._admission_reason(),
        )
        self._publish_state()
        if not ok:
            response.success = False
            response.message = reason
            return response
        # Preparing succeeded; enter navigation or first lap.
        if bool(self.get_parameter('skip_navigate_to_start').value):
            self._start_laps()
        else:
            waypoint = str(self.get_parameter('start_waypoint').value)
            self.machine.begin_navigating_to_start(waypoint)
            self._publish_state()
            self._dispatch_goto(waypoint, on_home=False)
        response.success = True
        response.message = 'started'
        return response

    def _start_laps(self) -> None:
        state, lap_index, stage, executor = self.machine.begin_laps()
        self._publish_state()
        self._dispatch_executor(state, lap_index, stage, executor)

    def _dispatch_executor(
        self, state: int, lap_index: int, stage: str, executor: str
    ) -> None:
        del lap_index
        if executor == 'mapping':
            self.waiting_mapping = True
            self.waiting_patrol = False
            if not self.mapping_start.wait_for_service(timeout_sec=2.0):
                self.machine.fail('mapping_start_unavailable')
                self._publish_state()
                return
            future = self.mapping_start.call_async(Trigger.Request())
            future.add_done_callback(self._on_mapping_start_done)
            return
        # patrol phases
        self.waiting_patrol = True
        self.waiting_mapping = False
        if not self.patrol_start.wait_for_service(timeout_sec=2.0):
            self.machine.fail('patrol_start_unavailable')
            self._publish_state()
            return
        request = SetString.Request()
        request.data = stage
        future = self.patrol_start.call_async(request)
        future.add_done_callback(
            lambda done, token=state: self._on_patrol_start_done(done, token)
        )

    def _on_mapping_start_done(self, future) -> None:
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.machine.fail('mapping_start_error:%s' % error)
            self.waiting_mapping = False
            self._publish_state()
            return
        if result is None or not result.success:
            message = getattr(result, 'message', 'mapping_start_rejected')
            self.machine.fail(str(message))
            self.waiting_mapping = False
            self._publish_state()

    def _on_patrol_start_done(self, future, state: int) -> None:
        del state
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.machine.fail('patrol_start_error:%s' % error)
            self.waiting_patrol = False
            self._publish_state()
            return
        if result is None or not result.success:
            message = getattr(result, 'message', 'patrol_start_rejected')
            self.machine.fail(str(message))
            self.waiting_patrol = False
            self._publish_state()
            return
        # plan_only patrol may complete synchronously before subscription update
        if self.patrol_state == 'COMPLETED' and self.waiting_patrol:
            self._handle_patrol_completed()

    def _on_mapping_state(self, message: String) -> None:
        self.mapping_state = str(message.data)
        if not self.waiting_mapping:
            return
        if self.machine.snapshot.state != tsm.MAPPING:
            return
        if self.mapping_state == 'COMPLETED':
            self.waiting_mapping = False
            self.machine.set_lap_progress(1.0)
            self._after_mapping_completed()
        elif self.mapping_state == 'ABORTED':
            self.waiting_mapping = False
            self.machine.fail('mapping_aborted')
            self._publish_state()

    def _after_mapping_completed(self) -> None:
        require = bool(
            self.get_parameter('require_wheel_stops_before_pre_wash').value
        )
        if not require:
            self._advance_or_home()
            return
        timeout = float(self.get_parameter('wheel_localize_timeout_sec').value)
        if not self.wheel_localize.wait_for_service(timeout_sec=min(2.0, timeout)):
            self.machine.fail('wheel_localize_unavailable')
            self._publish_state()
            return
        self.waiting_wheel_localize = True
        future = self.wheel_localize.call_async(Trigger.Request())
        future.add_done_callback(self._on_wheel_localize_done)
        if self._wheel_localize_timer is not None:
            self._wheel_localize_timer.cancel()
        self._wheel_localize_timer = self.create_timer(
            timeout,
            self._on_wheel_localize_timeout,
            callback_group=self.cb_group,
        )

    def _cancel_wheel_localize_timer(self) -> None:
        if self._wheel_localize_timer is not None:
            self._wheel_localize_timer.cancel()
            self.destroy_timer(self._wheel_localize_timer)
            self._wheel_localize_timer = None

    def _on_wheel_localize_timeout(self) -> None:
        self._cancel_wheel_localize_timer()
        if not self.waiting_wheel_localize:
            return
        self.waiting_wheel_localize = False
        self.machine.fail('wheel_localize_timeout')
        self._publish_state()

    def _on_wheel_localize_done(self, future) -> None:
        self._cancel_wheel_localize_timer()
        if not self.waiting_wheel_localize:
            return
        self.waiting_wheel_localize = False
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.machine.fail('wheel_localize_error:%s' % error)
            self._publish_state()
            return
        if result is None or not result.success:
            message = getattr(result, 'message', 'wheel_localize_rejected')
            self.machine.fail('wheel_localize_failed:%s' % message)
            self._publish_state()
            return
        self.get_logger().info('wheel localize ok: %s' % result.message)
        self._advance_or_home()

    def _on_mapping_progress(self, message: Float32) -> None:
        if self.machine.snapshot.state == tsm.MAPPING:
            self.machine.set_lap_progress(float(message.data))
            self._publish_state()

    def _on_patrol_state(self, message: String) -> None:
        self.patrol_state = str(message.data)
        if not self.waiting_patrol:
            return
        if self.machine.snapshot.state not in (
            tsm.PRE_WASH,
            tsm.RINSE_1,
            tsm.MAIN_WASH,
            tsm.RINSE_2,
        ):
            return
        if self.patrol_state == 'COMPLETED':
            self._handle_patrol_completed()
        elif self.patrol_state == 'FAILED':
            self.waiting_patrol = False
            self.machine.fail('patrol_failed')
            self._publish_state()

    def _handle_patrol_completed(self) -> None:
        self.waiting_patrol = False
        self.machine.set_lap_progress(1.0)
        self._advance_or_home()

    def _on_patrol_progress(self, message: Float32) -> None:
        if self.machine.snapshot.state in (
            tsm.PRE_WASH,
            tsm.RINSE_1,
            tsm.MAIN_WASH,
            tsm.RINSE_2,
        ):
            self.machine.set_lap_progress(float(message.data))
            self._publish_state()

    def _advance_or_home(self) -> None:
        nxt = self.machine.advance_after_lap()
        if nxt is None:
            action = self.machine.snapshot.after_finish or 'HOME'
            if action.upper() in ('NONE', 'STAY', ''):
                self.machine.complete()
                self._publish_state()
                return
            self.machine.begin_navigating_home()
            self._publish_state()
            self._dispatch_goto(action, on_home=True)
            return
        state, lap_index, stage, executor = nxt
        self._publish_state()
        self._dispatch_executor(state, lap_index, stage, executor)

    def _dispatch_goto(self, name: str, on_home: bool) -> None:
        self.waiting_home = on_home
        if not self.waypoint_goto.wait_for_service(timeout_sec=2.0):
            if on_home:
                self.machine.fail('waypoint_goto_unavailable')
                self._publish_state()
            else:
                # Skip start waypoint and continue laps when service missing.
                self.get_logger().warn(
                    'waypoint_goto unavailable; continuing to laps'
                )
                self._start_laps()
            return
        request = GotoWaypoint.Request()
        request.name = name
        future = self.waypoint_goto.call_async(request)
        future.add_done_callback(
            lambda done, home=on_home: self._on_goto_done(done, home)
        )

    def _on_goto_done(self, future, on_home: bool) -> None:
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.machine.fail('goto_error:%s' % error)
            self.waiting_home = False
            self._publish_state()
            return
        if result is None or not result.success:
            message = getattr(result, 'message', 'goto_rejected')
            if on_home:
                self.machine.fail(str(message))
                self.waiting_home = False
                self._publish_state()
                return
            self.get_logger().warn(
                'start waypoint failed (%s); continuing laps' % message
            )
            self._start_laps()
            return
        if on_home:
            # First version treats successful dispatch + idle settle as done
            # once Nav2 is not easily observed here; prefer COMPLETED after
            # accepted home dispatch when motion chain is locked.
            self.waiting_home = False
            self.machine.complete()
            self._publish_state()
            return
        self._start_laps()

    def _on_pause(self, request, response):
        del request
        ok, reason = self.machine.pause()
        if ok:
            if self.waiting_patrol:
                self._try_trigger(self.patrol_abort)
            if self.waiting_mapping:
                self._try_trigger(self.mapping_abort)
        self._publish_state()
        response.success = ok
        response.message = reason
        return response

    def _on_resume(self, request, response):
        del request
        if not self._admitted():
            response.success = False
            response.message = self._admission_reason()
            return response
        ok, reason, restored = self.machine.resume()
        self._publish_state()
        if not ok:
            response.success = False
            response.message = reason
            return response
        if restored in tsm.ACTIVE_LAP_STATES:
            current = self.machine.current_lap()
            if current is not None:
                state, lap_index, stage, executor = current
                self._dispatch_executor(state, lap_index, stage, executor)
        elif restored == tsm.NAVIGATING_HOME:
            self._dispatch_goto(
                self.machine.snapshot.target_waypoint or 'HOME',
                on_home=True,
            )
        response.success = True
        response.message = reason
        return response

    def _on_cancel(self, request, response):
        del request
        self._try_trigger(self.patrol_abort)
        self._try_trigger(self.mapping_abort)
        self._cancel_wheel_localize_timer()
        self.waiting_mapping = False
        self.waiting_patrol = False
        self.waiting_home = False
        self.waiting_wheel_localize = False
        self.machine.cancel()
        self._publish_state()
        response.success = True
        response.message = 'cancelled'
        return response

    def _try_trigger(self, client) -> None:
        if client.service_is_ready():
            client.call_async(Trigger.Request())

    def _on_set_after_finish(self, request, response):
        self.machine.set_after_finish(request.data)
        response.success = True
        response.message = self.machine.snapshot.after_finish
        self._publish_state()
        return response

    def _on_goto_waypoint(self, request, response):
        if self.machine.snapshot.state not in (
            tsm.IDLE,
            tsm.COMPLETED,
            tsm.FAILED,
        ):
            response.success = False
            response.message = 'task_busy'
            return response
        if not self.waypoint_goto.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = 'waypoint_goto_unavailable'
            return response
        future = self.waypoint_goto.call_async(request)

        def _done(done_future) -> None:
            try:
                result = done_future.result()
                self.get_logger().info(
                    'goto_waypoint finished success=%s message=%s'
                    % (
                        getattr(result, 'success', False),
                        getattr(result, 'message', ''),
                    )
                )
            except Exception as error:  # noqa: BLE001
                self.get_logger().error('goto_waypoint error: %s' % error)

        future.add_done_callback(_done)
        response.success = True
        response.message = 'dispatched'
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = TaskManagerNode()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
