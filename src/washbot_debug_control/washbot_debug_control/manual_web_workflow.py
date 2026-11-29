"""Run one web manual-control session over an existing ROS bridge."""
from contextlib import contextmanager
from collections import deque
import errno
import os
import select
import sys
import termios
import time
import tty

from .manual_web_network import listener_access
from .manual_web_runtime import ManualWebRuntime
from .manual_web_server import ManualWebServer
from .model import ControlError


class ManualWebSessionFailure(RuntimeError):
    """Preserve bounded session evidence when the web control loop fails."""
    def __init__(self, result):
        self.result = result
        super().__init__('网页手控异常结束：' + result['reason'])


def _event(status, now):
    fields = ('phase', 'reason', 'target_heading_rad', 'actual_heading_rad',
              'heading_error_rad', 'actual_vx_mps', 'actual_wz_rad_s',
              'feedback_fresh', 'feedback_age_s', 'stopped_confirmed',
              'goal_accepted', 'request_id', 'action_id', 'revision', 'target',
              'progress', 'unit', 'stop_request_id')
    return {'monotonic_s': now, **{key: status.get(key) for key in fields}}


class TerminalInput:
    def __init__(self, stream):
        self.stream = stream

    def poll(self):
        try:
            ready, _, _ = select.select([self.stream], [], [], 0)
            if not ready:
                return None
            value = self.stream.read(1)
        except (OSError, ValueError):
            return 'closed'
        if value == '':
            return 'closed'
        return 'q' if value.lower() == 'q' else None


@contextmanager
def terminal_input(stream=sys.stdin):
    if not stream.isatty():
        raise ValueError('手动控制需要交互终端')
    descriptor = stream.fileno()
    saved = termios.tcgetattr(descriptor)
    try:
        tty.setcbreak(descriptor)
        yield TerminalInput(stream)
    finally:
        try:
            termios.tcsetattr(descriptor, termios.TCSANOW, saved)
        except (termios.error, OSError) as error:
            if not error.args or error.args[0] not in (errno.EIO, errno.EBADF, errno.ENOTTY):
                raise
            print('终端已断开，无法恢复终端属性。', file=sys.stderr)


def _show_access(server, authority, output, access_factory):
    access = access_factory(server.port, authority.access_token)
    for url in access['urls']:
        output(url)
    if access['ssh_tunnels']:
        output('SSH 转发：将 SUNRISE_SSH_HOST 换成此电脑可用的 Sunrise SSH 别名或地址。')
    for tunnel in access['ssh_tunnels']:
        output(tunnel)
    output(access['forwarded_url'])


def run_unavailable_web_session(config, terminal, reason, *, output=print,
                                server_factory=ManualWebServer, access_factory=listener_access):
    """Show the existing page after failed standalone P6 startup and cleanup.

    There is no ROS bridge or motion publisher in this view. The same HTTP
    handler rejects driving inputs because accepting_input remains false.
    """
    from .manual_web_authority import ManualWebAuthority
    authority = ManualWebAuthority(renewal_ms=config.applied.renewal_interval_ms,
                                   timeout_ms=config.applied.disconnect_timeout_ms)
    status = {'ready': False, 'accepting_input': False, 'stopped_confirmed': False,
              'phase': 'initializing',
              'reason': '底盘未就绪，运动已禁止；停稳未确认。' + reason}
    try:
        with server_factory(authority, '0.0.0.0', config.applied.web_port, lambda: status) as server:
            _show_access(server, authority, output, access_factory)
            output('底盘控制未建立。可在网页查看原因，或按 Q 退出状态页。')
            while authority.poll(time.monotonic).status == 'open':
                key = terminal.poll()
                if key == 'q':
                    authority.terminal_quit()
                elif key == 'closed':
                    authority.abort('terminal_closed')
                time.sleep(.02)
    finally:
        config.close(normal_exit=False, stop_confirmed=False)


def run_web_session(bridge, executor, config, terminal, *, feedback_timeout_s=None,
                    clock=time.monotonic, output=print,
                    server_factory=ManualWebServer, access_factory=listener_access,
                    machine=None, event_sink=None, diagnostics=None, observe_owner=None, health_check=None,
                    mapping_spin=None):
    if machine is None:
        runtime = ManualWebRuntime(bridge, config, feedback_timeout_s=feedback_timeout_s, clock=clock)
    else:
        from .manual_p6_web_runtime import ManualP6WebRuntime
        runtime = ManualP6WebRuntime(bridge, config, machine, clock=clock, diagnostics=diagnostics)
    events, dropped, last_key, last_event_at = deque(maxlen=600), 0, None, None
    last_liveness_key = None
    mapping_failure = None
    def drain_diagnostics():
        nonlocal dropped
        if machine is not None:
            diagnostic_rows, newly_dropped = bridge.drain_events()
            dropped += newly_dropped
            for diagnostic in diagnostic_rows:
                if len(events) == events.maxlen:
                    dropped += 1
                if diagnostic.get('name') == 'washbot_p6/input_rejected':
                    output('P6 驱动拒绝运动输入：' + diagnostic['message'])
                event = {'diagnostic': diagnostic}
                events.append(event)
                if event_sink is not None:
                    event_sink(event)

    stage, component = 'startup', 'manual_web_server'
    try:
        status_provider = runtime.web_status if machine is not None else runtime.session.status
        server_instance = server_factory(runtime.authority, '0.0.0.0', config.applied.web_port,
                                         status_provider)
        attach = getattr(server_instance, 'set_diagnostics', None)
        if diagnostics is not None and attach is not None:
            attach(diagnostics)
        with server_instance as server:
            _show_access(server, runtime.authority, output, access_factory)
            output('在网页操作，或在此终端按 Q 停止并结束手控。')
            stage = 'running'
            while True:
                component = 'ros_executor'
                # The P6 ROS executor already runs in the background. Use its
                # foreground wait to service the separate RTAB observer instead.
                executor.spin_once(timeout_sec=.02 if mapping_spin is None else 0.)
                if mapping_spin is not None:
                    component = 'mapping_health'
                    mapping_spin(.02)
                component = 'manual_web_workflow'
                key = terminal.poll()
                if key == 'q':
                    runtime.terminal_quit()
                elif key == 'closed':
                    runtime.terminal_closed()
                component = 'mapping_health'
                # After Q/disconnect no new driving input is accepted. P6 owns
                # the correlated STOP and CLOSE sequence, whose transition
                # intentionally has no current LINK. Keep spinning mapping
                # observations here and validate its fresh idle state in RTAB
                # after the manual session has released the owner.
                if health_check is not None and runtime.authority.snapshot().status == 'open':
                    try:
                        health_check()
                    except ControlError as error:
                        mapping_failure = error.reason
                        runtime.authority.abort('mapping_unhealthy')
                        raise
                component = 'manual_p6_runtime'
                outcome = runtime.tick()
                if observe_owner is not None:
                    observe_owner('running' if outcome == 'running' else 'stopping')
                status = runtime.session.status()
                event_key = (status['phase'], status['reason'], status['stopped_confirmed'],
                             status.get('request_id'), status.get('stop_request_id'))
                now = clock()
                drain_diagnostics()
                if event_key != last_key or last_event_at is None or now - last_event_at >= 1.0:
                    if len(events) == events.maxlen:
                        dropped += 1
                    event = _event(status, now)
                    events.append(event)
                    if event_sink is not None:
                        event_sink(event)
                    last_key, last_event_at = event_key, now
                if machine is not None and event_sink is not None:
                    reason = runtime.authority.snapshot().reason or status['reason']
                    trace_key = (reason, status['recovery_epoch'])
                    if (reason in ('lease_timeout', 'input_timeout', 'input_timeout_recoverable')
                            and trace_key != last_liveness_key):
                        last_liveness_key = trace_key
                        liveness = getattr(server, 'liveness_diagnostics', None)
                        if callable(liveness):
                            event_sink({'event': 'web_liveness', 'error_code': None,
                                        'reason': reason, 'web_liveness': liveness()})
                if outcome in ('stopped', 'stop_unconfirmed'):
                    stage, component = 'stopping', 'manual_p6_runtime'
                    configuration = runtime.finish_if_ready()
                    component = 'manual_web_server'
                    return {'outcome': outcome, 'reason': runtime.authority.snapshot().reason,
                            'configuration': configuration,
                            'events': list(events), 'earlier_events_dropped': dropped,
                            'release': getattr(runtime, 'release_result', 'legacy')}
    except BaseException as error:
        component_failure = machine is not None and isinstance(error, Exception)
        failure_code = 'mapping_unhealthy' if mapping_failure else 'component_failed'
        try:
            if component_failure:
                runtime.authority.abort(failure_code)
            else:
                runtime.terminal_closed()
        finally:
            if component_failure and diagnostics is not None:
                from .manual_p6_diagnostics import diagnostic_event, exception_evidence
                diagnostics(diagnostic_event(
                    'failure', component, stage, failure_code, mapping_failure or type(error).__name__, pid=os.getpid(),
                    failure_detail={'exceptions': exception_evidence(error)}))
        emergency_stop = 'unavailable'
        try:
            emergency_stop = ('requested_by_authority' if machine is not None else
                              'sent' if bridge.attempt_emergency_stop() else 'unavailable')
            if emergency_stop == 'unavailable':
                output('无法发送紧急 STOP；停车状态未确认。')
        except Exception as stop_error:
            emergency_stop = 'failed:' + type(stop_error).__name__
            output('紧急 STOP 发送失败：' + type(stop_error).__name__)
        deadline = clock() + config.applied.stop_timeout_s * (2 if machine is not None else 1)
        outcome, configuration, cleanup_error_type = 'stop_unconfirmed', 'discarded', ''
        while clock() < deadline:
            try:
                executor.spin_once(timeout_sec=.02)
                candidate = runtime.tick()
                if candidate in ('stopped', 'stop_unconfirmed'):
                    outcome = candidate
                    configuration = runtime.finish_if_ready()
                    break
            except Exception as cleanup_error:
                cleanup_error_type = type(cleanup_error).__name__
                if component_failure and diagnostics is not None:
                    diagnostics(diagnostic_event(
                        'failure', 'manual_p6_runtime', 'stopping', 'component_failed',
                        cleanup_error_type, pid=os.getpid(),
                        failure_detail={'exceptions': exception_evidence(cleanup_error)}))
                break
        if isinstance(error, Exception):
            drain_diagnostics()
            status = runtime.session.status()
            if len(events) == events.maxlen:
                dropped += 1
            events.append(_event(status, clock()))
            snapshot = runtime.authority.snapshot()
            reason = failure_code if component_failure else (
                'stop_unconfirmed' if outcome != 'stopped' else snapshot.reason or 'component_failed')
            if machine is not None:
                runtime.record_outcome(outcome, reason)
            result = {'outcome': outcome, 'reason': reason,
                      'trigger': snapshot.reason, 'configuration': configuration,
                      'failure_component': component, 'failure_stage': stage,
                      'events': list(events), 'earlier_events_dropped': dropped,
                      'emergency_stop': emergency_stop, 'error_type': type(error).__name__,
                      'cleanup_error_type': cleanup_error_type}
            if machine is not None:
                result['release'] = runtime.release_result
            if mapping_failure:
                result['mapping_failure'] = mapping_failure
            raise ManualWebSessionFailure(result) from error
        raise
