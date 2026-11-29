"""Deterministic menu 2 diagnostics using fake clocks, ROS state and WebSocket output."""
import asyncio
from collections import deque
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace as Data
import unittest
from unittest.mock import patch

from washbot_debug_control.logs import read_recent
from washbot_debug_control.manual_p6_control import ManualP6Control, P6View
from washbot_debug_control.manual_p6_diagnostics import P6Log, P6ReadinessError, stop_transaction
from washbot_debug_control.manual_p6_ros_bridge import P6RosBridge
from washbot_debug_control.manual_p6_web_runtime import ManualP6WebRuntime
from washbot_debug_control.manual_web_server import ManualWebServer
from washbot_debug_control.manual_web_workflow import ManualWebSessionFailure, run_web_session


class Clock:
    now = 1_000_000_000

    def __call__(self):
        return self.now / 1_000_000_000

    def advance(self, ms):
        self.now += ms * 1_000_000


class Config:
    def __init__(self, input_timeout_ms=2000):
        self.applied = Data(renewal_interval_ms=200, input_timeout_ms=input_timeout_ms,
                            disconnect_timeout_ms=20000, stop_timeout_s=2., web_port=0)

    def close(self, **result):
        self.result = result


class Bridge:
    release = 'pending'

    def __init__(self, clock):
        self.clock = clock
        self.current = P6View((11, 22, 33), True, True, 'active', 17, 3, 0, 0, True)
        self.sent = []
        self.checks = []
        self.releases = 0

    def view(self):
        return self.current

    def publish(self, *intent):
        self.sent.append(intent)

    def check(self):
        return ''

    def begin_release(self):
        self.releases += 1

    def release_step(self):
        return self.release

    def feedback_evidence(self, expected):
        return dict(failed_checks=self.checks, link_healthy=not self.checks)

    def stop_evidence(self, controller, ending):
        return stop_transaction(controller, ending, (), ())

    def drain_events(self):
        return [], 0


class Socket:
    def __init__(self):
        self.messages = []

    async def send(self, data):
        self.messages.append(json.loads(data))


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.configure(2000)

    def configure(self, valid_ms):
        self.config = Config(valid_ms)
        self.clock = Clock()
        self.bridge = Bridge(self.clock)
        self.machine = ManualP6Control(self.bridge.publish, timeout_ms=self.config.applied.input_timeout_ms,
                                       stop_timeout_s=self.config.applied.stop_timeout_s,
                                       clock_ns=lambda: self.clock.now)
        self.machine.observe(self.bridge.current)
        self.events = []
        self.runtime = ManualP6WebRuntime(self.bridge, self.config, self.machine, clock=self.clock,
                                         diagnostics=self.events.append)
        self.server = ManualWebServer(self.runtime.authority, 'mock', 0, self.runtime.web_status)
        self.server.set_diagnostics(self.events.append)
        self.token = self.runtime.authority.connect(self.runtime.authority.access_token, self.clock).token

    def input(self, sequence, *keys):
        with patch('washbot_debug_control.manual_web_server.time.monotonic', self.clock):
            asyncio.run(self.server._action(Socket(), 'controller', self.token,
                                           dict(type='input', id=sequence, sequence=sequence,
                                                keyboard=list(keys), mouse=[])))

    def test_p6_input_expiry_reaches_web_and_diagnostics(self):
        for valid_ms in (300, 2000):
            with self.subTest(input_timeout_ms=valid_ms):
                self.configure(valid_ms)
                self.check_expiry(valid_ms)

    def check_expiry(self, valid_ms):
        self.input(1, 'w')
        self.clock.advance(valid_ms - 1)
        self.assertEqual(self.runtime.tick(), 'running')
        self.clock.advance(1)
        self.assertEqual(self.runtime.tick(), 'stopping')
        socket = Socket()
        asyncio.run(self.server._states(socket, 'controller'))
        self.assertEqual(socket.messages[-1]['session_reason'], 'input_timeout')
        self.assertEqual(socket.messages[-1]['status']['reason'], 'input_timeout')
        row = self.events[0]
        self.assertEqual(row['original_reason'], 'input_timeout')
        self.assertEqual(row['input_age_ms'], valid_ms)
        self.assertEqual(self.bridge.sent, [(1, 1, 1_000_000_000, valid_ms), (2, 0, 0, 0)])
        self.clock.advance(2001)
        self.bridge.release = 'unknown'
        self.assertEqual(self.runtime.tick(), 'stop_unconfirmed')
        self.assertEqual(self.events[-1]['error_code'], 'stop_unconfirmed')
        self.assertEqual(self.events[-1]['original_reason'], 'input_timeout')

    def test_watchdog_preserves_latched_input_timeout(self):
        self.input(1, 'w')
        self.clock.advance(self.config.applied.input_timeout_ms)
        self.machine.tick()
        self.server._has_been_ready = True
        with patch.object(self.server._closed, 'wait', side_effect=[False, True]):
            with patch('washbot_debug_control.manual_web_server.time.monotonic', self.clock):
                self.server._watch()
        self.assertEqual(self.runtime.authority.snapshot().reason, 'input_timeout')

    def test_renewal_and_normal_exit_keep_stop_and_validity(self):
        expected = []
        for number in range(1, 5):
            self.input(number, 'w')
            expected.append((number, 1, self.clock.now, self.config.applied.input_timeout_ms))
            self.clock.advance(200)
            self.assertEqual(self.runtime.tick(), 'running')
        self.assertEqual(self.bridge.sent, expected)
        self.assertEqual(self.events, [])
        self.input(5)
        self.assertEqual(self.bridge.sent[-1], (5, 0, self.clock.now, self.config.applied.input_timeout_ms))
        self.runtime.authority.stop(self.token, self.clock)
        self.bridge.current = replace(self.bridge.current, stop_id=18, stop_state=2)
        self.assertEqual(self.runtime.tick(), 'stopping')
        self.bridge.current = replace(self.bridge.current, stop_state=3)
        self.bridge.release = 'released'
        self.assertEqual(self.runtime.tick(), 'stopped')
        self.assertTrue(self.events[-1]['stop_confirmed'])
        self.assertEqual(self.events[-1]['original_reason'], 'operator_requested_exit')
        self.assertFalse(any(row['error_code'] == 'component_failed' for row in self.events))

    def test_feedback_transitions_deduplicate_and_report_recovery(self):
        self.bridge.current = replace(self.bridge.current, healthy=False, feedback_valid=False)
        self.bridge.checks = ['link_unhealthy']
        self.runtime.tick()
        for _ in range(10):
            self.clock.advance(5)
            self.runtime.tick()
        self.bridge.checks = ['feedback_stale']
        self.runtime.tick()
        self.bridge.checks = []
        self.bridge.current = replace(self.bridge.current, healthy=True, feedback_valid=True)
        self.runtime.tick()
        self.assertEqual([(row['event'], row['original_reason']) for row in self.events],
                         [('feedback_failure', 'link_unhealthy'),
                          ('failure', 'feedback_unavailable'),
                          ('feedback_failure', 'feedback_stale'),
                          ('feedback_recovered', 'feedback_stale')])
        self.assertEqual(self.runtime.authority.snapshot().reason, 'feedback_unavailable')

    def test_component_exception_preserves_traceback_and_category(self):
        def broken_status():
            raise OSError(5, 'do not log raw exception arguments')
        self.server.status_provider = broken_status
        self.assertIsNone(self.server._status())
        row = self.events[0]
        self.assertEqual(row['error_code'], 'component_failed')
        self.assertEqual(row['component'], 'manual_web_server')
        self.assertEqual(row['component_id'], 'status_snapshot')
        self.assertEqual(row['original_reason'], 'OSError')
        error = row['failure_detail']['exceptions'][0]
        self.assertEqual(error['errno'], 5)
        self.assertEqual(error['traceback'][-1]['function'], 'broken_status')
        self.assertNotIn('raw exception arguments', json.dumps(row))

    def test_executor_failure_preserves_cause_and_stop_outcome(self):
        def spin_once(timeout_sec):
            self.clock.advance(20)
            if self.clock.now == 1_020_000_000:
                return
            try:
                raise OSError(9, 'executor error')
            except OSError as error:
                raise RuntimeError('executor stopped') from error

        class Server:
            port = 0

            def __init__(self, *_args):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *_args):
                pass

        with self.assertRaises(ManualWebSessionFailure) as captured:
            run_web_session(self.bridge, Data(spin_once=spin_once), Config(), Data(poll=lambda: None),
                            feedback_timeout_s=.5, clock=self.clock, output=lambda _line: None,
                            server_factory=Server, machine=self.machine, diagnostics=self.events.append,
                            access_factory=lambda *_args: dict(urls=[], ssh_tunnels=[], forwarded_url=''))
        self.assertEqual(captured.exception.result['reason'], 'component_failed')
        self.assertEqual(captured.exception.result['outcome'], 'stop_unconfirmed')
        first = self.events[0]
        self.assertEqual(first['component'], 'ros_executor')
        self.assertEqual([item['type'] for item in first['failure_detail']['exceptions']], ['RuntimeError', 'OSError'])


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        bridge = P6RosBridge.__new__(P6RosBridge)
        bridge._feedback_age_ns = 500_000_000
        bridge.handle = 11
        bridge._lock = threading.RLock()
        bridge._last_healthy_link = None
        bridge._link_evidence = None
        bridge._imu_metadata = dict(boot_id='22', reference_epoch='9', flags='76', host_rx_monotonic_ns='980000000')
        bridge._session_at = bridge._motion_at = self.now
        bridge._odom = bridge._imu = None
        bridge._odom_at = bridge._imu_at = 0
        bridge._session = Data(handle=11, boot_id=22, session_id=33, api_version=1, health_flags=7,
                               host_rx_monotonic_ns=self.now, reason='active', ACTIVE=2, state=2)
        bridge._motion = Data(handle=11, boot_id=22, session_id=33, api_version=1, phase=1, stop_request_id=0,
                              stop_state=1, request_id=0, direction=0, action_id=0, revision=0, target=0,
                              progress_valid=False, progress=0, reason='active', unit=0)
        self.bridge = bridge

    def sample(self):
        with patch('washbot_debug_control.manual_p6_ros_bridge.time.monotonic_ns', return_value=self.now):
            view = self.bridge.view()
        return view, self.bridge.feedback_evidence((11, 22, 33))

    def test_link_flags_and_reference_epoch(self):
        self.bridge._session.health_flags = 1
        view, evidence = self.sample()
        self.assertFalse(view.healthy)
        self.assertEqual(evidence['failed_checks'], ['link_unhealthy'])
        self.assertFalse(evidence['link_healthy'])
        self.assertEqual(evidence['health_flags'], 1)
        self.assertEqual(evidence['imu_reference_epoch'], 9)
        self.assertEqual(evidence['imu_valid_flags'], 76)

    def test_exact_feedback_age_and_motion_snapshot_timeout(self):
        self.bridge._session.host_rx_monotonic_ns -= 500_000_000
        self.bridge._motion_at -= 501_000_000
        view, evidence = self.sample()
        self.assertFalse(view.feedback_valid)
        self.assertEqual(evidence['failed_checks'], ['feedback_stale', 'motion_snapshot_stale'])
        self.assertEqual(evidence['feedback_age_ms'], 500)
        self.assertEqual(evidence['motion_snapshot_age_ms'], 501)
        self.assertEqual(evidence['feedback_threshold_ms'], 500)

    def test_missing_link_keeps_last_healthy_age_for_same_identity(self):
        with patch('washbot_debug_control.manual_p6_ros_bridge.time.monotonic_ns', return_value=self.now):
            self.bridge._on_session(self.bridge._session)
        self.now += 510_000_000
        self.bridge._session.host_rx_monotonic_ns = 0
        self.bridge._motion_at = self.now
        view, evidence = self.sample()
        self.assertFalse(view.feedback_valid)
        self.assertEqual(evidence['failed_checks'], ['link_reference_invalid', 'last_healthy_link_stale'])
        self.assertEqual(evidence['feedback_age_ms'], 510)
        self.assertEqual(evidence['last_healthy_link_age_ms'], 510)

    def test_owner_link_withheld_keeps_raw_link_and_rx_age(self):
        self.bridge._session.host_rx_monotonic_ns = 0
        self.bridge._link_evidence = (dict(boot_id='22', session_id='33',
                                           last_link_state='2', last_link_flags='7',
                                           last_link_rx_monotonic_ns='490000000',
                                           link_withheld_reason='link_stale'), self.now)
        view, evidence = self.sample()
        self.assertFalse(view.feedback_valid)
        self.assertEqual(evidence['failed_checks'], ['link_reference_invalid', 'link_stale'])
        self.assertEqual(evidence['mcu_link_observation']['last_link_state'], '2')
        self.assertEqual(evidence['mcu_link_age_ms'], 510)
        self.assertEqual(evidence['motion_received_monotonic_ns'], self.now)

    def test_boot_and_session_mismatch_use_actual_identities(self):
        self.bridge._session.boot_id = 37
        self.bridge._motion.boot_id = 37
        self.bridge._motion.session_id = 34
        view, evidence = self.sample()
        self.assertFalse(view.feedback_valid)
        self.assertEqual(evidence['failed_checks'], ['boot_changed', 'session_mismatch'])
        self.assertEqual(evidence['session_snapshot']['boot_id'], 37)
        self.assertEqual(evidence['motion_snapshot']['p6_session_id'], 34)
        self.assertIsNone(evidence['imu_reference_epoch'])


class StopTests(unittest.TestCase):
    def setUp(self):
        self.controller = dict(expected_identity=(11, 22, 33), pending_stop_request_id=19,
                               stop_baseline_request_id=18, stop_started_monotonic_ns=100,
                               stop_confirmed=False, failure_source=None)
        self.intent = dict(input_seq=8, handle=11, created_monotonic_ns=100, published_monotonic_ns=101)
        self.observations = [
            self.event('intent_received', handle='11', input_seq='8'),
            self.event('queued'), self.event('udp_send', sendto_ok='true', frame_seq='72'),
        ]

    def event(self, stage, **fields):
        values = dict(stage=stage, boot_id='22', session_id='33', request_id='19', observed_monotonic_ns='120')
        return dict(name='washbot_p6/stop_transport', host_observed_ns=130, values={**values, **fields})

    def stop(self):
        return stop_transaction(self.controller, 100, (self.intent,), self.observations)

    def test_no_stop_response_reports_separate_stages(self):
        stop = self.stop()
        self.assertEqual(stop['intent']['published_monotonic_ns'], 101)
        self.assertEqual(stop['owner_received_intent']['input_seq'], '8')
        self.assertEqual(stop['owner_queued_stop']['request_id'], '19')
        self.assertEqual(stop['udp_send']['sendto_ok'], 'true')
        self.assertIsNone(stop['mcu_response'])
        self.assertIsNone(stop['correlated_stop_event'])
        self.assertEqual(stop['stages']['udp_send'], 'SENT')
        self.assertEqual(stop['stages']['mcu_accepted'], 'UNKNOWN')
        self.assertEqual(stop['stages']['matching_mcu_stopped'], 'UNKNOWN')
        self.assertEqual(stop['unconfirmed_reason'], 'matching_stop_confirmation_not_observed')
        self.observations.clear()
        self.assertEqual(self.stop()['unconfirmed_reason'], 'UNKNOWN')

    def test_failed_resend_does_not_erase_observed_udp_send(self):
        self.observations.append(self.event('udp_send', sendto_ok='false', frame_seq='72', errno='11'))
        stop = self.stop()
        self.assertEqual(stop['stages']['udp_send'], 'SENT')
        self.assertEqual(stop['last_udp_attempt']['errno'], '11')

    def test_duplicate_intent_cannot_displace_already_linked_stop(self):
        self.controller['pending_stop_request_id'] = None
        later = dict(self.intent, input_seq=9, created_monotonic_ns=112)
        self.observations[1] = self.event('queued', handle='11', input_seq='8')
        stop = stop_transaction(self.controller, 100, (self.intent, later), self.observations)
        self.assertEqual(stop['request_id'], 19)
        self.assertTrue(stop['intent_linked_to_request'])
        self.assertEqual(stop['intent']['input_seq'], 8)

    def test_accepted_only_is_not_stopped(self):
        self.observations += [self.event('response', wire_code='0', session_processed='true'),
                              self.event('response', wire_code='0', session_processed='false',
                                         observed_monotonic_ns='170')]
        stop = self.stop()
        self.assertEqual(stop['unconfirmed_reason'], 'accepted_without_confirmed_stopped')
        self.assertEqual(stop['last_related_feedback_monotonic_ns'], 170)
        self.assertIsNone(stop['correlated_stop_event'])

    def test_old_stopped_cannot_confirm_current_stop(self):
        self.observations.append(self.event('stop_event', request_id='18', wire_code='5', session_processed='true'))
        stop = self.stop()
        self.assertIsNone(stop['correlated_stop_event'])
        self.assertEqual(stop['ignored_stop_event']['source'], 'different_request_id')
        self.observations.append(self.event('stop_event', boot_id='21', wire_code='5', session_processed='false'))
        self.assertEqual(self.stop()['ignored_stop_event']['source'], 'different_boot_or_session')

    def test_stale_stopped_preserves_owner_rejection(self):
        self.observations += [self.event('stop_event', wire_code='5', session_processed='true'),
                              dict(name='washbot_p6/event', host_observed_ns=132,
                                   values=dict(boot_id='22', session_id='33', request_id='19',
                                               event='5', retired_input='true', identity_uncertain='false',
                                               stop_match_rejection='mcu_stamp_before_stop_reference'))]
        stop = self.stop()
        self.assertEqual(stop['stages']['stopped_rejection'], 'mcu_stamp_before_stop_reference')
        self.assertEqual(stop['stages']['matching_mcu_stopped'], 'UNKNOWN')
        self.assertEqual(stop['unconfirmed_reason'], 'mcu_stamp_before_stop_reference')

    def test_unrelated_queued_stop_does_not_supply_request_id(self):
        self.controller['pending_stop_request_id'] = None
        self.observations[1] = self.event('queued', handle='11', input_seq='9')
        self.assertIsNone(self.stop()['request_id'])
        self.observations[1] = self.event('queued', handle='11', input_seq='8')
        self.assertEqual(self.stop()['request_id'], 19)

    def test_release_can_allocate_a_distinct_stop_after_input_timeout(self):
        self.controller['pending_stop_request_id'] = None
        self.observations.append(self.event('release_queued', handle='11', request_id='21'))
        stop = stop_transaction(self.controller, 100, (), self.observations, release_requested_ns=110)
        self.assertEqual(stop['request_id'], 21)
        self.assertEqual(stop['stages']['owner_submitted_stop'], 'OBSERVED')
        self.assertEqual(stop['stages']['udp_send'], 'UNKNOWN')

    def test_matched_stopped_is_reported_separately_from_acceptance(self):
        self.observations.append(self.event('stop_event', wire_code='5', session_processed='true'))
        self.observations.append(dict(name='washbot_p6/event', host_observed_ns=132,
                                      values=dict(boot_id='22', session_id='33', request_id='19', event='5',
                                                  retired_input='false', identity_uncertain='false')))
        self.controller['stop_confirmed'] = True
        stop = self.stop()
        self.assertEqual(stop['correlated_stop_event']['request_id'], '19')
        self.assertEqual(stop['mcu_stop_event']['wire_code'], '5')
        self.assertIsNone(stop['unconfirmed_reason'])


class LogTests(unittest.TestCase):
    def test_read_only_cli_finds_first_error_and_stop_for_latest_failed_session(self):
        script = Path(__file__).resolve().parents[1] / 'scripts' / 'show-p6-failure.py'
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            failed = root / '20261118T123728_modemanual_failed'
            logs = failed / 'logs'
            logs.mkdir(parents=True)
            latest = root / '20261118T123740_modemanual_normal'
            latest.mkdir()
            (latest / 'session.json').write_text('{"state":"CLEANED","result":"COMPLETED"}')
            log = P6Log(logs / 'manual-p6.log', failed.name)
            try:
                raise P6ReadinessError('p6_readiness_timeout', 'waiting for health')
            except P6ReadinessError as error:
                log.failure('p6_web_control', 'waiting_for_readiness', error)
            log({'event': 'stop_result', 'error_code': 'stop_unconfirmed', 'stop_confirmed': False})
            log.close()
            raw = subprocess.check_output([sys.executable, str(script), str(root)], text=True)
            data = json.loads(raw)
            self.assertEqual(data['session_id'], failed.name)
            self.assertEqual(data['first_failure']['original_reason'], 'p6_readiness_timeout')
            self.assertEqual(data['first_failure']['error_code'], 'p6_readiness_timeout')
            self.assertEqual(data['stop_results'][0]['error_code'], 'stop_unconfirmed')

    def test_supervisor_observation_reaches_menu5_without_false_exit(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            directory = root / 'debug_sessions'
            session_id = 'test_modemanual_abc'
            session = directory / session_id
            logs = session / 'logs'
            logs.mkdir(parents=True)
            (session / 'session.json').write_text('{"state":"CLEANED","result":"SAFETY_NOT_READY"}')
            log = P6Log(logs / 'manual-p6.log', session_id)
            code = None
            supervisor = Data(poll=lambda _name: code, manifest=lambda: [
                dict(component='base_driver', identity=dict(pid=72))])
            log.observe_owner(supervisor, 'running')
            log({'event': 'stop_result', 'error_code': None, 'stop_confirmed': True})
            code = -11
            log.observe_owner(supervisor, 'running')
            log.observe_owner(supervisor, 'stopping')
            log.close()
            rows = read_recent(root, Data(directory=directory), 'task', errors=True)
            records = next(row['lines'] for row in rows if row['path'].endswith('manual-p6.log'))
            self.assertEqual(len(records), 1)
            failure = json.loads(records[0])
            self.assertEqual(failure['session_id'], session_id)
            self.assertEqual(failure['pid'], 72)
            self.assertEqual(failure['signal'], 11)
            self.assertEqual(failure['raw_returncode'], -11)
            self.assertIsInstance(failure['supervisor_detected_monotonic_ns'], int)


if __name__ == '__main__':
    unittest.main()
