"""Bounded, observational diagnostics for P6 menu 2."""
from collections import deque
from datetime import datetime, timezone
import json
import os
import sys
import threading
import time
from traceback import walk_tb

from .storage import redact


class P6ReadinessError(RuntimeError):
    def __init__(self, reason, message):
        self.reason = reason
        super().__init__(message)


def exception_evidence(error):
    """Keep exception chains and frame locations without logging arguments or locals."""
    chain = []
    while error is not None and all(saved is not error for saved, _ in chain) and len(chain) < 8:
        record = {'type': type(error).__name__,
                  'traceback': [{'file': os.path.basename(frame.f_code.co_filename),
                                 'line': line, 'function': frame.f_code.co_name}
                                for frame, line in walk_tb(error.__traceback__)]}
        if isinstance(error, OSError) and isinstance(error.errno, int):
            record['errno'] = error.errno
        chain.append((error, record))
        error = error.__cause__ or (None if error.__suppress_context__ else error.__context__)
    return [record for _, record in chain]


def diagnostic_event(event, component, stage, code, reason, **fields):
    return {
        'event': event, 'timestamp': datetime.now(timezone.utc).isoformat(),
        'monotonic_ns': time.monotonic_ns(), 'component': component,
        'component_id': None, 'pid': None, 'failure_stage': stage,
        'error_code': code, 'original_reason': reason, 'failure_detail': None,
        'boot_id': None, 'p6_session_id': None, 'request_id': None,
        'feedback_age_ms': None, 'input_age_ms': None, 'link_healthy': None,
        'stop_pending': None, 'stop_confirmed': None, **fields,
    }


class P6Log:
    """One disk writer. Keep capacity reserved for faults and transport evidence."""
    def __init__(self, path, session_id):
        self._path, self.session_id = path, session_id
        self._condition = threading.Condition()
        self._rows = deque()
        self._closed = False
        self._dropped = 0
        self._serialization_errors = 0
        self._error = None
        self._observed_exit = False
        self._thread = threading.Thread(target=self._write, name='washbot-p6-log', daemon=True)
        self._thread.start()

    def __call__(self, row):
        important = 'event' in row or row.get('diagnostic', {}).get('name') in (
            'washbot_p6/stop_transport', 'washbot_p6/input_rejected')
        with self._condition:
            if self._closed or self._error:
                return
            if len(self._rows) >= (1024 if important else 768):
                self._dropped += 1
                return
            self._rows.append(row)
            self._condition.notify()

    def failure(self, component, stage, error, *, detail=None):
        code = error.reason if isinstance(error, P6ReadinessError) else 'component_failed'
        reason = error.reason if isinstance(error, P6ReadinessError) else type(error).__name__
        self(diagnostic_event(
            'failure', component, stage, code, reason,
            pid=os.getpid(), failure_detail={'exceptions': exception_evidence(error), **(detail or {})}))

    def observe_owner(self, supervisor, stage):
        if self._observed_exit:
            return
        code = supervisor.poll('base_driver')
        if code is None:
            return
        detected = time.monotonic_ns()
        self._observed_exit = True
        pid = next((row.get('pid') or row.get('identity', {}).get('pid') for row in supervisor.manifest()
                    if row['component'] == 'base_driver'), None)
        self(diagnostic_event(
            'failure', 'base_driver', stage, 'component_failed',
            'unexpected_process_exit' if isinstance(code, int) else code, pid=pid,
            supervisor_detected_monotonic_ns=detected, raw_returncode=code,
            exit_code=code if isinstance(code, int) and code >= 0 else None,
            signal=-code if isinstance(code, int) and code < 0 else None))

    def _write(self):
        try:
            with self._path.open('a', encoding='utf-8') as stream:
                while True:
                    with self._condition:
                        self._condition.wait_for(lambda: self._rows or self._closed)
                        rows, self._rows = self._rows, deque()
                        done = self._closed
                    for row in rows:
                        row = redact({**row, 'session_id': self.session_id})
                        try:
                            line = json.dumps(row, ensure_ascii=False, allow_nan=False)
                        except (ValueError, TypeError):
                            self._serialization_errors += 1
                            continue
                        stream.write(line + '\n')
                    if done and (self._dropped or self._serialization_errors):
                        row = diagnostic_event('diagnostics_dropped', 'manual_p6_logger', None, None,
                                               'log_rows_unavailable', dropped_rows=self._dropped,
                                               unencodable_rows=self._serialization_errors,
                                               session_id=self.session_id)
                        stream.write(json.dumps(row, ensure_ascii=False) + '\n')
                    stream.flush()
                    if done:
                        return
        except (OSError, ValueError) as error:
            with self._condition:
                self._error = type(error).__name__

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._thread.join(timeout=2)
        if self._error or self._thread.is_alive():
            print('P6 diagnostics writer incomplete: ' + (self._error or 'timeout'), file=sys.stderr)


def stop_transaction(controller, ending_ns, intents, observations, *, release_requested_ns=None):
    """Correlate owner transport observations. Only the controller confirms stopping."""
    expected = controller['expected_identity']
    handle, boot, session = expected or (None, None, None)
    started_ns = controller['stop_started_monotonic_ns'] or ending_ns
    baseline = controller['stop_baseline_request_id']
    request = controller['pending_stop_request_id']
    eligible = {str(intent['input_seq']): intent for intent in intents
                if intent['handle'] == handle and intent['created_monotonic_ns'] >= started_ns}
    evidence = {}
    ignored = None
    owner_receipts = {}
    for row in observations:
        values = row['values']
        event_identity = (values.get('boot_id'), values.get('session_id'))
        sid = (str(boot), str(session))
        kind = values.get('stage')
        if kind == 'intent_received':
            if values.get('handle') == str(handle) and values.get('input_seq') in eligible:
                owner_receipts[values['input_seq']] = values
            continue
        observed = values.get('observed_monotonic_ns', '')
        owner_rx_ms = values.get('host_rx_monotonic_ms', '')
        observed_ns = (int(observed) if observed.isdigit() and int(observed) else
                       int(owner_rx_ms) * 1_000_000 if owner_rx_ms.isdigit() else
                       row['host_observed_ns'])
        post_start = observed_ns >= started_ns
        if event_identity != sid or not post_start:
            if kind == 'stop_event' and post_start:
                ignored = {'source': 'different_boot_or_session', **values}
            continue
        received_request = values.get('request_id', '')
        if not received_request.isdigit():
            continue
        if kind == 'release_queued' and (
                release_requested_ns is None or observed_ns < release_requested_ns
                or values.get('handle') != str(handle)):
            continue
        received_request = int(received_request)
        by_stage = evidence.setdefault(received_request, {})
        if kind:
            if kind == 'udp_send' and values.get('sendto_ok') == 'true':
                by_stage.setdefault('udp_sent', values)
            if kind in ('response', 'stop_event'):
                by_stage['last_feedback_ns'] = max(observed_ns, by_stage.get('last_feedback_ns', 0))
                prior = by_stage.get(kind)
                if prior and prior.get('session_processed') == 'true' and values.get('session_processed') != 'true':
                    continue
            by_stage[kind] = values
        elif row['name'] == 'washbot_p6/control_result':
            by_stage['control_result'] = values
        elif row['name'] == 'washbot_p6/event':
            if values.get('retired_input') == 'false' and values.get('identity_uncertain') == 'false':
                by_stage['correlated_event'] = values
            else:
                by_stage['retired_event'] = values
    if request is None:
        request = next((key for key, entry in evidence.items() if key != baseline
                        and entry.get('queued', {}).get('input_seq') in eligible
                        and entry['queued'].get('handle') == str(handle)), None)
    if request is None:
        request = next((key for key, entry in evidence.items() if key != baseline
                        and entry.get('intent_bound', {}).get('input_seq') in eligible
                        and entry['intent_bound'].get('handle') == str(handle)), None)
    if request is None:
        request = next((key for key in reversed(evidence)
                        if key != baseline and 'release_queued' in evidence[key]), None)
    current = evidence.get(request, {})
    oldest = current.get('intent_bound') or current.get('queued') or current.get('release_queued')
    sequence = oldest.get('input_seq') if oldest else None
    if sequence not in eligible:
        sequence = (next(iter(eligible)) if len(eligible) == 1
                    and 'release_queued' not in current else None)
    intent = eligible.get(sequence)
    owner_received = owner_receipts.get(sequence)
    last_send = current.get('udp_send')
    sent = current.get('udp_sent') or last_send
    response = current.get('response')
    result = current.get('control_result')
    raw_event = current.get('stop_event')
    terminal = current.get('correlated_event')
    matched_stopped = bool((terminal and terminal.get('event') == '5')
                           or (result and result.get('stop_status') == '3'))
    if terminal or matched_stopped:
        ignored = None
    elif 'retired_event' in current:
        retired = current['retired_event']
        ignored = {'source': retired.get('stop_match_rejection') or 'retired_or_uncertain_event', **retired}
    elif raw_event and not terminal and raw_event.get('session_processed') == 'false':
        ignored = {'source': 'owner_did_not_process_event', **raw_event}
    if not ignored and not terminal and not matched_stopped:
        for key, prior in reversed(evidence.items()):
            if key != request and 'stop_event' in prior:
                ignored = {'source': 'different_request_id', **prior['stop_event']}
                break
    accepted = bool((response and response.get('wire_code') == '0'
                     and response.get('session_processed') == 'true')
                    or (result and result.get('response_received') == 'true'
                        and result.get('response_status') == '2'))
    non_accepted = bool((response and response.get('session_processed') == 'true')
                        or (result and result.get('response_received') == 'true'))
    if not controller['stop_confirmed']:
        if intent and intent.get('publish_failed'):
            reason = 'stop_intent_publish_failed'
        elif result and result.get('stop_status') in ('4', '5', '6'):
            reason = {'4': 'mcu_stop_unconfirmed', '5': 'owner_stop_timeout',
                      '6': 'mcu_rejected_stop'}[result['stop_status']]
        elif terminal and terminal.get('event') == '6':
            reason = 'mcu_stop_unconfirmed'
        elif sent and sent.get('sendto_ok') == 'false' and not accepted and not terminal:
            reason = 'last_udp_send_failed'
        elif ignored and request is not None:
            reason = ignored['source']
        elif controller['failure_source'] == 'stop_confirmation_deadline':
            reason = 'controller_stop_timeout'
        elif matched_stopped:
            reason = 'owner_matched_stopped_but_controller_did_not_confirm'
        elif accepted:
            reason = 'accepted_without_confirmed_stopped'
        elif sent or result:
            reason = 'matching_stop_confirmation_not_observed'
        else:
            reason = 'UNKNOWN'
    else:
        reason = None
    return {
        'boot_id': boot, 'p6_session_id': session, 'request_id': request,
        'stages': {
            'ros_publish': ('FAILED' if intent.get('publish_failed') else 'PUBLISHED')
                           if intent and (intent.get('publish_failed')
                                          or intent.get('published_monotonic_ns')) else 'UNKNOWN',
            'owner_received_intent': 'OBSERVED' if owner_received else 'UNKNOWN',
            'owner_submitted_stop': 'OBSERVED' if oldest or sent or result else 'UNKNOWN',
            'udp_send': ('SENT' if sent.get('sendto_ok') == 'true' else 'FAILED') if sent else 'UNKNOWN',
            'mcu_accepted': ('ACCEPTED' if accepted else
                             'NON_ACCEPTED_RESPONSE' if non_accepted else 'UNKNOWN'),
            'matching_mcu_stopped': 'MATCHED' if matched_stopped else 'UNKNOWN',
            'stopped_rejection': ignored['source'] if ignored else 'UNKNOWN',
        },
        'intent': intent, 'intent_linked_to_request': bool(oldest and oldest.get('input_seq') in eligible),
        'observed_intent_sequences': list(eligible),
        'owner_received_intent': owner_received, 'owner_queued_stop': oldest,
        'udp_send': sent, 'last_udp_attempt': last_send, 'mcu_response': response,
        'owner_control_result': result, 'mcu_stop_event': raw_event,
        'correlated_stop_event': terminal, 'ignored_stop_event': ignored,
        'unconfirmed_reason': reason, 'evidence_window_monotonic_ns': started_ns,
        'last_related_feedback_monotonic_ns': current.get('last_feedback_ns'),
    }
