"""Single-port HTTP assets and WebSocket control for one manual session.

WebSocket ping/pong provides transport liveness even when browser timers are
throttled in a background tab. Held inputs have their own deadline. The ROS
session owns actual motion, stop evidence and final shutdown.
The status provider must read a bounded, in-memory snapshot; ready describes
session health, not whether an individual key currently requests motion.
"""
import asyncio
from collections import deque
import json
import os
from pathlib import Path
import threading
import time
from urllib.parse import urlsplit

import websockets.exceptions
from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response


_ASSETS = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/styles.css': ('styles.css', 'text/css; charset=utf-8'),
    '/controller.js': ('controller.js', 'text/javascript; charset=utf-8'),
    '/favicon.svg': ('favicon.svg', 'image/svg+xml'),
}
_MAX_PENDING_PINGS = 8
_INPUT_TRIGGERS = frozenset(('claim', 'keydown', 'keyup', 'pointerdown', 'pointerup', 'renew', 'recovery_release'))
_MAX_BROWSER_INT = (1 << 53) - 1
_STATUS_FIELDS = {
    'ready', 'stopped_confirmed', 'phase', 'reason', 'actual_heading_rad',
    'target_heading_rad', 'heading_error_rad', 'actual_vx_mps',
    'actual_wz_rad_s', 'simulated', 'goal_accepted', 'request_id', 'action_id',
    'revision', 'target', 'progress', 'unit', 'stop_request_id', 'accepting_input',
    'recovery_stage', 'recovery_epoch', 'new_press_required',
}


class ManualWebServer:
    def __init__(self, authority, host, port, status_provider):
        self.authority = authority
        self._host, self._requested_port = host, port
        self.status_provider = status_provider
        self._closed = threading.Event()
        self._started = threading.Event()
        self._thread = self._watchdog = None
        self._loop = self._stop_async = None
        self._port = None
        self._startup_error = None
        self._has_been_ready = False
        self._liveness_lock = threading.Lock()
        self._liveness_events = deque(maxlen=96)
        self._diagnostics = None

    def set_diagnostics(self, sink):
        self._diagnostics = sink

    def _component_failed(self, error, source, stage='running'):
        detected = time.monotonic_ns()
        try:
            self.authority.abort('component_failed')
        finally:
            if self._diagnostics is not None:
                from .manual_p6_diagnostics import diagnostic_event, exception_evidence
                self._diagnostics(diagnostic_event(
                    'failure', 'manual_web_server', stage, 'component_failed', type(error).__name__,
                    component_id=source, pid=os.getpid(), monotonic_ns=detected,
                    failure_detail={'exceptions': exception_evidence(error)}))

    def _record_liveness(self, event, **fields):
        entry = {'event': event, 'monotonic_ns': time.monotonic_ns(), **fields}
        with self._liveness_lock:
            self._liveness_events.append(entry)

    def liveness_diagnostics(self):
        """A bounded trace without addresses, tokens, or keyboard contents."""
        with self._liveness_lock:
            events = list(self._liveness_events)
        authority = self.authority.liveness_diagnostics()
        received = [row for row in events if row['event'] == 'input_received']
        browser = [row['client_ms'] for row in received if row['client_ms'] is not None]
        host = [row['monotonic_ns'] for row in received]
        accepted = [row['authority_accepted_ns'] for row in events
                    if row['event'] == 'input_result' and row.get('authority_accepted_ns') is not None]
        def largest_gap(times, scale):
            return max(((right - left) / scale for left, right in zip(times, times[1:])), default=None)
        return {
            'authority': authority, 'events': events,
            'input_timing': {
                'last_browser_send_ms_observed': browser[-1] if browser else None,
                'last_server_receive_ns': host[-1] if host else None,
                'last_accepted_input_ns': authority['last_input_ns'],
                'renewal_ms': self.authority.renewal_ms,
                'max_browser_gap_ms_observed': largest_gap(browser, 1),
                'max_receive_gap_ms': largest_gap(host, 1_000_000),
                'max_accepted_gap_ms': largest_gap(accepted, 1_000_000),
                'motion_retransmits': 0,
            },
        }

    @property
    def port(self):
        return self._port

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *_args):
        self.close()

    def start(self):
        if self._thread is not None:
            raise RuntimeError('manual web server already started')
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        if not self._started.wait(10):
            self.close()
            raise TimeoutError('manual web server startup timed out')
        if self._startup_error:
            raise RuntimeError('manual web server failed to start') from self._startup_error
        self._watchdog = threading.Thread(target=self._watch, daemon=True)
        self._watchdog.start()

    def _run(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._serve())
        except Exception as error:
            self._startup_error = error
            stage = 'running' if self._started.is_set() else 'startup'
            self._started.set()
            self._component_failed(error, 'serve_loop', stage)
        finally:
            self._loop.close()

    async def _serve(self):
        self._stop_async = asyncio.Event()
        async with serve(
            self._connection, self._host, self._requested_port,
            process_request=self._http_request, ping_interval=None,
            close_timeout=0.5, max_size=4096, max_queue=8, compression=None,
        ) as server:
            self._port = server.sockets[0].getsockname()[1]
            self._started.set()
            await self._stop_async.wait()

    def _watch(self):
        interval = min(0.025, self.authority.renewal_ms / 2000.0)
        while not self._closed.wait(interval):
            if self.authority.poll(time.monotonic).status != 'open':
                continue
            try:
                status = self.status_provider()
                if not isinstance(status, dict):
                    raise ValueError('invalid status')
                if status.get('session_alive', status.get('ready')) is True:
                    self._has_been_ready = True
                elif self._has_been_ready:
                    reason = status.get('_p6_failure_code')
                    self.authority.abort(reason or 'feedback_unavailable')
            except Exception as error:
                self._component_failed(error, 'watchdog')

    def close(self):
        self._closed.set()
        if self.authority.snapshot().status == 'open':
            self.authority.abort('component_failed')
        if self._loop and self._stop_async and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._stop_async.set)
        if self._thread:
            self._thread.join(timeout=4)
        if self._watchdog:
            self._watchdog.join(timeout=2)
        if (self._thread and self._thread.is_alive()) or (
                self._watchdog and self._watchdog.is_alive()):
            raise RuntimeError('manual web server did not stop cleanly')

    async def _http_request(self, _connection, request):
        path = urlsplit(request.path).path
        headers = request.headers
        common = [
            ('Cache-Control', 'no-store'),
            ('X-Content-Type-Options', 'nosniff'),
            ('Referrer-Policy', 'no-referrer'),
            ('Content-Security-Policy',
             "default-src 'self'; frame-ancestors 'none'; base-uri 'none'"),
        ]
        if path in _ASSETS:
            name, content_type = _ASSETS[path]
            try:
                data = (Path(__file__).resolve().parent / 'web' / name).read_bytes()
            except OSError:
                return Response(404, 'Not Found', Headers(common), b'not found')
            return Response(200, 'OK', Headers(common + [('Content-Type', content_type)]), data)
        if path != '/ws':
            return Response(404, 'Not Found', Headers(common), b'not found')
        host, origin = headers.get('Host', ''), headers.get('Origin', '')
        if not host or origin != 'http://' + host:
            return Response(403, 'Forbidden', Headers(common), b'origin rejected')
        return None

    def _status(self):
        try:
            status = self.status_provider()
            if not isinstance(status, dict):
                raise ValueError('invalid status')
            public = {key: status[key] for key in _STATUS_FIELDS if key in status}
            json.dumps(public, allow_nan=False)
            return public
        except Exception as error:
            self._component_failed(error, 'status_snapshot')
            return None

    @staticmethod
    async def _send(websocket, message):
        await websocket.send(json.dumps(message, ensure_ascii=False, allow_nan=False))

    async def _states(self, websocket, role):
        while True:
            session = self.authority.snapshot()
            status = self._status()
            if status is None:
                return
            await self._send(websocket, {
                'type': 'state', 'role': role, 'session_status': session.status,
                'session_reason': session.reason, 'keyboard': sorted(session.keyboard),
                'mouse': sorted(session.mouse), 'status': status,
            })
            if session.status != 'open':
                return
            await asyncio.sleep(.2)

    async def _pings(self, websocket, role, token):
        # Probe on a fixed schedule instead of waiting for one pong before
        # sending the next. Both the probe age and last-pong deadline remain
        # bounded by the configured disconnect timeout.
        last_pong = time.monotonic()
        next_ping = last_pong
        timeout = self.authority.timeout_ms / 1000.0
        interval = self.authority.renewal_ms / 1000.0
        pending = {}
        try:
            while self.authority.snapshot().status == 'open':
                now = time.monotonic()
                remaining = timeout - (now - last_pong)
                if remaining <= 0:
                    if role == 'controller':
                        self._record_liveness(
                            'pong_deadline', last_pong_age_ms=round((now - last_pong) * 1000, 3))
                    self.authority.transport_failed(token, 'lease_timeout')
                    return
                if now >= next_ping and len(pending) < _MAX_PENDING_PINGS:
                    try:
                        waiter = await asyncio.wait_for(websocket.ping(), remaining)
                    except asyncio.TimeoutError:
                        if role == 'controller':
                            self._record_liveness('ping_write_deadline')
                        self.authority.transport_failed(token, 'lease_timeout')
                        return
                    except websockets.exceptions.ConnectionClosed:
                        self.authority.transport_failed(token, 'controller_disconnected')
                        return
                    pending[waiter] = now
                    if role == 'controller':
                        self._record_liveness(
                            'ping_sent', schedule_late_ms=round(max(0.0, now - next_ping) * 1000, 3))
                    next_ping = time.monotonic() + interval

                deadline = last_pong + timeout
                if len(pending) < _MAX_PENDING_PINGS:
                    deadline = min(deadline, next_ping)
                wait_time = max(0.0, deadline - time.monotonic())
                if pending:
                    completed, _ = await asyncio.wait(
                        pending, timeout=wait_time, return_when=asyncio.FIRST_COMPLETED)
                else:
                    await asyncio.sleep(wait_time)
                    completed = set()

                snapshot = self.authority.snapshot()
                if snapshot.status != 'open':
                    if role == 'controller':
                        self._record_liveness('authority_ended', reason=snapshot.reason)
                    return
                now = time.monotonic()
                if now - last_pong >= timeout:
                    if role == 'controller':
                        self._record_liveness('pong_deadline', last_pong_age_ms=round((now - last_pong) * 1000, 3))
                    self.authority.transport_failed(token, 'lease_timeout')
                    return
                valid_pong = False
                for waiter in completed:
                    sent_at = pending.pop(waiter)
                    if waiter.cancelled():
                        self.authority.transport_failed(token, 'controller_disconnected')
                        return
                    try:
                        waiter.result()
                    except websockets.exceptions.ConnectionClosed:
                        self.authority.transport_failed(token, 'controller_disconnected')
                        return
                    if role == 'controller':
                        self._record_liveness(
                            'pong_processed', rtt_ms=round((now - sent_at) * 1000, 3))
                    if now - sent_at < timeout:
                        valid_pong = True
                if valid_pong:
                    if role == 'controller' and not self.authority.renew_liveness(
                            token, time.monotonic):
                        return
                    last_pong = time.monotonic()
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if role == 'controller':
                self._component_failed(error, 'ping_task')
            else:
                self.authority.transport_failed(token, 'controller_disconnected')
        finally:
            for waiter in pending:
                if not waiter.done():
                    waiter.cancel()
                elif not waiter.cancelled():
                    waiter.exception()

    async def _action(self, websocket, role, token, message):
        kind, request_id = message.get('type'), message.get('id')
        trace = role == 'controller' and kind == 'input'
        if trace:
            sequence = message.get('sequence')
            client_ms = message.get('client_ms')
            trigger = message.get('trigger')
            epoch = message.get('recovery_epoch', 0)
            valid_epoch = type(epoch) is int and 0 <= epoch <= _MAX_BROWSER_INT
            fields = {
                'sequence': sequence if type(sequence) is int and 0 < sequence <= _MAX_BROWSER_INT else None,
                'client_ms': client_ms if type(client_ms) is int and 0 <= client_ms <= _MAX_BROWSER_INT else None,
                'trigger': trigger if isinstance(trigger, str) and trigger in _INPUT_TRIGGERS else None,
                'recovery_epoch': epoch if valid_epoch else None,
                'held': None,
            }
            self._record_liveness('input_received', **fields)
        if type(request_id) is not int or request_id <= 0:
            if trace:
                self._record_liveness('input_result', sequence=fields['sequence'], outcome='invalid_request_id')
            return False
        outcome = 'forbidden'
        if kind == 'disconnect':
            outcome = 'ok' if self.authority.disconnect(token, time.monotonic) else 'forbidden'
        elif role != 'controller':
            outcome = 'read_only'
        elif kind == 'input':
            keyboard, mouse = message.get('keyboard'), message.get('mouse')
            if (not valid_epoch or not isinstance(keyboard, list) or not isinstance(mouse, list)
                    or len(keyboard) > 4 or len(mouse) > 4
                    or not all(isinstance(v, str) for v in keyboard + mouse)):
                outcome = 'invalid_input'
            else:
                fields['held'] = bool(keyboard or mouse)
                status = self._status()
                if status is None:
                    outcome = 'unavailable'
                elif (keyboard or mouse) and status.get('accepting_input', status.get('ready')) is not True:
                    outcome = 'recovery_wait' if status.get('recovery_stage') else 'not_ready'
                elif self.authority.submit(token, message.get('sequence'),
                                           frozenset(keyboard), frozenset(mouse), time.monotonic,
                                           recovery_epoch=epoch, trigger=fields['trigger'] or ''):
                    outcome = 'ok'
                else:
                    outcome = 'input_rejected'
        elif kind == 'focus':
            outcome = ('ok' if self.authority.focus_lost(
                token, message.get('sequence'), time.monotonic) else 'input_rejected')
        elif kind == 'stop':
            outcome = 'ok' if self.authority.stop(token, time.monotonic) else 'forbidden'
        elif kind == 'apply':
            outcome = 'forbidden'
        else:
            outcome = 'unknown_action'
        if trace:
            authority = self.authority.liveness_diagnostics()
            self._record_liveness(
                'input_result', sequence=fields['sequence'], held=fields['held'], outcome=outcome,
                authority_accepted_ns=authority['last_input_ns'] if outcome == 'ok' else None,
                authority_rejection=authority['last_input_rejection'] if outcome == 'input_rejected' else None,
            )
        await self._send(websocket, {
            'type': 'result', 'id': request_id, 'ok': outcome == 'ok', 'reason': outcome,
        })
        return kind in ('stop', 'disconnect') and outcome == 'ok'

    async def _connection(self, websocket):
        token = None
        tasks = []
        try:
            raw = await asyncio.wait_for(websocket.recv(), 3)
            message = json.loads(raw)
            if not isinstance(message, dict) or message.get('type') != 'claim':
                return
            grant = self.authority.connect(message.get('access_token'), time.monotonic)
            if grant is None:
                return
            token = grant.token
            await self._send(websocket, {
                'type': 'claimed', 'role': grant.role,
                'renewal_ms': self.authority.renewal_ms,
            })
            tasks = [
                asyncio.create_task(self._pings(websocket, grant.role, token)),
                asyncio.create_task(self._states(websocket, grant.role)),
            ]
            async for raw in websocket:
                try:
                    message = json.loads(raw)
                except (ValueError, UnicodeDecodeError):
                    break
                if not isinstance(message, dict) or await self._action(
                        websocket, grant.role, token, message):
                    break
        except (asyncio.TimeoutError, ValueError, websockets.exceptions.ConnectionClosed):
            pass
        except Exception as error:
            if self._diagnostics is not None and token is not None:
                self._component_failed(error, 'connection_handler')
            raise
        finally:
            for task in tasks:
                task.cancel()
            if tasks:
                await asyncio.gather(*tasks, return_exceptions=True)
            if token is not None:
                self.authority.disconnect(token, time.monotonic)
