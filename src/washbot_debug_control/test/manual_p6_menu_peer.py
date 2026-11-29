"""Menu -> WebSocket -> P6 ROS owner -> independent loopback MCU integration.

Run only inside tools/washbot_sim/isolation/run_isolated.sh with a task-private installation. The PTY
contains an access token; it is retained only in memory and redacted on disk.
"""
import json
import os
from pathlib import Path
import pty
import re
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time

root, result_dir = map(Path, sys.argv[1:3])
MODE = sys.argv[3] if len(sys.argv) > 3 else 'normal'
if MODE not in ('normal', 'disconnect', 'fault', 'auto'):
    raise ValueError('unknown case')
sys.path.insert(0, str(root))
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState
from websockets.sync.client import connect

assert_isolated_environment()
assert PREFIX == '/p6_ci' and os.environ.get('ROS_NAMESPACE') == PREFIX
case = Path(tempfile.mkdtemp(prefix='menu_web_p6_', dir=result_dir))
if MODE == 'auto':
    state = Path(os.environ['WASHBOT_SIM_AUTO_STATE']).resolve()
    if not state.is_relative_to(result_dir.resolve()) or not state.is_dir() or any(state.iterdir()):
        raise RuntimeError('auto-owner state must be an empty task-owned directory')
else:
    state = case / 'owner_state'
    state.mkdir(mode=0o700)
from ament_index_python.packages import get_package_prefix

prefix = Path(get_package_prefix('washbot_base_driver')).resolve()
if not prefix.is_relative_to((root / 'install_v2').resolve()):
    raise RuntimeError('P6 owner is not from this workspace install_v2')
binary = prefix / 'lib/washbot_base_driver/base_driver_node'
provision = subprocess.run([str(binary), '--p6-provision', str(state)],
                           capture_output=True, text=True, timeout=10)
assert provision.returncode == 0, (provision.returncode, provision.stderr)

peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=('127.0.0.1', 32002))
traffic = []
received = peer.receive
def record_receive(raw, source, now):
    kind, _, body = decode_frame(raw, 'host')
    if kind == 0x20:
        traffic.append({'op': body[30], 'request': struct.unpack_from('<I', body, 12)[0],
                        'target': struct.unpack_from('<i', body, 24)[0]})
    return received(raw, source, now)
peer.receive = record_receive
server = SimulatedMCUServer(peer)
server_send = server._send
hold_stopped = threading.Event()
withheld = []
peer_links = []
def gated_send(packets):
    outgoing = []
    for raw in packets:
        kind, _, body = decode_frame(raw, 'mcu')
        if kind == 0x23:
            peer_links.append({'at': time.monotonic_ns(), 'state': body[20],
                               'flags': body[21], 'fault_class': body[22]})
        if kind == 0x22 and body[32] == 5 and hold_stopped.is_set():
            withheld.append(struct.unpack_from('<I', body, 16)[0])
        else:
            outgoing.append(raw)
    server_send(outgoing)
server._send = gated_send
peer_stop = threading.Event()
peer_errors = []
def serve_peer():
    try:
        server.run(stop=peer_stop, duration_s=120)
    except BaseException as error:
        peer_errors.append(repr(error))
peer_thread = threading.Thread(target=serve_peer, daemon=True)
peer_thread.start()

owner_file = (case / 'owner.log').open('w', encoding='utf-8')
owner = None
if MODE != 'auto':
    owner = subprocess.Popen([str(binary), '--ros-args', '-p', 'state_dir:=' + str(state),
                              '-p', 'local_ip:=127.0.0.1', '-p', 'local_port:=32002',
                              '-p', 'mcu_ip:=127.0.0.2', '-p', 'mcu_port:=32001', *remap_args()],
                             stdout=owner_file, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(args=['--ros-args', *remap_args()])
node = Node('manual_web_ci_observer', namespace=PREFIX, start_parameter_services=False)
qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
sessions, motions, intents = [], [], []
timeline = []
def on_session(m):
    sessions.append(m)
    timeline.append({'at': time.monotonic_ns(), 'kind': 'session',
                     'handle': m.handle, 'boot': m.boot_id, 'session': m.session_id,
                     'state': m.state, 'reason': m.reason, 'health': m.health_flags,
                     'link_at': m.host_rx_monotonic_ns})
def on_motion(m):
    motions.append(m)
    timeline.append({'at': time.monotonic_ns(), 'kind': 'motion',
                     'handle': m.handle, 'boot': m.boot_id, 'session': m.session_id,
                     'phase': m.phase, 'reason': m.reason, 'direction': m.direction,
                     'goal': m.request_id, 'stop_id': m.stop_request_id, 'stop_state': m.stop_state})
def on_intent(m):
    intents.append(m)
    timeline.append({'at': time.monotonic_ns(), 'kind': 'intent',
                     'handle': m.handle, 'sequence': m.input_seq, 'direction': m.direction,
                     'issued': m.issued_monotonic_ns, 'valid_ms': m.valid_ms})
node.create_subscription(P6SessionState, topic('/base/p6/v1/session_state'), on_session, qos)
node.create_subscription(P6MotionState, topic('/base/p6/v1/motion_state'), on_motion, qos)
node.create_subscription(P6MotionIntent, topic('/base/p6/v1/motion_intent'), on_intent, 100)
executor = SingleThreadedExecutor()
executor.add_node(node)
ros_thread = threading.Thread(target=executor.spin, daemon=True)
ros_thread.start()
master, slave = pty.openpty()
os.set_blocking(master, False)
terminal = bytearray()
child = None
connections = []
client_timeline = []


def read_terminal():
    while select.select([master], [], [], 0)[0]:
        try:
            chunk = os.read(master, 16384)
        except (BlockingIOError, OSError):
            break
        if not chunk:
            break
        terminal.extend(chunk)


def wait_for(predicate, description, timeout=8, renew=None):
    deadline = time.monotonic() + timeout
    next_renew = 0.
    while time.monotonic() < deadline:
        read_terminal()
        if child is not None and child.poll() is not None:
            raise AssertionError('menu exited before ' + description)
        if owner is not None and owner.poll() is not None:
            raise AssertionError('owner exited before ' + description)
        if peer_errors:
            raise AssertionError('peer failure ' + repr(peer_errors))
        if predicate():
            return
        if renew and time.monotonic() >= next_renew:
            renew()
            next_renew = time.monotonic() + .08
        time.sleep(.01)
    raise AssertionError('timeout ' + description + ' traffic=' + repr(traffic[-20:]) +
                         ' sessions=' + repr([(x.state, x.reason, x.health_flags) for x in sessions[-8:]]) +
                         ' motions=' + repr([(x.phase, x.direction, x.request_id, x.stop_request_id, x.stop_state, x.reason) for x in motions[-8:]]))


def url_from(offset):
    text = terminal[offset:].decode('utf-8', 'replace')
    match = re.search(r'http://127\.0\.0\.1:(\d+)/#([A-Za-z0-9_-]+)', text)
    return (int(match.group(1)), match.group(2)) if match else None


class Client:
    def __init__(self, port, token):
        self.socket = connect('ws://127.0.0.1:' + str(port) + '/ws',
                              origin='http://127.0.0.1:' + str(port),
                              open_timeout=3, close_timeout=1)
        self.messages = []
        self.error = None
        self.counter = 0
        self.sequence = 0
        self.socket.send(json.dumps({'type': 'claim', 'access_token': token}))
        def receive():
            try:
                while True:
                    self.messages.append(json.loads(self.socket.recv()))
            except Exception as error:
                self.error = type(error).__name__
        self.thread = threading.Thread(target=receive, daemon=True)
        self.thread.start()
        connections.append(self)

    def send(self, kind, **fields):
        self.counter += 1
        client_timeline.append({'at': time.monotonic_ns(), 'client': connections.index(self),
                                'type': kind, 'id': self.counter, **fields})
        self.socket.send(json.dumps({'type': kind, 'id': self.counter, **fields}))
        return self.counter

    def input(self, keyboard='', mouse=''):
        self.sequence += 1
        return self.send('input', sequence=self.sequence, keyboard=list(keyboard), mouse=list(mouse))

    def result(self, ident):
        return next((m for m in self.messages if m.get('type') == 'result' and m.get('id') == ident), None)

    def state(self):
        return next((m for m in reversed(self.messages) if m.get('type') == 'state'), None)

    def close(self):
        try:
            self.socket.close()
        except Exception:
            pass
        self.thread.join(timeout=2)


def start_page():
    offset = len(terminal)
    os.write(master, b'2\n')
    wait_for(lambda: url_from(offset), 'advertised page URL', 20)
    port, token = url_from(offset)
    page = Client(port, token)
    wait_for(lambda: any(m.get('type') == 'claimed' for m in page.messages), 'page claim')
    wait_for(lambda: page.state() and page.state().get('status', {}).get('ready'), 'page ready')
    return page, port, token


def newest_goal(direction, baseline):
    return bool(motions and motions[-1].handle and motions[-1].request_id
                and motions[-1].request_id != baseline and motions[-1].direction == direction
                and motions[-1].phase in (2, 4))


def hold_until(page, keyboard, mouse, predicate, label, timeout=5):
    wait_for(predicate, label, timeout, renew=lambda: page.input(keyboard, mouse))


def last_goal():
    return motions[-1].request_id if motions else 0


def last_stop():
    return motions[-1].stop_request_id if motions else 0


def wait_stop(baseline):
    wait_for(lambda: motions and motions[-1].stop_state == 3 and
             motions[-1].stop_request_id not in (0, baseline), 'correlated STOPPED', 5)


def owned_owner():
    for path in (case / 'debug_sessions').glob('*/processes.json'):
        for record in json.loads(path.read_text()):
            if record.get('component') == 'base_driver':
                return record
    return None


try:
    if MODE != 'auto':
        wait_for(lambda: sessions and sessions[-1].state == sessions[-1].INACTIVE and
                 (sessions[-1].health_flags & 7) == 7, 'initial healthy link', 12)
    else:
        assert not any(p.read_text().strip() == 'base_driver_nod'
                       for p in Path('/proc').glob('[0-9]*/comm'))
    child = subprocess.Popen([str(root / 'src/washbot_debug_control/scripts/debug-v2'),
                              '--session-dir', str(case / 'debug_sessions'), 'menu'],
                             stdin=slave, stdout=slave, stderr=slave,
                             start_new_session=True, close_fds=True)
    os.close(slave)
    wait_for(lambda: b'WASHBOT V2' in terminal, 'main menu', 12)
    page, port, token = start_page()
    # Use a separate observer so the running executor never loses its node.
    graph_node = Node('manual_graph_ci', namespace=PREFIX, start_parameter_services=False)
    try:
        assert_namespace_graph(graph_node)
    finally:
        graph_node.destroy_node()
    if MODE == 'auto':
        wait_for(lambda: owned_owner() is not None, 'automatically started owner', 10)
        record = owned_owner()
        assert record['ownership'] == 'OWNED_BY_SESSION' and record['started_by_session'] is True
        owner_pid = record['pid']
        assert Path('/proc/%d/exe' % owner_pid).resolve() == binary.resolve()
        before = last_goal()
        hold_until(page, 'w', '', lambda: newest_goal(1, before), 'auto-owner forward')
        stop_before = last_stop()
        page.input()
        wait_stop(stop_before)
        goal_count = sum(row['op'] in (2, 3) for row in traffic)
        os.write(master, b'q')
        wait_for(lambda: sessions and sessions[-1].reason == 'release_complete', 'Q release', 10)
        wait_for(lambda: owned_owner() and owned_owner().get('state') == 'stopped', 'owner cleanup', 10)
        assert not Path('/proc/%d' % owner_pid).exists()
        time.sleep(.35)
        assert sum(row['op'] in (2, 3) for row in traffic) == goal_count
        for path in (case / 'debug_sessions').rglob('*'):
            if path.is_file():
                assert token.encode() not in path.read_bytes(), 'page token leaked into session files'
        page.close()
        wait_for(lambda: terminal.count(b'WASHBOT V2') >= 2, 'menu after Q', 10)
        os.write(master, b'0\n')
        child.wait(timeout=8)
        assert child.returncode == 0
        print('PASS: menu automatically starts owner; matched STOP, Q release and owned cleanup')
    elif MODE != 'normal':
        before = last_goal()
        hold_until(page, 'w', '', lambda: newest_goal(1, before), 'fault-case forward')
        goal_count = sum(row['op'] in (2, 3) for row in traffic)
        stop_before = last_stop()
        if MODE == 'disconnect':
            page.close()
        else:
            hold_stopped.set()
            page.input('s')
            wait_for(lambda: withheld, 'withheld fault-case STOPPED', 3,
                     renew=lambda: page.input('s'))
            peer.faults.mcu_fault = True
            wait_for(lambda: any(item['flags'] & 16 for item in peer_links), 'explicit MCU fault LINK', 3)
            wait_for(lambda: sessions and sessions[-1].state == sessions[-1].INVALIDATED,
                     'owner invalidation after fault LINK', 3)
            wait_for(lambda: page.error or page.state() and
                     page.state().get('session_status') != 'open', 'fault closes controller', 4)
            peer.faults.mcu_fault = False
            hold_stopped.clear()
        wait_for(lambda: terminal.count(b'WASHBOT V2') >= 2, 'menu after fault or disconnect', 10)
        time.sleep(.4)
        assert sum(row['op'] in (2, 3) for row in traffic) == goal_count, 'old input revived'
        assert any(m.direction == 0 for m in intents), 'no STOP intent observed'
        try:
            page.input('w')
            raise AssertionError('closed page accepted input')
        except Exception as error:
            if isinstance(error, AssertionError):
                raise
        os.write(master, b'0\n')
        child.wait(timeout=8)
        assert child.returncode == 0
        records = sorted((case / 'debug_sessions').glob('*/session.json'),
                         key=lambda item: item.stat().st_mtime)
        latest = json.loads(records[-1].read_text())
        assert latest.get('failure_reason'), latest
        observations = [item.get('observed', {}) for item in latest.get('readiness_results', [])
                        if item.get('name') == 'manual_stop']
        assert observations and observations[0].get('outcome') in ('stopped', 'stop_unconfirmed')
        print('PASS: isolated ' + MODE + ' stopped or remained explicitly unconfirmed; no input replay')
        print('EVIDENCE:', json.dumps({'failure': latest['failure_reason'],
                                     'outcome': observations[0].get('outcome'),
                                     'stop_ids': [m.stop_request_id for m in motions if m.stop_state == 3][-5:],
                                     'old_stop_id': stop_before}, ensure_ascii=False))
    else:
        assert any(m.get('role') == 'controller' for m in page.messages if m.get('type') == 'claimed')
        observer = Client(port, token)
        wait_for(lambda: any(m.get('type') == 'claimed' for m in observer.messages), 'observer claim')
        assert any(m.get('role') == 'observer' for m in observer.messages if m.get('type') == 'claimed')
        forbidden = observer.send('stop')
        wait_for(lambda: observer.result(forbidden), 'observer stop result')
        assert observer.result(forbidden)['reason'] == 'read_only'

        # Same direction via keyboard and mouse stays a single forward intent.
        before = last_goal()
        hold_until(page, 'w', 'w', lambda: newest_goal(1, before), 'forward accepted')
        # Normal change waits on this STOPPED even while the new key is renewed.
        hold_stopped.set()
        prior_stop = last_stop()
        before = last_goal()
        page.input('s')
        wait_for(lambda: len(withheld) > 0, 'withheld STOPPED', 3,
                 renew=lambda: page.input('s'))
        until = time.monotonic() + .25
        while time.monotonic() < until:
            page.input('s')
            time.sleep(.07)
        assert not newest_goal(2, before), 'new direction began before matching STOPPED'
        hold_stopped.clear()
        hold_until(page, 's', '', lambda: newest_goal(2, before), 'reverse after matching STOPPED')
        assert motions[-1].stop_request_id != prior_stop
        # Release during a delayed switch cancels the pending new direction.
        hold_stopped.set()
        withheld_before = len(withheld)
        stop_before, before = last_stop(), last_goal()
        page.input('a')
        wait_for(lambda: len(withheld) > withheld_before, 'second withheld STOPPED', 3,
                 renew=lambda: page.input('a'))
        page.input()
        time.sleep(.15)
        hold_stopped.clear()
        wait_stop(stop_before)
        time.sleep(.15)
        assert not newest_goal(3, before), 'released direction resumed after stop'
        # Left/right each use a fresh correlated STOP.
        for key, direction in (('a', 3), ('d', 4)):
            before, stop_before = last_goal(), last_stop()
            hold_until(page, key, '', lambda: newest_goal(direction, before), key + ' accepted')
            page.input()
            wait_stop(stop_before)

        # Conflict requires all released before a new direction can start.
        before, stop_before = last_goal(), last_stop()
        hold_until(page, 'w', '', lambda: newest_goal(1, before), 'conflict precondition')
        page.input('w', 'a')
        wait_stop(stop_before)
        before = last_goal()
        page.input('a')
        time.sleep(.12)
        assert not newest_goal(3, before), 'conflict cleared without neutral'
        page.input()
        time.sleep(.12)
        hold_until(page, 'a', '', lambda: newest_goal(3, before), 'left after full release')
        stop_before = last_stop()
        page.input()
        wait_stop(stop_before)

        # A controller STOP ends the workflow and asynchronously releases owner.
        result_id = page.send('stop')
        wait_for(lambda: page.result(result_id), 'stop button response')
        assert page.result(result_id)['ok'] is True
        wait_for(lambda: sessions and sessions[-1].reason == 'release_complete', 'release complete', 8)
        page.close()
        observer.close()
        wait_for(lambda: terminal.count(b'WASHBOT V2') >= 2, 'menu after stop', 8)

        # Menu 5 must display the compact actual session records.
        offset = len(terminal)
        os.write(master, b'5\n')
        wait_for(lambda: '查看当前任务日志'.encode() in terminal[offset:], 'log menu', 5)
        os.write(master, b'4\n')
        wait_for(lambda: b'manual-p6.log' in terminal[offset:] and
                 re.search(rb'"target": -?\d+', terminal[offset:]) and
                 re.search(rb'"progress": -?\d+', terminal[offset:]) and
                 re.search(rb'"stop_request_id": [1-9]\d*', terminal[offset:]) and
                 b'washbot_p6/control_result' in terminal[offset:] and
                 b'washbot_p6/event' in terminal[offset:], 'menu 5 P6 logs', 6)
        shown = terminal[offset:].decode('utf-8', 'replace')
        assert re.search(r'"target": -?\d+', shown), 'target not visible in menu 5'
        assert re.search(r'"progress": -?\d+', shown), 'progress not visible in menu 5'
        assert 'washbot_p6/control_result' in shown and 'washbot_p6/event' in shown
        assert re.search(r'"stop_request_id": [1-9]\d*', shown)
        os.write(master, b'0\n')
        wait_for(lambda: terminal.count(b'WASHBOT V2') >= 3, 'menu after logs', 5)

        # A new page is a new session; Q still stops and releases it.
        page2, _, _ = start_page()
        before = last_goal()
        hold_until(page2, 'w', '', lambda: newest_goal(1, before), 'second-session forward')
        stop_before = last_stop()
        os.write(master, b'q')
        wait_for(lambda: sessions and sessions[-1].reason == 'release_complete'
                 and any(m.stop_state == 3 and m.stop_request_id not in (0, stop_before) for m in motions),
                 'Q STOPPED and release', 8)
        page2.close()
        wait_for(lambda: terminal.count(b'WASHBOT V2') >= 4, 'menu after Q', 8)
        os.write(master, b'0\n')
        child.wait(timeout=8)
        assert child.returncode == 0
        assert withheld, 'test did not hold a STOPPED event'
        for identity in set(m.handle for m in intents if m.handle):
            seq = [m.input_seq for m in intents if m.handle == identity]
            assert seq == list(range(1, len(seq) + 1)), (identity, seq)
        session_files = list((case / 'debug_sessions').glob('*/session.json'))
        assert len(session_files) >= 2
        records = [json.loads(path.read_text()) for path in session_files]
        assert any('STOP' in json.dumps(row) for row in records)
        assert not peer_errors
        print('PASS: isolated menu, page authority, P6 owner, peer, STOPPED, release, Q, and logs')
        print('TRACE:', json.dumps({'commands': traffic, 'intent_count': len(intents),
                                     'withheld_stop_events': len(withheld),
                                     'session_records': len(session_files)}, ensure_ascii=False))
finally:
    hold_stopped.clear()
    for connection in connections:
        connection.close()
    if child is not None and child.poll() is None:
        os.killpg(child.pid, signal.SIGTERM)
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=3)
    read_terminal()
    redacted = re.sub(rb'(/#)[A-Za-z0-9_-]+', rb'\1<redacted>', bytes(terminal))
    (case / 'terminal.redacted.log').write_bytes(redacted)
    (case / 'ros_timeline.json').write_text(json.dumps(timeline, ensure_ascii=False, indent=2))
    (case / 'client_timeline.json').write_text(json.dumps(client_timeline, ensure_ascii=False, indent=2))
    (case / 'peer_links.json').write_text(json.dumps(peer_links, ensure_ascii=False, indent=2))
    os.close(master)
    executor.shutdown(timeout_sec=2)
    ros_thread.join(timeout=2)
    node.destroy_node()
    rclpy.shutdown()
    if owner is not None and owner.poll() is None:
        os.killpg(owner.pid, signal.SIGINT)
        try:
            owner.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(owner.pid, signal.SIGTERM)
            owner.wait(timeout=3)
    owner_file.close()
    peer_stop.set()
    peer_thread.join(timeout=3)
    server.close()
    print('CASE_DIR=' + str(case))

