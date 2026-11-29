"""Run the real menu and synthetic P6 owner inside the mandatory sandbox."""
import argparse
import json
import os
from pathlib import Path
import pty
import re
import select
import signal
import socket
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, remap_args
from tools.washbot_sim.isolation.stream_relay import StreamRelay
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment


class PreviewStopped(Exception):
    pass


def terminate(_signal, _frame):
    raise PreviewStopped('process terminated')


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=3)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--parent-fd', type=int, required=True)
    parser.add_argument('--duration-seconds', type=int, required=True)
    args = parser.parse_args()
    root, case = args.workspace.resolve(strict=True), args.case.resolve(strict=True)
    if (not case.is_relative_to(root / 'codex_product') or case == root / 'codex_product'
            or not 1 <= args.duration_seconds <= 3580):
        raise ValueError('invalid isolated preview directory or duration')
    assert_isolated_environment()
    if PREFIX != '/p6_ci' or os.environ.get('ROS_NAMESPACE') != PREFIX:
        raise RuntimeError('isolated P6 namespace is required')
    prefix = Path(get_package_prefix('washbot_base_driver')).resolve()
    if not prefix.is_relative_to((root / 'install_v2').resolve()):
        raise RuntimeError('driver is not from this workspace install_v2')
    binary = prefix / 'lib/washbot_base_driver/base_driver_node'
    state = case / 'owner_state'
    state.mkdir(mode=0o700)
    provision = subprocess.run([str(binary), '--p6-provision', str(state)],
                               capture_output=True, text=True, timeout=10)
    (case / 'provision.log').write_text('exit=' + str(provision.returncode) + '\n' +
                                        provision.stdout + provision.stderr)
    if provision.returncode:
        raise RuntimeError('simulated owner state provision failed')
    peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=('127.0.0.1', 32002))
    server = SimulatedMCUServer(peer)
    peer_stop = threading.Event()
    peer_errors = []
    def run_peer():
        try:
            server.run(stop=peer_stop, duration_s=args.duration_seconds + 15)
        except BaseException as error:
            peer_errors.append(type(error).__name__)
    thread = threading.Thread(target=run_peer, daemon=True)
    thread.start()
    owner_file = (case / 'owner.log').open('w', encoding='utf-8')
    owner = subprocess.Popen([str(binary), '--ros-args', '-p', 'state_dir:=' + str(state),
                              '-p', 'local_ip:=127.0.0.1', '-p', 'local_port:=32002',
                              '-p', 'mcu_ip:=127.0.0.2', '-p', 'mcu_port:=32001',
                              *remap_args()], stdout=owner_file, stderr=subprocess.STDOUT,
                             start_new_session=True)
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    menu = None
    relay = None
    socket_path = case / 'web.sock'
    case_fd = os.open(case, os.O_RDONLY | os.O_DIRECTORY)
    socket_identity = None
    captured = bytearray()
    token = None
    ready = False
    selected = False
    stopped_by_input = False
    started = time.monotonic()
    deadline_stop = None
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, terminate)
    try:
        menu = subprocess.Popen([str(root / 'src/washbot_debug_control/scripts/debug-v2'),
                                 '--session-dir', str(case / 'sessions'), 'menu'],
                                stdin=slave, stdout=slave, stderr=slave,
                                close_fds=True, start_new_session=True)
        os.close(slave)
        slave = None
        while True:
            now = time.monotonic()
            if now - started >= args.duration_seconds and deadline_stop is None:
                os.write(master, b'q')
                deadline_stop = now + 8
            if deadline_stop is not None and now >= deadline_stop:
                raise RuntimeError('duration limit stop was not confirmed')
            if owner.poll() is not None or peer_errors:
                raise RuntimeError('simulated owner or MCU exited unexpectedly')
            if menu.poll() is not None:
                if ready:
                    break
                raise RuntimeError('menu exited before preview was ready')
            if not ready and time.monotonic() - started > 30:
                raise RuntimeError('preview startup timed out')
            readable, _, _ = select.select((master, sys.stdin.fileno(), args.parent_fd), (), (), .2)
            if args.parent_fd in readable and not os.read(args.parent_fd, 1):
                raise PreviewStopped('preview parent disconnected')
            if sys.stdin.fileno() in readable:
                data = os.read(sys.stdin.fileno(), 1024)
                if not data:
                    raise PreviewStopped('terminal disconnected')
                if b'q' in data.lower() and not stopped_by_input:
                    os.write(master, b'q')
                    stopped_by_input = True
            if master in readable:
                try:
                    chunk = os.read(master, 65536)
                except BlockingIOError:
                    chunk = b''
                captured.extend(chunk)
                if len(captured) > 1024 * 1024:
                    raise RuntimeError('preview terminal output limit reached')
                if not selected and b'WASHBOT V2' in captured:
                    os.write(master, b'2\n')
                    selected = True
                match = re.search(rb'http://127\.0\.0\.1:(\d+)/#([A-Za-z0-9_-]+)', captured)
                if match and not ready:
                    port, token = int(match.group(1)), match.group(2).decode('ascii')
                    if socket_path.exists() or socket_path.is_symlink():
                        raise RuntimeError('preview bridge path already exists')
                    listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                    listener.bind('/proc/self/fd/{}/web.sock'.format(case_fd))
                    os.chmod(socket_path, 0o600)
                    socket_identity = socket_path.lstat().st_ino
                    listener.listen(16)
                    relay = StreamRelay(listener, lambda: socket.create_connection(('127.0.0.1', port), timeout=3))
                    relay.start()
                    print('PREVIEW_READY ' + json.dumps({'token': token}), flush=True)
                    ready = True
                if ready and captured.count(b'WASHBOT V2') >= 2:
                    break
        if ready:
            sessions = list((case / 'sessions').glob('*/session.json'))
            if len(sessions) != 1:
                raise RuntimeError('preview session result is missing or ambiguous')
            result = json.loads(sessions[0].read_text())
            if result.get('result') == 'COMPLETED' and result.get('failure_reason') is None:
                print('PREVIEW_ENDED ' + ('duration_limit' if deadline_stop else 'session_ended'), flush=True)
                return 0
            failure = result.get('failure_reason') or {}
            print('PREVIEW_ENDED abnormal ' + str(failure.get('reason', result.get('result'))), flush=True)
            return 1
        return 1
    except PreviewStopped as error:
        print('PREVIEW_ENDED ' + str(error), flush=True)
        return 1
    finally:
        if relay is not None:
            relay.close()
        stop_process(menu)
        stop_process(owner)
        peer_stop.set()
        thread.join(timeout=3)
        server.close()
        owner_file.close()
        if slave is not None:
            os.close(slave)
        os.close(master)
        redacted = bytes(captured)
        if token is not None:
            redacted = redacted.replace(token.encode(), b'<redacted>')
        redacted = re.sub(rb'(/#)[A-Za-z0-9_-]+', rb'\1<redacted>', redacted)
        (case / 'terminal.redacted.log').write_bytes(redacted)
        if socket_identity is not None:
            try:
                if socket_path.is_socket() and socket_path.lstat().st_ino == socket_identity:
                    socket_path.unlink()
            except FileNotFoundError:
                pass
        os.close(case_fd)


if __name__ == '__main__':
    raise SystemExit(main())
