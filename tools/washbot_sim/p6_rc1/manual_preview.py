"""Expose the isolated simulated menu on host loopback for an SSH browser."""
import argparse
import json
import os
from pathlib import Path
import re
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time

from tools.washbot_sim.isolation.stream_relay import StreamRelay


class PreviewInterrupted(Exception):
    pass


def interrupted(_signum, _frame):
    raise PreviewInterrupted()


def main():
    parser = argparse.ArgumentParser(description='Interactive P6 preview; simulated MCU only')
    parser.add_argument('--artifacts', type=Path, required=True)
    parser.add_argument('--duration-seconds', type=int, default=1800)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    if args.artifacts.is_symlink() or not args.artifacts.is_dir():
        raise ValueError('artifacts must be an existing non-symlink directory')
    task = args.artifacts.resolve(strict=True)
    if (not task.is_relative_to(root / 'codex_product') or task == root / 'codex_product'
            or not 1 <= args.duration_seconds <= 3580):
        raise ValueError('artifacts or duration outside allowed bounds')
    if not sys.stdin.isatty():
        raise ValueError('interactive preview needs an SSH terminal')
    case = Path(tempfile.mkdtemp(prefix='preview_', dir=task))
    # A directory FD keeps the Unix socket address short even for long task paths.
    case_fd = os.open(case, os.O_RDONLY | os.O_DIRECTORY)
    bridge = '/proc/self/fd/{}/web.sock'.format(case_fd)
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.bind(('127.0.0.1', 0))
    listener.listen(16)
    host_port = listener.getsockname()[1]
    parent_read, parent_write = os.pipe()
    wrapper = root / 'tools/washbot_sim/isolation/run_isolated.sh'
    child = subprocess.Popen([str(wrapper), '--artifacts', str(task), '--', sys.executable,
                              '-u', '-m', 'tools.washbot_sim.p6_rc1.manual_preview_inner',
                              '--workspace', str(root), '--case', str(case),
                              '--parent-fd', str(parent_read),
                              '--duration-seconds', str(args.duration_seconds)],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, pass_fds=(parent_read,),
                             start_new_session=True, bufsize=0)
    os.close(parent_read)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    relay = None
    buffer = bytearray()
    token = None
    started = time.monotonic()
    result = 1
    try:
        while True:
            # Drain the child output even after exit so abnormal reasons are visible.
            if token is None and time.monotonic() - started > 40:
                raise RuntimeError('isolated preview startup timed out')
            readable, _, _ = select.select((child.stdout.fileno(), sys.stdin.fileno()), (), (), .25)
            if sys.stdin.fileno() in readable:
                data = os.read(sys.stdin.fileno(), 1024)
                if not data:
                    break
                if b'q' in data.lower():
                    child.stdin.write(b'q\n')
                    child.stdin.flush()
            if child.stdout.fileno() in readable:
                chunk = os.read(child.stdout.fileno(), 4096)
                if not chunk:
                    result = child.wait(timeout=5)
                    break
                buffer.extend(chunk)
                if len(buffer) > 65536:
                    raise RuntimeError('preview output limit reached')
                while b'\n' in buffer:
                    raw, _, remain = buffer.partition(b'\n')
                    buffer[:] = remain
                    line = raw.decode('utf-8', 'replace')
                    if line.startswith('PREVIEW_READY '):
                        if token is not None:
                            raise RuntimeError('duplicate preview readiness')
                        data = json.loads(line[len('PREVIEW_READY '):])
                        token = data['token']
                        if not isinstance(token, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', token):
                            raise ValueError('invalid preview token')
                        def connect_bridge():
                            target = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                            target.settimeout(3)
                            target.connect(bridge)
                            return target
                        relay = StreamRelay(listener, connect_bridge)
                        relay.start()
                        print('模拟环境：P6 模拟下位机和底盘，仅供测试。', flush=True)
                        print('SSH 转发（把 SUNRISE_SSH_HOST 换成可用的 Sunrise SSH 别名）：', flush=True)
                        print('ssh -N -L 127.0.0.1:{0}:127.0.0.1:{0} SUNRISE_SSH_HOST'.format(host_port), flush=True)
                        print('SIM_URL=http://127.0.0.1:{}/#{}'.format(host_port, token), flush=True)
                        print('网页停止或本终端输入 Q 并回车可退出；记录：' + str(case), flush=True)
                    else:
                        if token:
                            line = line.replace(token, '<redacted>')
                        line = re.sub(r'(/#)[A-Za-z0-9_-]+', r'\1<redacted>', line)
                        print(line, flush=True)
    except PreviewInterrupted:
        print('模拟预览正在退出。', flush=True)
    finally:
        if relay is not None:
            relay.close()
        else:
            listener.close()
        try:
            child.stdin.close()
        except OSError:
            pass
        os.close(parent_write)
        try:
            child.wait(timeout=6)
        except subprocess.TimeoutExpired:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(child.pid, sig)
                    child.wait(timeout=3)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
        os.close(case_fd)
        print('模拟记录目录：' + str(case), flush=True)
    return result


if __name__ == '__main__':
    raise SystemExit(main())
