#!/usr/bin/env python3
"""Execute the README launch/replay/service/topic commands on the actual X5.

Run after other BPU benchmarks, in an unused ROS_DOMAIN_ID. Only processes
started by this script are stopped. No robot motion interfaces are used.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def stop(process):
    if process is None:
        return None
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        return process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        return process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory('washbot_vehicle_detector'))
    report = {'status': 'FAIL', 'input_mode': 'archived photo replay',
              'domain': os.environ.get('ROS_DOMAIN_ID', '0'), 'cases': []}
    processes, handles = [], []
    try:
        missing = subprocess.run(
            ['ros2', 'run', 'washbot_vehicle_detector', 'vehicle_detector',
             '--ros-args', '-p', 'model_path:=/tmp/washbot_missing_model_for_acceptance/model.bin'],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=25)
        report['initialization_failure'] = {'exit_code': missing.returncode, 'log': missing.stdout}
        assert missing.returncode != 0 and 'BPU model initialization failed' in missing.stdout
        assert 'Loaded one vehicle model on' not in missing.stdout

        log_path = args.output.with_suffix('.node.log')
        log = log_path.open('w')
        handles.append(log)
        node = subprocess.Popen(
            ['ros2', 'launch', 'washbot_vehicle_detector', 'vehicle_detector.launch.py'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(node)
        deadline = time.monotonic() + 30
        while 'Loaded one vehicle model on' not in log_path.read_text():
            if node.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Node initialization did not complete: ' + log_path.read_text())
            time.sleep(0.1)

        for filename, present in [('vehicle_oak.png', True), ('no_vehicle_office.jpg', False)]:
            replay_log = args.output.with_name(filename + '.replay.log').open('w')
            handles.append(replay_log)
            replay = subprocess.Popen(
                [sys.executable, str(share / 'scripts/replay_image.py'), str(share / 'samples' / filename)],
                stdout=replay_log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(replay)
            subscribers = []
            for topic, msgtype in [('/vehicle/detected', 'std_msgs/msg/Bool'),
                                   ('/vehicle/result', 'std_msgs/msg/String')]:
                subscriber = subprocess.Popen(
                    ['ros2', 'topic', 'echo', topic, msgtype, '--once', '--full-length'], text=True,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
                processes.append(subscriber)
                subscribers.append(subscriber)
            time.sleep(3)
            call = subprocess.run(
                ['ros2', 'service', 'call', '/vehicle/detect', 'std_srvs/srv/Trigger', '{}'],
                text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=25)
            outputs = [p.communicate(timeout=15)[0] for p in subscribers]
            expected = 'true' if present else 'false'
            assert call.returncode == 0 and 'success=True' in call.stdout, call.stdout
            assert '"present": ' + expected in call.stdout, call.stdout
            assert all(p.returncode == 0 for p in subscribers), outputs
            assert 'data: ' + expected in outputs[0], outputs[0]
            assert 'vehicle_test_image_replay' in outputs[1], outputs[1]
            replay_code = stop(replay)
            assert replay_code == 0, replay_code
            report['cases'].append({'image': filename, 'expected_present': present,
                'service_exit_code': call.returncode, 'service_output': call.stdout,
                'bool_output': outputs[0], 'result_output': outputs[1], 'replay_exit_code': replay_code})
        report['status'] = 'PASS'
    except Exception as error:
        report['error'] = str(error)
    finally:
        report['owned_process_exit_codes'] = [stop(p) for p in reversed(processes)]
        for handle in handles:
            handle.close()
        if any(code != 0 for code in report['owned_process_exit_codes']):
            report['status'] = 'FAIL'
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report['status'] == 'PASS' else 1)


if __name__ == '__main__':
    main()
