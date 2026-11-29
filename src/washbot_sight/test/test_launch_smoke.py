import os
import signal
import subprocess
import time


def test_ros_launch_starts_without_motion_nodes():
    assert os.environ.get('ROS_DOMAIN_ID', '0') != '0'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    process = subprocess.Popen(
        [
            'ros2', 'launch', 'washbot_sight',
            'perception_integration.launch.py',
            'start_rviz:=false',
            'target_frame:=odom',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        time.sleep(3.0)
        assert process.poll() is None
    finally:
        os.killpg(process.pid, signal.SIGTERM)
        output, _ = process.communicate(timeout=10)
    assert 'Traceback' not in output
    assert 'base_driver' not in output
    assert 'motion_gate' not in output
