"""Check the archived cells and geometry using an isolated ROS 2 Humble Map Server."""
import argparse
import hashlib
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import yaml
import rclpy
from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def verify_grid(msg, expected):
    origin = msg.info.origin
    x, y, yaw = expected['origin_xy_yaw']
    q = origin.orientation
    target_q = (0., 0., math.sin(yaw / 2), math.cos(yaw / 2))
    quaternion_alignment = abs(sum(a*b for a, b in zip((q.x, q.y, q.z, q.w), target_q)))
    geometry = (
        msg.header.frame_id == 'map',
        (msg.info.width, msg.info.height) == (expected['width'], expected['height']),
        math.isclose(msg.info.resolution, expected['resolution_m'], rel_tol=1e-6),
        math.isclose(origin.position.x, x, abs_tol=1e-6),
        math.isclose(origin.position.y, y, abs_tol=1e-6),
        math.isclose(origin.position.z, 0., abs_tol=1e-6),
        math.isclose(quaternion_alignment, 1., abs_tol=1e-6),
    )
    digest = hashlib.sha256(bytes(msg.data)).hexdigest()
    if not all(geometry) or digest != expected['ros_data_sha256']:
        raise ValueError(f'Unexpected map geometry or cell data: {msg.info}, {digest}')
    print(f'PASS Nav2 /map: {msg.info.width}x{msg.info.height}, {len(msg.data)} cells, SHA256 {digest}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('site', type=Path, help='directory containing metadata.yaml')
    site = parser.parse_args().site.resolve(strict=True)
    expected = yaml.safe_load((site/'metadata.yaml').read_text())['occupancy']
    map_yaml = (site/expected['yaml']).resolve(strict=True)
    server = Path(get_package_prefix('nav2_map_server'))/'lib/nav2_map_server/map_server'
    # Use only loopback discovery, plus a unique namespace so a previous server cannot satisfy the test.
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '73')
    namespace = f'/washbot_map_check_{os.getpid()}'
    with tempfile.TemporaryDirectory(prefix='washbot-map-server-') as cwd:
        os.environ['ROS_LOG_DIR'] = cwd
        rclpy.init(args=[])
        node = rclpy.create_node('archive_check', namespace=namespace)
        messages = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, 'map', messages.append, qos)
        client = node.create_client(ChangeState, 'map_server/change_state')
        proc = None
        try:
            proc = subprocess.Popen([str(server), '--ros-args', '-r', '__ns:='+namespace,
                                     '-p', 'yaml_filename:='+str(map_yaml)], cwd=cwd)
            if not client.wait_for_service(timeout_sec=30):
                raise TimeoutError('Map Server lifecycle service did not appear')
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request()
                request.transition.id = transition
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=20)
                if not future.done() or not future.result().success:
                    raise RuntimeError(f'Map Server transition {transition} failed')
            deadline = time.monotonic() + 15
            while not messages and time.monotonic() < deadline and proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.25)
            if not messages:
                raise TimeoutError('Map Server did not publish an OccupancyGrid')
            verify_grid(messages[-1], expected)
        finally:
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
