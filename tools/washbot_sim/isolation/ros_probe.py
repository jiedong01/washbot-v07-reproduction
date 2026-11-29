"""Verify actual DDS pub/sub solely inside the parent network namespace."""
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC = '/washbot_phase1_isolation_probe'
VALUE = 'isolated_synthetic_sample'


def subscriber():
    rclpy.init()
    node = Node('phase1_isolation_sub', namespace='/washbot_phase1_probe')
    received = []
    node.create_subscription(String, TOPIC, lambda message: received.append(message.data), 10)
    deadline = time.monotonic() + 8.0
    try:
        while time.monotonic() < deadline and not received:
            rclpy.spin_once(node, timeout_sec=0.1)
        if received != [VALUE]:
            raise RuntimeError(f'unexpected isolated sample: {received}')
        print('PASS: isolated DDS received synthetic sample', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def publisher():
    child = subprocess.Popen([sys.executable, '-u', __file__, 'subscribe'],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = Node('phase1_isolation_pub', namespace='/washbot_phase1_probe')
    pub = node.create_publisher(String, TOPIC, 10)
    message = String()
    message.data = VALUE
    try:
        deadline = time.monotonic() + 7.0
        while child.poll() is None and time.monotonic() < deadline:
            pub.publish(message)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
        output, _ = child.communicate(timeout=2.0)
        if child.returncode or 'PASS: isolated DDS' not in output:
            raise RuntimeError(f'isolated subscriber failed: {child.returncode}: {output}')
        print(output.strip())
    finally:
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    subscriber() if sys.argv[1:] == ['subscribe'] else publisher()
