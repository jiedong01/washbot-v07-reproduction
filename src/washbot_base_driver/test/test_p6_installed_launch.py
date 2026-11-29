"""Exercise installed default RC1 launch with a namespaced simulated peer only."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState
from washbot_msgs.srv import P6Session
from tools.washbot_sim.isolation.p6_ros_isolation import ALL_NAMES, PREFIX, assert_namespace_graph, remap_args, topic
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment

candidate, launch_file, root = sys.argv[1:]
assert_isolated_environment()
assert PREFIX
case_dir = Path(tempfile.mkdtemp(prefix="installed_launch_", dir=root))
state_dir = case_dir / "state"
state_dir.mkdir(mode=0o700)
provision = subprocess.run([candidate, "--p6-provision", str(state_dir)],
                           capture_output=True, text=True, timeout=10)
assert provision.returncode == 0, provision.stderr

bad = subprocess.run(["ros2", "launch", launch_file, "protocol_version:=5.0"],
                     capture_output=True, text=True, timeout=20)
(case_dir / "legacy_launch.log").write_text(bad.stdout + bad.stderr)
assert "only protocol_version=6.0-rc1 is supported" in bad.stdout + bad.stderr, (bad.returncode, bad.stdout, bad.stderr)
print("INSTALLED_LAUNCH_LEGACY_REJECTED version=5.0 cli_exit=", bad.returncode)

wrapper = case_dir / "isolated.launch.py"
launch_arguments = {"state_dir": str(state_dir), "local_ip": "127.0.0.1", "local_port": "32002",
                    "mcu_ip": "127.0.0.2", "mcu_port": "32001"}
wrapper.write_text('''from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap

def generate_launch_description():
    names = %r
    prefix = %r
    remaps = [SetRemap(src=name, dst=prefix + name) for name in names]
    included = IncludeLaunchDescription(PythonLaunchDescriptionSource(%r), launch_arguments=%r.items())
    return LaunchDescription([GroupAction([PushRosNamespace(prefix), *remaps, included])])
''' % (ALL_NAMES, PREFIX, launch_file, launch_arguments))
peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
server = SimulatedMCUServer(peer)
stop_peer = threading.Event()
thread = threading.Thread(target=lambda: server.run(stop=stop_peer, duration_s=60), daemon=True)
thread.start()
launch_log = (case_dir / "launch.log").open("w", encoding="utf-8")
reset = "import os,signal,sys; signal.signal(signal.SIGINT,signal.SIG_DFL); signal.signal(signal.SIGTERM,signal.SIG_DFL); os.execvp(sys.argv[1],sys.argv[1:])"
launch = subprocess.Popen([sys.executable, "-c", reset, "ros2", "launch", str(wrapper)],
                          stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_installed_launch_test")
sessions, motions = [], []
qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), sessions.append, qos)
node.create_subscription(P6MotionState, topic("/base/p6/v1/motion_state"), motions.append, qos)
client = node.create_client(P6Session, topic("/base/p6/v1/session"))
publisher = node.create_publisher(P6MotionIntent, topic("/base/p6/v1/motion_intent"), 1)

def until(predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            launch_log.flush()
            raise AssertionError("launch exited " + str(launch.returncode) + ": " + Path(launch_log.name).read_text()[-5000:])
        rclpy.spin_once(node, timeout_sec=.02)
        if predicate(): return
    launch_log.flush()
    raise AssertionError("timeout: sessions=" + repr([(m.state, m.reason, m.health_flags) for m in sessions[-8:]]) +
                         " launch=" + Path(launch_log.name).read_text()[-5000:])

try:
    until(lambda: client.service_is_ready() and publisher.get_subscription_count() > 0, 15)
    assert_namespace_graph(node)
    until(lambda: sessions and sessions[-1].state == P6SessionState.INACTIVE and sessions[-1].health_flags & 7 == 7)
    request = P6Session.Request()
    request.api_version = P6Session.Request.API_VERSION
    request.operation = P6Session.Request.ACQUIRE
    request.workflow_id = "washbot.phase1.manual.v1"
    future = client.call_async(request)
    until(future.done)
    opened = future.result()
    assert opened.status == P6Session.Response.OPENING and opened.handle
    until(lambda: sessions and sessions[-1].state == P6SessionState.ACTIVE)
    m = P6MotionIntent()
    m.api_version = P6MotionIntent.API_VERSION
    m.handle = opened.handle
    m.input_seq = 1
    m.direction = P6MotionIntent.FORWARD
    m.valid_ms = 250
    m.issued_monotonic_ns = time.monotonic_ns()
    publisher.publish(m)
    until(lambda: any(x.request_id != 0 for x in motions), 5)
    m.input_seq = 2
    m.direction = P6MotionIntent.STOP
    m.valid_ms = 0
    m.issued_monotonic_ns = 0
    publisher.publish(m)
    until(lambda: any(x.stop_request_id != 0 and x.stop_state == P6MotionState.STOP_CONFIRMED for x in motions), 5)
    print("INSTALLED_LAUNCH_RC1_PASS default_version=6.0-rc1 open_goal_stopped=PASS case_dir=", case_dir)
finally:
    cleanup_forced = False
    if launch.poll() is None:
        os.killpg(launch.pid, signal.SIGINT)
        try: launch.wait(timeout=10)
        except subprocess.TimeoutExpired:
            cleanup_forced = True
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait(timeout=5)
    stop_peer.set(); thread.join(timeout=3)
    node.destroy_node(); rclpy.shutdown(); launch_log.close()
    print("LAUNCH_CLEANUP", "forced=" + str(cleanup_forced), "exit=" + str(launch.returncode))
    assert not cleanup_forced, "launch process group did not stop on SIGINT"
