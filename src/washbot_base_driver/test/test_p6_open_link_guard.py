"""Test OPEN confirmation ambiguity and fail-closed contrasts in isolation."""
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from washbot_msgs.msg import P6MotionIntent, P6SessionState
from washbot_msgs.srv import P6Session
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame

assert_isolated_environment()
candidate, result_dir, scenario = sys.argv[1:]
assert scenario in ("normal", "idle_timeout", "same_stamp_timeout", "fault", "blocked", "session_gone", "boot_change")
case_dir = tempfile.mkdtemp(prefix="open_guard_" + scenario + "_", dir=result_dir)
state_dir = os.path.join(case_dir, "allocator")
os.mkdir(state_dir, 0o700)
p = subprocess.run([candidate, "--p6-provision", state_dir], capture_output=True, text=True, timeout=10)
assert p.returncode == 0, p.stderr
peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
trace = {"ops": [], "injections": [], "errors": []}
old_stamp = [0]
injected_at = [-100]
hold_healthy_link = [True]
original_receive = peer.receive
def receive(raw, source, now):
    typ, _, body = decode_frame(raw, "host")
    if typ == 0x20:
        trace["ops"].append((body[30], struct.unpack_from("<I", body, 12)[0], now))
    return original_receive(raw, source, now)
peer.receive = receive
server = SimulatedMCUServer(peer)
original_send = server._send
did_inject = [False]

def packet(kind):
    now = peer.now_ms
    stamp = peer._stamp(now)
    boot = peer.boot_id
    high, active, state, flags, fault = peer.session_highwater, peer.session, 2, 7, 0
    if kind in ("normal", "idle_timeout"):
        high, active, state, flags = 0, 0, 1, 7
    elif kind == "same_stamp_timeout":
        stamp = old_stamp[0]
    elif kind == "fault":
        state, flags, fault = 3, 31, 1
    elif kind == "blocked":
        state, flags = 3, 15
    elif kind == "session_gone":
        active, state = 0, 1
    elif kind == "boot_change":
        boot, high, active, state = boot + 1, 0, 0, 1
    body = struct.pack("<QIIIBBBB", boot, stamp, high, active, state, flags, fault, 0)
    trace["injections"].append((kind, stamp, high, active, state, flags))
    return peer._encode(0x23, body)

def gated_send(packets):
    for raw in packets:
        typ, _, body = decode_frame(raw, "mcu")
        # Never allow the peer's healthy current LINK to release the guard.
        if (hold_healthy_link[0] and typ == 0x23 and body[20] == 2
                and struct.unpack_from("<I", body, 16)[0]):
            continue
        original_send([raw])
        if (not did_inject[0] and typ == 0x21 and body[18] == 0x20
                and body[19] == 1 and body[20] == 0):
            did_inject[0] = True
            original_send([packet(scenario)])
            injected_at[0] = peer.now_ms
    if (did_inject[0] and scenario in ("idle_timeout", "same_stamp_timeout", "blocked")
            and peer.now_ms - injected_at[0] >= 70 and peer.active):
        original_send([packet(scenario)])
        injected_at[0] = peer.now_ms

server._send = gated_send
stop = threading.Event()
def serve():
    try:
        server.run(stop=stop, duration_s=30)
    except BaseException as exc:
        trace["errors"].append(repr(exc))
thread = threading.Thread(target=serve, daemon=True)
thread.start()
log = open(os.path.join(case_dir, "owner.log"), "w", encoding="utf-8")
owner = subprocess.Popen([candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
    "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
    "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args()],
    stdout=log, stderr=subprocess.STDOUT)
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_open_guard_test")
states = []
qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), states.append, qos)
client = node.create_client(P6Session, topic("/base/p6/v1/session"))
pub = node.create_publisher(P6MotionIntent, topic("/base/p6/v1/motion_intent"), 1)

def until(pred, limit=4):
    end = time.monotonic() + limit
    while time.monotonic() < end:
        if owner.poll() is not None:
            raise AssertionError("owner exited " + open(log.name, encoding="utf-8").read())
        rclpy.spin_once(node, timeout_sec=0.01)
        if pred():
            return
    raise AssertionError("timeout scenario=" + scenario + " trace=" + repr(trace) +
                         " states=" + repr([(x.state, x.reason, x.health_flags) for x in states[-10:]]))

try:
    until(lambda: client.service_is_ready() and pub.get_subscription_count(), 10)
    until(lambda: states and states[-1].state == P6SessionState.INACTIVE
          and (states[-1].health_flags & 7) == 7, 5)
    old_stamp[0] = states[-1].mcu_stamp_ms
    trusted_rx_ns = states[-1].host_rx_monotonic_ns
    q = P6Session.Request()
    q.api_version = P6Session.Request.API_VERSION
    q.operation = P6Session.Request.ACQUIRE
    q.workflow_id = "washbot.phase1.manual.v1"
    future = client.call_async(q)
    until(future.done)
    response = future.result()
    assert response.status == P6Session.Response.OPENING and response.handle
    if scenario in ("normal", "idle_timeout", "same_stamp_timeout"):
        until(lambda: states and states[-1].reason.startswith("awaiting_current_link"), 2)
        assert states[-1].state == P6SessionState.OPENING and states[-1].health_flags == 0
        m = P6MotionIntent()
        m.api_version = P6MotionIntent.API_VERSION; m.handle = response.handle; m.input_seq = 1
        m.direction = P6MotionIntent.FORWARD; m.valid_ms = 200; m.issued_monotonic_ns = time.monotonic_ns()
        pub.publish(m)
    if scenario == "normal":
        until(lambda: states and states[-1].reason == "awaiting_current_link_release_required", 2)
        assert not any(op in (2, 3, 4) for op, _, _ in trace["ops"]), trace
        hold_healthy_link[0] = False
        until(lambda: states and states[-1].reason == "awaiting_release", 3)
        m.input_seq = 2; m.direction = P6MotionIntent.STOP; m.valid_ms = 0
        m.issued_monotonic_ns = 0; pub.publish(m)
        until(lambda: states and states[-1].reason == "active", 4)
        assert any(op == 5 for op, _, _ in trace["ops"]), trace
        assert not any(op in (2, 3, 4) for op, _, _ in trace["ops"]), trace
        m.input_seq = 3; m.direction = P6MotionIntent.FORWARD; m.valid_ms = 200
        m.issued_monotonic_ns = time.monotonic_ns(); pub.publish(m)
        until(lambda: any(op == 2 for op, _, _ in trace["ops"]), 3)
        print("OPEN_GUARD_PASS normal valid_LINK_release_new_press=YES")
        sys.exit(0)
    until(lambda: states and states[-1].state == P6SessionState.INVALIDATED, 3)
    elapsed_ms = (time.monotonic_ns() - trusted_rx_ns) / 1_000_000
    assert elapsed_ms < 1300, (scenario, elapsed_ms, trace)
    assert not any(op in (2, 3, 4) for op, _, _ in trace["ops"]), trace
    assert trace["injections"] and not trace["errors"], trace
    heartbeat_count = sum(op == 7 for op, _, _ in trace["ops"])
    end = time.monotonic() + 0.25
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    assert sum(op == 7 for op, _, _ in trace["ops"]) == heartbeat_count, trace
    print("OPEN_GUARD_PASS", scenario, "deadline_ms=%.1f" % elapsed_ms,
          "injections=", len(trace["injections"]), "no_goal_or_lease=YES no_heartbeat_after=YES")
finally:
    if owner.poll() is None:
        owner.send_signal(signal.SIGINT)
        try:
            owner.wait(timeout=5)
        except subprocess.TimeoutExpired:
            owner.kill(); owner.wait(timeout=5)
    stop.set(); thread.join(timeout=3); server.close()
    node.destroy_node(); rclpy.shutdown(); log.close()
