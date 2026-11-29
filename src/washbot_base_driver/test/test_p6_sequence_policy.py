"""ROS v1 consecutive input-sequence fail-closed tests against independent peer."""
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
from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState
from washbot_msgs.srv import P6Session
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame

assert_isolated_environment()
candidate, root, scenario = sys.argv[1:]
assert scenario in ("first_gap", "gap", "replay", "exhaustion", "stale_stop", "early_release", "delayed_release", "stop_values")
case_dir = tempfile.mkdtemp(prefix="sequence_" + scenario + "_", dir=root)
state_dir = os.path.join(case_dir, "allocator")
os.mkdir(state_dir, 0o700)
p = subprocess.run([candidate, "--p6-provision", state_dir], capture_output=True, text=True, timeout=10)
assert p.returncode == 0, p.stderr
peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
trace = {"ops": [], "events": [], "errors": []}
original_receive, original_advance = peer.receive, peer.advance
def receive(raw, source, now):
    typ, _, body = decode_frame(raw, "host")
    if typ == 0x20:
        trace["ops"].append((body[30], struct.unpack_from("<I", body, 12)[0], now))
    return original_receive(raw, source, now)
def advance(now):
    packets = original_advance(now)
    for raw in packets:
        typ, _, body = decode_frame(raw, "mcu")
        if typ == 0x22:
            trace["events"].append((body[32], struct.unpack_from("<I", body, 16)[0]))
    return packets
peer.receive, peer.advance = receive, advance
server = SimulatedMCUServer(peer)
hold_stopped, held_stopped = [False], []
original_send = server._send
def hold_stop_event(packets):
    output = []
    for raw in packets:
        typ, _, body = decode_frame(raw, "mcu")
        if hold_stopped[0] and typ == 0x22 and body[32] == 5:
            held_stopped.append(raw)
        else:
            output.append(raw)
    original_send(output)
server._send = hold_stop_event
stop = threading.Event()
def serve():
    try: server.run(stop=stop, duration_s=30)
    except BaseException as exc: trace["errors"].append(repr(exc))
thread = threading.Thread(target=serve, daemon=True); thread.start()
log = open(os.path.join(case_dir, "owner.log"), "w", encoding="utf-8")
owner = subprocess.Popen([candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
    "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
    "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args()],
    stdout=log, stderr=subprocess.STDOUT)
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_sequence_test")
states, motions = [], []
qos = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), states.append, qos)
node.create_subscription(P6MotionState, topic("/base/p6/v1/motion_state"), motions.append, qos)
client = node.create_client(P6Session, topic("/base/p6/v1/session"))
pub = node.create_publisher(P6MotionIntent, topic("/base/p6/v1/motion_intent"), 1)

def until(pred, timeout=4):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if owner.poll() is not None:
            raise AssertionError("owner exited: " + open(log.name, encoding="utf-8").read())
        rclpy.spin_once(node, timeout_sec=0.01)
        if pred(): return
    raise AssertionError("timeout " + scenario + " trace=" + repr(trace) +
                         " state=" + repr([(x.state, x.reason) for x in states[-8:]]))

def send(seq, direction, valid=250, issued=None):
    m = P6MotionIntent()
    m.api_version = P6MotionIntent.API_VERSION; m.handle = handle; m.input_seq = seq
    m.direction = direction; m.valid_ms = valid
    m.issued_monotonic_ns = time.monotonic_ns() if issued is None else issued
    pub.publish(m)
def stops(): return {r for op, r, _ in trace["ops"] if op == 5}
def goals(): return {r for op, r, _ in trace["ops"] if op in (2, 3)}
def matched_stop(previous):
    new = stops() - previous
    return bool(len(new) == 1 and motions and
                motions[-1].stop_request_id in new and
                motions[-1].stop_state == P6MotionState.STOP_CONFIRMED and
                any(kind == 5 and request in new for kind, request in trace["events"]))

try:
    until(lambda: client.service_is_ready() and pub.get_subscription_count(), 10)
    until(lambda: states and states[-1].state == P6SessionState.INACTIVE
          and (states[-1].health_flags & 7) == 7, 6)
    q = P6Session.Request()
    q.api_version = P6Session.Request.API_VERSION
    q.operation = P6Session.Request.ACQUIRE; q.workflow_id = "washbot.phase1.manual.v1"
    future = client.call_async(q); until(future.done)
    response = future.result(); handle = response.handle
    assert response.status == P6Session.Response.OPENING and handle
    until(lambda: states and states[-1].state == P6SessionState.ACTIVE
          and states[-1].reason == "active", 5)

    previous_stops = stops()
    if scenario == "stop_values":
        seq = 0
        for label in ("zero", "zero_clock", "stale", "future", "overflow"):
            seq += 1; previous_goals = goals()
            send(seq, P6MotionIntent.FORWARD)
            until(lambda: bool(goals() - previous_goals), 4)
            previous_stops = stops(); seq += 1
            now_ns = time.monotonic_ns()
            values = {"zero": (0, 0), "zero_clock": (0, 250),
                      "stale": (now_ns - 2_000_000_000, 100),
                      "future": (now_ns + 5_000_000_000, 250),
                      "overflow": ((1 << 64) - 1, 300)}
            issued, valid = values[label]
            send(seq, P6MotionIntent.STOP, valid=valid, issued=issued)
            until(lambda: matched_stop(previous_stops), 5)
            until(lambda: motions and motions[-1].phase == P6MotionState.PHASE_IDLE, 5)
        assert not trace["errors"], trace
        print("STOP_VALUES_ACTUAL_STOPPED_PASS zero_stale_future_overflow=YES case_dir=" + case_dir)
        raise SystemExit(0)
    if scenario in ("early_release", "delayed_release"):
        send(1, P6MotionIntent.FORWARD)
        until(lambda: bool(goals()), 4)
        hold_stopped[0] = True
        send(3, P6MotionIntent.FORWARD)  # sequence gap -> fault STOP
        until(lambda: bool(stops() - previous_stops) and bool(held_stopped), 4)
        before_confirmation = time.monotonic_ns()
        if scenario == "early_release":
            send(4, P6MotionIntent.STOP, valid=300, issued=before_confirmation)
            end = time.monotonic() + .08
            while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.01)
        hold_stopped[0] = False
        original_send(held_stopped[:])
        until(lambda: matched_stop(previous_stops), 5)
        if scenario == "delayed_release":
            until(lambda: states and states[-1].reason == "awaiting_release", 4)
            # This release was confirmed before STOPPED, although delivered
            # after it; the still-valid timestamp must not authorize recovery.
            send(4, P6MotionIntent.STOP, valid=300, issued=before_confirmation)
        end = time.monotonic() + .20
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.01)
        assert states[-1].reason != "active", (scenario + " unlocked after STOPPED", states[-1].reason)
        before = goals()
        until(lambda: states and states[-1].reason == "awaiting_release", 4)
        send(5, P6MotionIntent.STOP, valid=250)
        until(lambda: states and states[-1].reason == "active", 4)
        send(6, P6MotionIntent.FORWARD)
        until(lambda: bool(goals() - before), 4)
        assert not trace["errors"], trace
        print("SEQUENCE_RECOVERY_BARRIER_PASS", scenario, "case_dir=" + case_dir)
        raise SystemExit(0)
    if scenario in ("gap", "replay", "stale_stop"):
        send(1, P6MotionIntent.FORWARD)
        until(lambda: bool(goals()), 4)
        if scenario == "gap": send(3, P6MotionIntent.FORWARD)
        elif scenario == "replay": send(1, P6MotionIntent.FORWARD)
        else: send(0, P6MotionIntent.STOP, valid=0, issued=0)
    elif scenario == "first_gap":
        send(2, P6MotionIntent.FORWARD)
    else:
        send((1 << 64) - 1, P6MotionIntent.FORWARD)
    until(lambda: matched_stop(previous_stops), 5)
    if scenario in ("first_gap", "exhaustion"):
        assert not goals(), trace
    if scenario == "exhaustion":
        until(lambda: states and states[-1].reason == "sequence_exhausted_reacquire_required", 3)
        send(0, P6MotionIntent.STOP, valid=0, issued=0)
        send(1, P6MotionIntent.FORWARD)
        end = time.monotonic() + 0.35
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=0.01)
        assert not goals() and states[-1].reason == "sequence_exhausted_reacquire_required", trace
    elif scenario == "stale_stop":
        until(lambda: states and states[-1].reason == "active", 3)
        before = goals()
        send(2, P6MotionIntent.FORWARD)
        until(lambda: bool(goals() - before), 4)
    else:
        until(lambda: states and states[-1].reason == "awaiting_release", 3)
        release_seq = {"first_gap": 3, "gap": 4, "replay": 2}[scenario]
        # A STOP with no valid release timestamp still requests stopping, but
        # must never authorize the post-fault release/press transition.
        bad_release_cases = [
            (0, 0), (0, 250),
            (time.monotonic_ns() - 2_000_000_000, 200),
            (time.monotonic_ns() + 5_000_000_000, 250),
            ((1 << 64) - 1, 300), (time.monotonic_ns(), 0),
        ]
        for offset, (bad_issued, bad_valid) in enumerate(bad_release_cases):
            send(release_seq + offset, P6MotionIntent.STOP, valid=bad_valid, issued=bad_issued)
            end = time.monotonic() + 0.12
            while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=0.01)
            assert states[-1].reason != "active", ("invalid STOP unlocked fault", bad_issued, bad_valid)
        seq = release_seq + len(bad_release_cases)
        before = goals()
        send(seq, P6MotionIntent.FORWARD)
        end = time.monotonic() + 0.20
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=0.01)
        assert goals() == before, "held press escaped release latch"
        until(lambda: motions and motions[-1].stop_state == P6MotionState.STOP_CONFIRMED and
              states and states[-1].reason == "awaiting_release", 4)
        send(seq + 1, P6MotionIntent.STOP, valid=250)
        until(lambda: states and states[-1].reason == "active", 4)
        send(seq + 2, P6MotionIntent.FORWARD)
        until(lambda: bool(goals() - before), 4)
    assert not trace["errors"], trace
    print("SEQUENCE_POLICY_PASS", scenario, "matched_stop=YES")
finally:
    if owner.poll() is None:
        owner.send_signal(signal.SIGINT)
        try: owner.wait(timeout=5)
        except subprocess.TimeoutExpired: owner.kill(); owner.wait(timeout=5)
    stop.set(); thread.join(timeout=3); server.close()
    node.destroy_node(); rclpy.shutdown(); log.close()
