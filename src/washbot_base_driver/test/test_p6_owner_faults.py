"""ROS + independent simulated RC1 peer: fault and ordering cases."""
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
from diagnostic_msgs.msg import DiagnosticArray
from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState, P6DeviceResult
from washbot_msgs.srv import P6Session, P6DeviceSubmit
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame

assert_isolated_environment()
candidate, root, mode = sys.argv[1:]
assert mode in ("switch", "goal_reject", "stop_unconfirmed", "event_ack_loss",
                "event_before_response", "boot_change", "odom_epoch", "imu_epoch",
                "device_timeout", "release_reacquire", "long", "fault_ready", "fault_repeat_recovery", "queued_identity", "queued_revision")
case_dir = tempfile.mkdtemp(prefix="owner_fault_" + mode + "_", dir=root)
state_dir = os.path.join(case_dir, "allocator"); os.mkdir(state_dir, 0o700)
p = subprocess.run([candidate, "--p6-provision", state_dir], capture_output=True, text=True, timeout=10)
assert p.returncode == 0, p.stderr
peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
trace = {"controls": [], "events": [], "acks": [], "accepted": set(), "responses": [],
         "held_stop": [], "camera_dropped": [], "errors": []}
block_event_ack, hold_stop_reply, drop_camera = [False], [False], [False]
hold_goal_reply, dropped_goals, goal_revision = [False], [], {}
original_receive, original_advance = peer.receive, peer.advance

def receive(raw, source, now):
    typ, _, body = decode_frame(raw, "host")
    if typ == 0x20:
        request = struct.unpack_from("<I", body, 12)[0]
        action, revision, target = struct.unpack_from("<IIi", body, 16)
        trace["controls"].append((body[30], request, action, revision, target, now))
        if body[30] in (2, 3): goal_revision[request] = revision
    if typ == 0x21 and body[18] == 0x22:
        trace["acks"].append((struct.unpack_from("<I", body, 12)[0], now))
        if block_event_ack[0]: return []
    packets = original_receive(raw, source, now)
    output = []
    for packet in packets:
        t, _, b = decode_frame(packet, "mcu")
        if t == 0x21 and b[18] == 0x20:
            req = struct.unpack_from("<I", b, 12)[0]
            trace["responses"].append((b[19], b[20], req, now))
            if b[19] == 5 and hold_stop_reply[0]:
                trace["held_stop"].append(packet); continue
            if b[19] in (2, 3) and b[20] == 0:
                if hold_goal_reply[0] and (mode != "queued_revision" or goal_revision.get(req, 0) > 1):
                    dropped_goals.append(req); continue
                trace["accepted"].add(req)
        if t == 0x21 and b[18] == 0x16 and drop_camera[0]:
            trace["camera_dropped"].append(struct.unpack_from("<I", b, 12)[0]); continue
        output.append(packet)
    return output

def advance(now):
    packets = original_advance(now)
    for packet in packets:
        typ, _, body = decode_frame(packet, "mcu")
        if typ == 0x22:
            trace["events"].append((body[32], struct.unpack_from("<I", body, 16)[0],
                                     struct.unpack_from("<I", body, 12)[0], now))
    return packets
peer.receive, peer.advance = receive, advance
server = SimulatedMCUServer(peer); stop_peer = threading.Event()
def serve():
    try: server.run(stop=stop_peer, duration_s=60)
    except BaseException as exc: trace["errors"].append(repr(exc))
thread = threading.Thread(target=serve, daemon=True); thread.start()
log = open(os.path.join(case_dir, "owner.log"), "w", encoding="utf-8")
owner = subprocess.Popen([candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
    "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
    "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args()],
    stdout=log, stderr=subprocess.STDOUT)
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_owner_fault_test")
states, motions, results, diag = [], [], [], []
qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), states.append, qos)
node.create_subscription(P6MotionState, topic("/base/p6/v1/motion_state"), motions.append, qos)
node.create_subscription(P6DeviceResult, topic("/base/p6/v1/device_result"), results.append, 30)
def on_diag(msg):
    for status in msg.status:
        if status.name in ("washbot_p6/control_result", "washbot_p6/event"):
            diag.append((status.name, {v.key: v.value for v in status.values}))
node.create_subscription(DiagnosticArray, topic("/base/p6/v1/diagnostics"), on_diag, 100)
session_client = node.create_client(P6Session, topic("/base/p6/v1/session"))
device_client = node.create_client(P6DeviceSubmit, topic("/base/p6/v1/device_submit"))
pub = node.create_publisher(P6MotionIntent, topic("/base/p6/v1/motion_intent"), 1)
seq = 0; handle = 0

def until(pred, timeout=5, renewal=None):
    end, next_send = time.monotonic() + timeout, 0.0
    while time.monotonic() < end:
        if owner.poll() is not None:
            raise AssertionError("owner exited: " + open(log.name, encoding="utf-8").read()[-4000:])
        rclpy.spin_once(node, timeout_sec=0.01)
        if pred(): return
        if renewal and time.monotonic() >= next_send:
            renewal(); next_send = time.monotonic() + .07
    raise AssertionError("timeout " + mode + " trace=" + repr(trace) +
                         " state=" + repr([(x.state, x.reason) for x in states[-8:]]))
def spin_for(seconds, renewal=None):
    end, next_send = time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)
        if renewal and time.monotonic() >= next_send:
            renewal(); next_send = time.monotonic() + .07
def send(direction, old_stop=False, fresh_release=False):
    global seq
    if not old_stop: seq += 1
    m = P6MotionIntent()
    m.api_version = P6MotionIntent.API_VERSION; m.handle = handle; m.input_seq = 0 if old_stop else seq
    m.direction = direction
    m.valid_ms = 0 if direction == P6MotionIntent.STOP and not fresh_release else 250
    m.issued_monotonic_ns = 0 if direction == P6MotionIntent.STOP and not fresh_release else time.monotonic_ns()
    pub.publish(m)
def control(op): return [x for x in trace["controls"] if x[0] == op]
def go(direction=P6MotionIntent.FORWARD):
    start = len(control(2)) + len(control(3))
    renewal = lambda: send(direction)
    until(lambda: len(control(2)) + len(control(3)) > start, 4, renewal)
    rows = sorted(control(2) + control(3), key=lambda x: x[-1])
    request = rows[-1][1]
    until(lambda: request in trace["accepted"], 4, renewal)
    return request, renewal
def stop_request():
    old = {x[1] for x in control(5)}
    send(P6MotionIntent.STOP, old_stop=True)
    until(lambda: bool({x[1] for x in control(5)} - old), 4)
    return list({x[1] for x in control(5)} - old)[0]
def confirmed(req):
    return (motions and motions[-1].stop_request_id == req and
            motions[-1].stop_state == P6MotionState.STOP_CONFIRMED and
            any(kind == 5 and rid == req for kind, rid, _, _ in trace["events"]))
def diag_control(req, received):
    return any(name == "washbot_p6/control_result" and row.get("request_id") == str(req)
               and row.get("response_received") == received for name, row in diag)

try:
    until(lambda: session_client.service_is_ready() and device_client.service_is_ready()
          and pub.get_subscription_count(), 10)
    until(lambda: states and states[-1].state == P6SessionState.INACTIVE
          and (states[-1].health_flags & 7) == 7, 6)
    q = P6Session.Request(); q.api_version = P6Session.Request.API_VERSION
    q.operation = P6Session.Request.ACQUIRE; q.workflow_id = "washbot.phase2.camera.v1"
    future = session_client.call_async(q); until(future.done)
    opened = future.result(); handle = opened.handle
    assert opened.status == P6Session.Response.OPENING and handle
    until(lambda: states and states[-1].state == P6SessionState.ACTIVE and states[-1].reason == "active", 5)

    if mode == "release_reacquire":
        release = P6Session.Request(); release.api_version = P6Session.Request.API_VERSION
        release.operation = P6Session.Request.RELEASE; release.workflow_id = "washbot.phase2.camera.v1"
        release.handle = handle
        future = session_client.call_async(release); until(future.done)
        assert future.result().status == P6Session.Response.CLOSING
        until(lambda: states and states[-1].state == P6SessionState.CLOSING, 3)
        until(lambda: states and states[-1].state == P6SessionState.INACTIVE and
              states[-1].reason == "release_complete" and (states[-1].health_flags & 7) == 7, 5)
        closes = control(6)
        assert closes, trace
        stopped = [t for kind, _, _, t in trace["events"] if kind == 5]
        assert stopped and min(stopped) <= closes[0][-1], trace
        old_handle = handle
        q.handle = 0; q.operation = P6Session.Request.ACQUIRE
        future = session_client.call_async(q); until(future.done)
        again = future.result()
        assert again.status == P6Session.Response.OPENING and again.handle > old_handle
        assert again.session_id > opened.session_id
        handle = again.handle
        until(lambda: states and states[-1].state == P6SessionState.ACTIVE and
              states[-1].handle == handle, 5)
        before = len(control(2)) + len(control(3))
        old = P6MotionIntent(); old.api_version = P6MotionIntent.API_VERSION
        old.handle = old_handle; old.input_seq = 1; old.direction = P6MotionIntent.FORWARD
        old.valid_ms = 200; old.issued_monotonic_ns = time.monotonic_ns(); pub.publish(old)
        spin_for(.3)
        assert len(control(2)) + len(control(3)) == before, trace
        print("RELEASE_REACQUIRE handles=", old_handle, handle,
              "sessions=", opened.session_id, again.session_id)
    elif mode in ("fault_ready", "fault_repeat_recovery"):
        go()
        old_stops = {x[1] for x in control(5)}
        # Fresh sequence, but the motion input has an invalid zero clock.
        seq += 1
        bad = P6MotionIntent(); bad.api_version = P6MotionIntent.API_VERSION
        bad.handle = handle; bad.input_seq = seq; bad.direction = P6MotionIntent.FORWARD
        bad.valid_ms = 200; bad.issued_monotonic_ns = 0; pub.publish(bad)
        until(lambda: bool({x[1] for x in control(5)} - old_stops), 4)
        req = list({x[1] for x in control(5)} - old_stops)[0]
        until(lambda: confirmed(req) and motions[-1].phase in
              (P6MotionState.PHASE_FAULT, P6MotionState.PHASE_UNKNOWN), 5)
        spin_for(.2)
        assert states[-1].reason != "active", ("fault displayed ready", states[-1].reason, motions[-1].reason)
        if mode == "fault_repeat_recovery":
            until(lambda: states[-1].reason == "awaiting_release", 4)
            old_stops = {x[1] for x in control(5)}
            replay = P6MotionIntent(); replay.api_version = P6MotionIntent.API_VERSION
            replay.handle = handle; replay.input_seq = seq; replay.direction = P6MotionIntent.FORWARD
            replay.valid_ms = 250; replay.issued_monotonic_ns = time.monotonic_ns(); pub.publish(replay)
            until(lambda: bool({x[1] for x in control(5)} - old_stops), 4)
            new_stop = list({x[1] for x in control(5)} - old_stops)[0]
            until(lambda: confirmed(new_stop) and states[-1].reason == "awaiting_release", 5)
            send(P6MotionIntent.STOP, fresh_release=True)
            until(lambda: states[-1].reason == "active", 4)
            go()
    elif mode == "queued_revision":
        hold_goal_reply[0] = True
        first, renewal = go()
        until(lambda: motions and motions[-1].request_id == first, 4, renewal)
        until(lambda: bool(dropped_goals), 5, renewal)
        spin_for(.12, renewal)
        assert goal_revision[dropped_goals[0]] > 1
        assert motions[-1].request_id == 0, ("queued revision showed previous accepted revision", first, motions[-1])
    elif mode == "queued_identity":
        first, renewal = go()
        until(lambda: motions and motions[-1].request_id != 0, 4, renewal)
        old_stop = stop_request(); until(lambda: confirmed(old_stop), 5)
        old_goal = motions[-1].request_id
        assert old_goal != 0, motions[-1]
        hold_goal_reply[0] = True
        start = len(motions)
        renewal = lambda: send(P6MotionIntent.REVERSE)
        until(lambda: bool(dropped_goals), 4, renewal)
        spin_for(.18, renewal)
        assert motions[-1].request_id == 0, ("queued new action showed previous accepted goal", old_goal, motions[-1])
        assert not any(m.request_id in dropped_goals for m in motions[start:])
    elif mode == "device_timeout":
        drop_camera[0] = True
        d = P6DeviceSubmit.Request()
        d.api_version = P6DeviceSubmit.Request.API_VERSION; d.handle = handle
        d.expected_boot_id = opened.boot_id; d.expected_session_id = opened.session_id
        d.type = P6DeviceSubmit.Request.TYPE_CAMERA; d.body = [1, 0, 0, 0]
        future = device_client.call_async(d); until(future.done)
        submitted = future.result(); assert submitted.queued and submitted.request_id
        until(lambda: any(m.request_id == submitted.request_id and
                          m.stage == P6DeviceResult.LOCAL_TIMEOUT for m in results), 5)
        assert submitted.request_id in trace["camera_dropped"]
        assert not any(m.request_id == submitted.request_id and
                       m.stage == P6DeviceResult.MCU_RESPONSE for m in results)
        until(lambda: bool(control(5)), 3)
    elif mode == "goal_reject":
        peer.faults.motor_enabled = False
        send(P6MotionIntent.FORWARD)
        until(lambda: any(op == 2 and result != 0 for op, result, _, _ in trace["responses"]), 4)
        rejected = next(req for op, result, req, _ in trace["responses"] if op == 2 and result != 0)
        until(lambda: bool(control(5)), 4)
        assert rejected not in trace["accepted"]
        assert not any(m.request_id == rejected for m in motions)
    elif mode == "switch":
        _, renewal = go()
        before_stops = {x[1] for x in control(5)}
        left = lambda: send(P6MotionIntent.LEFT)
        until(lambda: bool({x[1] for x in control(5)} - before_stops), 4, left)
        stop_id = list({x[1] for x in control(5)} - before_stops)[0]
        until(lambda: bool(control(3)), 5, left)
        turn = control(3)[0]
        matching = [t for kind, rid, _, t in trace["events"] if kind == 5 and rid == stop_id]
        assert matching and min(matching) <= turn[-1], trace
    elif mode == "long":
        _, renewal = go(P6MotionIntent.LEFT)
        until(lambda: len(trace["accepted"]) > 32, 25, renewal)
        assert not any("overflow" in x.reason for x in states), trace
        print("LONG_PRESS_ACCEPTED_GOALS", len(trace["accepted"]))
    else:
        go()
        if mode in ("boot_change", "odom_epoch", "imu_epoch"):
            before = set(x[1] for x in control(2) + control(3))
            if mode == "boot_change": peer.boot_id += 1
            elif mode == "odom_epoch": peer.odom_epoch += 1
            else: peer.imu_epoch += 1
            until(lambda: states and states[-1].state == P6SessionState.INVALIDATED, 4)
            if mode == "boot_change":
                assert (states[-1].handle, states[-1].boot_id, states[-1].session_id) == (
                    opened.handle, opened.boot_id, opened.session_id), (
                        "invalidated identity mixed across boots",
                        (states[-1].handle, states[-1].boot_id, states[-1].session_id),
                        (opened.handle, opened.boot_id, opened.session_id))
            for _ in range(3):
                send(P6MotionIntent.FORWARD); spin_for(.08)
            assert set(x[1] for x in control(2) + control(3)) == before, trace
        else:
            if mode == "stop_unconfirmed": peer.faults.block_stop_evidence = True
            if mode == "event_ack_loss": block_event_ack[0] = True
            if mode == "event_before_response": hold_stop_reply[0] = True
            stop_id = stop_request()
            if mode == "stop_unconfirmed":
                until(lambda: any(kind == 6 and rid == stop_id for kind, rid, _, _ in trace["events"]), 6)
                until(lambda: motions and motions[-1].stop_request_id == stop_id and
                      motions[-1].stop_state == P6MotionState.STOP_UNCONFIRMED, 4)
                before = {x[1] for x in control(2) + control(3)}
                spin_for(.35, lambda: send(P6MotionIntent.FORWARD))
                assert {x[1] for x in control(2) + control(3)} == before, trace
            else:
                until(lambda: confirmed(stop_id), 5)
                if mode == "event_ack_loss":
                    event_id = next(eid for kind, rid, eid, _ in trace["events"] if kind == 5 and rid == stop_id)
                    until(lambda: sum(1 for kind, rid, eid, _ in trace["events"]
                                      if kind == 5 and rid == stop_id and eid == event_id) >= 2, 4)
                    until(lambda: sum(1 for eid, _ in trace["acks"] if eid == event_id) >= 2, 4)
                    block_event_ack[0] = False
                    until(lambda: event_id not in peer.events, 4)
                    assert sum(1 for name, v in diag if name == "washbot_p6/event" and
                               v.get("event_id") == str(event_id)) == 1, diag
                else:
                    until(lambda: diag_control(stop_id, "false") and trace["held_stop"], 3)
                    hold_stop_reply[0] = False
                    server.socket.sendto(trace["held_stop"][0], peer.host_addr)
                    until(lambda: diag_control(stop_id, "true"), 3)
    assert not trace["errors"], trace
    print("OWNER_FAULT_PASS", mode, "case_dir=" + case_dir)
finally:
    if owner.poll() is None:
        owner.send_signal(signal.SIGINT)
        try: owner.wait(timeout=5)
        except subprocess.TimeoutExpired: owner.kill(); owner.wait(timeout=5)
    stop_peer.set(); thread.join(timeout=3); server.close()
    node.destroy_node(); rclpy.shutdown(); log.close()
