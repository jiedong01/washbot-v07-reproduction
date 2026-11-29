"""Bounded, loopback-only ROS/UDP owner integration against independent RC1 peer.

Run only via tools/washbot_sim/isolation/run_isolated.sh. The camera is a simulator stand-in, not phase 2.
"""
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState, P6DeviceResult
from washbot_msgs.srv import P6Session, P6DeviceSubmit

from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame

if not __debug__:
    raise RuntimeError("run without -O")
assert_isolated_environment()
candidate, result_dir = sys.argv[1:]
os.makedirs(result_dir, exist_ok=True)
case_dir = tempfile.mkdtemp(prefix="owner_ros_peer_", dir=result_dir)
state_dir = os.path.join(case_dir, "allocator")
os.mkdir(state_dir, 0o700)
golden = bytes.fromhex(
    "AA 55 06 23 01 00 18 00 08 07 06 05 04 03 02 01 08 E2 01 00 "
    "00 00 00 00 00 00 00 00 01 07 00 00 34 41"
)
kind, seq, payload = decode_frame(golden, "mcu")
assert (kind, seq, len(payload)) == (0x23, 1, 24)

provision = subprocess.run([candidate, "--p6-provision", state_dir], text=True,
                           capture_output=True, timeout=10)
assert provision.returncode == 0, (provision.returncode, provision.stdout, provision.stderr)
second = subprocess.run([candidate, "--p6-provision", state_dir], text=True,
                        capture_output=True, timeout=10)
assert second.returncode != 0, "repeat provisioning overwrote state"

peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
trace = {"control": [], "accepted": set(), "events": [], "camera": [],
         "dropped_goals": [], "peer_errors": [], "links": [], "responses": [], "forced_stale_link": [], "forced_same_stamp": [], "held_links": []}
block_goal_ack = [False]
hold_current_link = [True]
observed_link_stamp = [0]
original_receive, original_advance = peer.receive, peer.advance

def receive(raw, source, now):
    typ, _, body = decode_frame(raw, "host")
    if typ == 0x20:
        request = struct.unpack_from("<I", body, 12)[0]
        action, revision, target = struct.unpack_from("<IIi", body, 16)
        trace["control"].append((body[30], request, action, revision, target, now))
    elif typ == 0x16:
        trace["camera"].append((struct.unpack_from("<I", body, 12)[0], bytes(body[16:])))
    previous_highwater = peer.session_highwater
    packets = original_receive(raw, source, now)
    # Explicitly deliver a valid, pre-OPEN LINK after the accepted OPEN
    # RESPONSE. Its monotonic MCU stamp is newer than the prior periodic LINK;
    # A lower highwater could instead be a real rollback, so it is not health evidence.
    if typ == 0x20 and body[30] == 1 and peer.active:
        stamp = (peer._stamp(now) + 1) & 0xffffffff
        same_body = struct.pack("<QIIIBBBB", peer.boot_id, observed_link_stamp[0],
                                peer.session_highwater, peer.session, 2, 7, 0, 0)
        packets.append(peer._encode(0x23, same_body))
        trace["forced_same_stamp"].append(observed_link_stamp[0])
        stale_body = struct.pack("<QIIIBBBB", peer.boot_id, stamp, previous_highwater,
                                 0, 1, 7, 0, 0)
        packets.append(peer._encode(0x23, stale_body))
        trace["forced_stale_link"].append((stamp, previous_highwater))
    allowed = []
    for packet in packets:
        pkt_type, _, b = decode_frame(packet, "mcu")
        if pkt_type == 0x21 and b[18] == 0x20:
            trace["responses"].append((b[19], b[20], struct.unpack_from("<I", b, 12)[0], now))
        if pkt_type == 0x21 and b[18] == 0x20 and b[19] in (2, 3) and b[20] == 0:
            request = struct.unpack_from("<I", b, 12)[0]
            if block_goal_ack[0]:
                trace["dropped_goals"].append(request)
                continue
            trace["accepted"].add(request)
        allowed.append(packet)
    return allowed

def advance(now):
    packets = original_advance(now)
    for packet in packets:
        typ, _, body = decode_frame(packet, "mcu")
        if typ == 0x23:
            trace["links"].append((struct.unpack_from("<I", body, 8)[0],
                                   struct.unpack_from("<I", body, 16)[0], body[20], body[21]))
        if typ == 0x22:
            trace["events"].append((body[32], struct.unpack_from("<I", body, 16)[0]))
    return packets

peer.receive, peer.advance = receive, advance
server = SimulatedMCUServer(peer)
original_send = server._send
def gate_current_link(packets):
    allowed = []
    for packet in packets:
        typ, _, body = decode_frame(packet, "mcu")
        if typ == 0x23 and body[20] == 2 and hold_current_link[0]:
            trace["held_links"].append(struct.unpack_from("<I", body, 8)[0])
            continue
        allowed.append(packet)
    original_send(allowed)
server._send = gate_current_link
stop_peer = threading.Event()
def serve():
    try:
        server.run(stop=stop_peer, duration_s=90)
    except BaseException as exc:
        trace["peer_errors"].append(repr(exc))
thread = threading.Thread(target=serve, daemon=True)
thread.start()
owner_log = open(os.path.join(case_dir, "owner.log"), "w", encoding="utf-8")
owner = subprocess.Popen([
    candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
    "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
    "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args(),
], stdout=owner_log, stderr=subprocess.STDOUT)
rclpy.init(args=["--ros-args", *remap_args()])
node = Node("p6_owner_contract_test")
sessions, motions, device_results = [], [], []
qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), sessions.append, qos)
node.create_subscription(P6MotionState, topic("/base/p6/v1/motion_state"), motions.append, qos)
node.create_subscription(P6DeviceResult, topic("/base/p6/v1/device_result"), device_results.append, 20)
publisher = node.create_publisher(P6MotionIntent, topic("/base/p6/v1/motion_intent"), 1)
session_client = node.create_client(P6Session, topic("/base/p6/v1/session"))
device_client = node.create_client(P6DeviceSubmit, topic("/base/p6/v1/device_submit"))

def spin_for(seconds, renewal=None):
    deadline = time.monotonic() + seconds
    next_renewal = 0.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
        if renewal and time.monotonic() >= next_renewal:
            renewal()
            next_renewal = time.monotonic() + 0.07

def until(predicate, timeout=4.0, renewal=None):
    deadline = time.monotonic() + timeout
    next_renewal = 0.0
    while time.monotonic() < deadline:
        if owner.poll() is not None:
            raise AssertionError("owner exited: " + open(owner_log.name, encoding="utf-8").read()[-5000:])
        rclpy.spin_once(node, timeout_sec=0.01)
        if predicate():
            return
        if renewal and time.monotonic() >= next_renewal:
            renewal()
            next_renewal = time.monotonic() + 0.07
    raise AssertionError("timeout; trace=" + repr(trace) +
                         " sessions=" + repr([(m.state, m.handle, m.reason, m.health_flags)
                                               for m in sessions[-12:]]) +
                         " peer_active=" + repr((peer.active, peer.session)))

def call(client, request):
    future = client.call_async(request)
    until(future.done, 4)
    return future.result()

def sess_request(operation, workflow, handle=0, version=P6Session.Request.API_VERSION):
    q = P6Session.Request()
    q.api_version = version; q.operation = operation; q.workflow_id = workflow; q.handle = handle
    return call(session_client, q)

seq_no = 0
handle = 0
def send(direction, *, issued=None, duration=250, override_handle=None, override_seq=None):
    global seq_no
    if override_handle is None and override_seq is None:
        seq_no += 1
    m = P6MotionIntent()
    m.api_version = P6MotionIntent.API_VERSION
    m.handle = handle if override_handle is None else override_handle
    m.input_seq = seq_no if override_seq is None else override_seq
    m.direction = direction
    m.issued_monotonic_ns = time.monotonic_ns() if issued is None else issued
    m.valid_ms = duration
    publisher.publish(m)
    return m

def stops():
    return {request for op, request, *_ in trace["control"] if op == 5}
def goals():
    return [row for row in trace["control"] if row[0] in (2, 3)]
def stop_confirmed():
    return bool(motions and motions[-1].stop_state == P6MotionState.STOP_CONFIRMED)
def new_stop_confirmed(previous):
    new = stops() - previous
    return (len(new) == 1 and motions and motions[-1].stop_request_id in new
            and stop_confirmed() and any(kind == 5 and req in new for kind, req in trace["events"]))
def release_gate():
    until(lambda: sessions and sessions[-1].reason == "awaiting_release" and stop_confirmed(), 5)
    send(P6MotionIntent.STOP)  # fresh post-STOPPED release evidence
    until(lambda: sessions and sessions[-1].reason == "active" and motions and
          motions[-1].phase == P6MotionState.PHASE_IDLE, 5)

try:
    until(lambda: session_client.service_is_ready() and device_client.service_is_ready()
          and publisher.get_subscription_count() > 0, 12)
    if PREFIX: assert_namespace_graph(node)
    until(lambda: sessions and sessions[-1].state == P6SessionState.INACTIVE
          and (sessions[-1].health_flags & 7) == 7, 8)
    bad = sess_request(P6Session.Request.ACQUIRE, "untrusted.workflow")
    assert bad.status == P6Session.Response.REJECTED
    bad_version = sess_request(P6Session.Request.ACQUIRE, "washbot.phase2.camera.v1", version=2)
    assert bad_version.status == P6Session.Response.REJECTED
    observed_link_stamp[0] = sessions[-1].mcu_stamp_ms
    opened = sess_request(P6Session.Request.ACQUIRE, "washbot.phase2.camera.v1")
    assert opened.status == P6Session.Response.OPENING and opened.handle
    handle = opened.handle
    until(lambda: sessions and sessions[-1].reason == "awaiting_current_link", 2)
    assert sessions[-1].state == P6SessionState.OPENING and sessions[-1].health_flags == 0
    send(P6MotionIntent.FORWARD)
    until(lambda: sessions and sessions[-1].reason == "awaiting_current_link_release_required", 2)
    send(P6MotionIntent.FORWARD)
    assert not goals(), "GOAL sent before current LINK"
    hold_current_link[0] = False
    until(lambda: sessions and sessions[-1].reason == "awaiting_stop_confirmation_or_health", 3)
    send(P6MotionIntent.FORWARD)
    spin_for(0.08)
    assert not goals(), "held renewal bypassed required release"
    before_wait_stop = stops()
    send(P6MotionIntent.STOP, issued=0, duration=0)
    until(lambda: new_stop_confirmed(before_wait_stop), 5)
    until(lambda: sessions and sessions[-1].reason == "awaiting_release", 5)
    send(P6MotionIntent.STOP)  # post-confirmation fresh release
    until(lambda: sessions and sessions[-1].reason == "active" and
          motions and motions[-1].phase == P6MotionState.PHASE_IDLE, 5)
    spin_for(0.08)
    assert not goals(), "waiting input was replayed after release"
    assert trace["forced_stale_link"] and trace["forced_same_stamp"]
    print("OPEN_LINK_GATE suspect_idle_same_stamp=WAIT held_input=RELEASE_AND_REPRESS")
    busy = sess_request(P6Session.Request.ACQUIRE, "washbot.phase1.manual.v1")
    assert busy.status == P6Session.Response.BUSY
    bad_release = sess_request(P6Session.Request.RELEASE, "washbot.phase1.manual.v1", handle)
    assert bad_release.status == P6Session.Response.REJECTED

    duplicate = subprocess.run([
        candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
        "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32003",
        "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001",
    ], capture_output=True, text=True, timeout=10)
    assert duplicate.returncode != 0 and "lock" in duplicate.stderr.lower(), duplicate.stderr
    legacy = subprocess.run([candidate, "--ros-args", "-p", "protocol_version:='4.2'"],
                            capture_output=True, text=True, timeout=10)
    assert legacy.returncode != 0 and "6.0-rc1" in legacy.stderr, legacy.stderr

    device = P6DeviceSubmit.Request()
    device.api_version = P6DeviceSubmit.Request.API_VERSION
    device.handle = handle; device.expected_boot_id = opened.boot_id
    device.expected_session_id = opened.session_id; device.type = P6DeviceSubmit.Request.TYPE_CAMERA
    device.body = [1, 0, 0, 1]
    assert not call(device_client, device).queued
    device.body = [1, 0, 0, 0]; device.expected_boot_id += 1
    assert not call(device_client, device).queued
    device.expected_boot_id = opened.boot_id
    device.type = P6DeviceSubmit.Request.TYPE_SPRAY
    assert not call(device_client, device).queued
    device.type = P6DeviceSubmit.Request.TYPE_CAMERA
    submitted = call(device_client, device)
    assert submitted.queued and submitted.request_id
    until(lambda: any(x.request_id == submitted.request_id and x.stage == P6DeviceResult.MCU_RESPONSE
                      and x.result == P6DeviceResult.RESULT_ACCEPTED for x in device_results))
    assert any(req == submitted.request_id and body == b"\x01\x00\x00\x00" for req, body in trace["camera"])
    print("CAMERA_STAND_IN same_session=PASS bad_payload_identity_type=REJECTED")

    # Stale at publish: timestamp is captured, then producer pauses before publish.
    stale = time.monotonic_ns()
    spin_for(0.30)
    before, old_stops = len(goals()), stops()
    send(P6MotionIntent.FORWARD, issued=stale, duration=100)
    until(lambda: new_stop_confirmed(old_stops), 5)
    assert len(goals()) == before, "stale pre-publish input moved"
    release_gate()

    # Future and zero timestamps cause an interlocked STOP, never a GOAL.
    for issued in (time.monotonic_ns() + 5_000_000_000, 0):
        old_stops, before = stops(), len(goals())
        send(P6MotionIntent.FORWARD, issued=issued, duration=200)
        until(lambda: new_stop_confirmed(old_stops), 5)
        assert len(goals()) == before
        release_gate()

    # Put a fresh ROS intent in flight while owner cannot run, then resume after expiry.
    os.kill(owner.pid, signal.SIGSTOP)
    old_stops, before = stops(), len(goals())
    send(P6MotionIntent.FORWARD, duration=100)
    time.sleep(0.25)
    os.kill(owner.pid, signal.SIGCONT)
    until(lambda: new_stop_confirmed(old_stops), 5)
    assert len(goals()) == before, "owner queue extended expired input"
    release_gate()
    print("INPUT_EXPIRY prepublish_pause=PASS owner_pause=PASS future_zero=PASS")

    # Deliberately withhold accepted GOAL responses briefly. Queued != accepted.
    block_goal_ack[0] = True
    first_index = len(motions)
    renewal = lambda: send(P6MotionIntent.FORWARD)
    until(lambda: trace["dropped_goals"], 3, renewal=renewal)
    spin_for(0.10, renewal=renewal)
    first_req = trace["dropped_goals"][0]
    assert not any(m.request_id == first_req for m in motions[first_index:]), "queued request reported accepted"
    block_goal_ack[0] = False
    until(lambda: first_req in trace["accepted"], 3, renewal=renewal)
    until(lambda: any(m.request_id == first_req for m in motions[first_index:]), 3, renewal=renewal)
    old_stops = stops()
    send(P6MotionIntent.STOP, issued=0, duration=0, override_seq=0)
    until(lambda: new_stop_confirmed(old_stops), 5)

    # Repeated idle STOPs must not consume new control transactions.
    before_stops = stops()
    for _ in range(40):
        send(P6MotionIntent.STOP, issued=0, duration=0)
        spin_for(0.008)
    spin_for(0.2)
    assert stops() == before_stops, (before_stops, stops())

    # Stale handle cannot affect the active session even for STOP.
    before_stops, before_goals = stops(), len(goals())
    send(P6MotionIntent.STOP, issued=0, duration=0, override_handle=handle + 1)
    send(P6MotionIntent.FORWARD, override_handle=handle + 1)
    spin_for(0.25)
    assert stops() == before_stops and len(goals()) == before_goals

    for direction, expected_op, sign in (
        (P6MotionIntent.FORWARD, 2, 1), (P6MotionIntent.REVERSE, 2, -1),
        (P6MotionIntent.LEFT, 3, 1), (P6MotionIntent.RIGHT, 3, -1),
    ):
        start = len(goals())
        renewal = lambda d=direction: send(d)
        until(lambda: len(goals()) > start, 4, renewal=renewal)
        row = goals()[start]
        assert row[0] == expected_op and (1 if row[4] > 0 else -1) == sign, row
        until(lambda: row[1] in trace["accepted"], 4, renewal=renewal)
        old_stops = stops()
        send(P6MotionIntent.STOP, issued=0, duration=0, override_seq=0)
        until(lambda: new_stop_confirmed(old_stops), 5)
    print("MOTION four_directions=PASS accepted_not_queued=PASS zero_stale_stop=PASS idle_stop_dedup=PASS")

    queue_case = os.environ.get("P6_QUEUE_CASE", "")
    if queue_case:
        assert queue_case in ("same_direction", "overflow", "disconnect", "expired")
        start = len(goals())
        renewal = lambda: send(P6MotionIntent.FORWARD)
        until(lambda: len(goals()) > start, 4, renewal=renewal)
        active_req = goals()[start][1]
        until(lambda: active_req in trace["accepted"], 4, renewal=renewal)
        previous_stops = stops()
        if queue_case == "disconnect":
            node.destroy_publisher(publisher)
            until(lambda: new_stop_confirmed(previous_stops), 4)
        else:
            os.kill(owner.pid, signal.SIGSTOP)
            try:
                if queue_case == "expired":
                    send(P6MotionIntent.FORWARD, duration=100)
                    time.sleep(0.25)
                else:
                    send(P6MotionIntent.STOP, duration=0)
                    for _ in range(1 if queue_case == "same_direction" else 80):
                        send(P6MotionIntent.FORWARD, duration=300)
                    time.sleep(0.09)
            finally:
                os.kill(owner.pid, signal.SIGCONT)
            if queue_case == "expired":
                until(lambda: new_stop_confirmed(previous_stops), 4)
            else:
                until(lambda: bool(stops() - previous_stops), 0.5, renewal=renewal)
                until(lambda: new_stop_confirmed(previous_stops), 5, renewal=renewal)
                before_goals = set(row[1] for row in goals())
                spin_for(0.20, renewal=renewal)
                assert set(row[1] for row in goals()) == before_goals, "held renewal replayed after STOP"
                until(lambda: sessions and sessions[-1].reason == "awaiting_release", 3)
                send(P6MotionIntent.STOP)  # post-confirmation fresh release
                until(lambda: sessions and sessions[-1].reason == "active", 4)
                before_goals = set(row[1] for row in goals())
                until(lambda: bool(set(row[1] for row in goals()) - before_goals), 4, renewal=renewal)
        print("QUEUE_STOP_CASE_PASS", queue_case)

    # Valid golden LINK from a wrong source port, and a corrupt datagram from the
    # expected port, must not alter the active identity.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as wrong:
        wrong.bind(("127.0.0.2", 0))
        wrong.sendto(golden, ("127.0.0.1", 32002))
    corrupt = golden[:-1] + bytes([golden[-1] ^ 0x80])
    server.socket.sendto(corrupt, ("127.0.0.1", 32002))
    spin_for(0.35)
    assert sessions[-1].state == P6SessionState.ACTIVE and sessions[-1].handle == handle
    print("SOURCE_AND_CRC wrong_port=REJECTED corrupt=REJECTED golden_link=CHECKED")
    assert not trace["peer_errors"], trace["peer_errors"]
    print("P6_OWNER_ROS_PEER_PASS case_dir=" + case_dir)
finally:
    if owner.poll() is None:
        try:
            os.kill(owner.pid, signal.SIGCONT)
            owner.send_signal(signal.SIGINT)
            owner.wait(timeout=5)
        except subprocess.TimeoutExpired:
            owner.kill()
            owner.wait(timeout=5)
    stop_peer.set()
    thread.join(timeout=3)
    server.close()
    node.destroy_node()
    rclpy.shutdown()
    owner_log.close()
