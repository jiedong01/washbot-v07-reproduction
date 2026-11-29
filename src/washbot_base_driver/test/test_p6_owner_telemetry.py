"""Isolated P6 ROS wheel/IMU provenance, validity and epoch checks."""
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
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from washbot_msgs.msg import P6SessionState
from washbot_msgs.srv import P6Session
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.isolation.p6_ros_isolation import PREFIX, topic, remap_args, assert_namespace_graph
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame, validate_mcu_payload

assert_isolated_environment()
candidate, root, scenario = sys.argv[1:]
assert scenario in ("odom_epoch", "imu_epoch")
case_dir = tempfile.mkdtemp(prefix="telemetry_" + scenario + "_", dir=root)
state_dir = os.path.join(case_dir, "allocator"); os.mkdir(state_dir, 0o700)
p = subprocess.run([candidate, "--p6-provision", state_dir], capture_output=True, text=True, timeout=10)
assert p.returncode == 0, p.stderr
peer = P6Peer(mcu_addr=("127.0.0.2", 32001), host_addr=("127.0.0.1", 32002))
server = SimulatedMCUServer(peer)
normal_send = server._send
block_odom, block_imu = [False], [False]
def send_filtered(packets):
    chosen = []
    for p in packets:
        typ, _, _ = decode_frame(p, "mcu")
        if typ == 0x24 and block_odom[0]: continue
        if typ == 0x25 and block_imu[0]: continue
        chosen.append(p)
    normal_send(chosen)
server._send = send_filtered
stop = threading.Event(); errors = []
def serve():
    try: server.run(stop=stop, duration_s=30)
    except BaseException as exc: errors.append(repr(exc))
thread = threading.Thread(target=serve, daemon=True); thread.start()
log = open(os.path.join(case_dir, "owner.log"), "w", encoding="utf-8")
owner = subprocess.Popen([candidate, "--ros-args", "-p", "state_dir:=" + state_dir,
    "-p", "local_ip:=127.0.0.1", "-p", "local_port:=32002",
    "-p", "mcu_ip:=127.0.0.2", "-p", "mcu_port:=32001", *remap_args()],
    stdout=log, stderr=subprocess.STDOUT)
rclpy.init(args=["--ros-args", *remap_args()]); node = Node("p6_telemetry_test")
states, odoms, imus, mapping_imus, metadata = [], [], [], [], []
qos = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(P6SessionState, topic("/base/p6/v1/session_state"), states.append, qos)
node.create_subscription(Odometry, topic("/wheel/odom"), odoms.append, 30)
node.create_subscription(Imu, topic("/imu/data"), imus.append, 30)
node.create_subscription(Imu, topic("/base/p6/v1/mapping_imu"), mapping_imus.append, 30)
def diagnostic(msg):
    for status in msg.status:
        if status.name in ("washbot_p6/odom_metadata", "washbot_p6/imu_metadata"):
            metadata.append((status.name, {v.key: v.value for v in status.values}))
node.create_subscription(DiagnosticArray, topic("/base/p6/v1/diagnostics"), diagnostic, 100)
client = node.create_client(P6Session, topic("/base/p6/v1/session"))

def until(pred, timeout=4):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if owner.poll() is not None:
            raise AssertionError("owner exited: " + open(log.name, encoding="utf-8").read())
        rclpy.spin_once(node, timeout_sec=.01)
        if pred(): return
    raise AssertionError("timeout " + scenario + " states=" + repr([(x.state, x.reason) for x in states[-8:]]))
def spin_for(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.01)
def inject(typ, body):
    assert validate_mcu_payload(typ, body), (typ, body.hex())
    raw = peer._encode(typ, body)
    seq = struct.unpack_from("<H", raw, 4)[0]
    normal_send([raw])
    return seq
def meta(name, seq):
    return next((v for n, v in reversed(metadata)
                 if n == "washbot_p6/" + name and v.get("frame_seq") == str(seq)), None)

try:
    until(lambda: client.service_is_ready() and len(odoms) >= 2 and
          len(imus) >= 2 and len(mapping_imus) >= 2, 8)
    assert odoms[-1].header.frame_id == "odom" and odoms[-1].child_frame_id == "base_link"
    assert odoms[-1].pose.covariance[0] == 1_000_000.0
    assert imus[-1].orientation_covariance[0] != -1.0
    assert mapping_imus[-1].header.frame_id == "base_link"
    assert mapping_imus[-1].angular_velocity_covariance[0] != -1.0
    until(lambda: any(n.endswith("odom_metadata") for n, _ in metadata) and
          any(n.endswith("imu_metadata") for n, _ in metadata), 4)
    for _, v in metadata[-10:]:
        assert v["header_stamp"] == "host_ros_processing_time_not_sensor_sample"
        assert 0 < int(v["host_rx_monotonic_ns"]) <= time.monotonic_ns()
    assert any(n.endswith("imu_metadata") and v["calibration"] == "0"
               for n, v in metadata), "UNKNOWN calibration must remain UNKNOWN"

    # Partial odometry is reported as metadata, never as a complete ROS Odometry.
    block_odom[0] = True; spin_for(.10)
    before = len(odoms); stamp = peer._stamp(peer.now_ms + 1)
    body = struct.pack("<QIIiiihhHH", peer.boot_id, stamp, peer.odom_epoch,
                       123, -45, 200, 11, 22, 1, 0)
    seq_odom = inject(0x24, body)
    until(lambda: meta("odom_metadata", seq_odom) is not None, 3)
    spin_for(.08)
    assert len(odoms) == before and meta("odom_metadata", seq_odom)["valid_flags"] == "1"

    # Independent IMU components: no orientation, valid gyro and acceleration.
    block_imu[0] = True; spin_for(.10)
    before = len(imus)
    mapping_before = len(mapping_imus)
    stamp = peer._stamp(peer.now_ms + 1)
    body = struct.pack("<QIIIIiiiiiiiiiBBH", peer.boot_id, stamp, stamp, stamp, stamp,
                       0, 0, 0, 100, 200, 300, 1000, 2000, 9807, 0x03, 3, peer.imu_epoch)
    seq_imu = inject(0x25, body)
    until(lambda: meta("imu_metadata", seq_imu) is not None and
          len(imus) > before and len(mapping_imus) > mapping_before, 3)
    assert imus[-1].orientation_covariance[0] == -1.0
    assert imus[-1].angular_velocity_covariance[0] != -1.0
    assert imus[-1].linear_acceleration_covariance[0] != -1.0
    assert mapping_imus[-1].header.stamp == imus[-1].header.stamp
    assert mapping_imus[-1].orientation_covariance[0] == -1.0
    assert mapping_imus[-1].angular_velocity.z == imus[-1].angular_velocity.z == 0.3

    # A fresh state does not make an old gyro component fresh.
    before = len(imus)
    mapping_before = len(mapping_imus)
    stamp = peer._stamp(peer.now_ms + 2)
    body = struct.pack("<QIIIIiiiiiiiiiBBH", peer.boot_id, stamp, stamp,
                       (stamp - 300) & 0xffffffff, stamp, 0, 0, 0, 100, 200, 300,
                       1000, 2000, 9807, 0x4f, 3, peer.imu_epoch)
    seq_imu = inject(0x25, body)
    until(lambda: meta("imu_metadata", seq_imu) is not None and len(imus) > before, 3)
    assert imus[-1].angular_velocity_covariance[0] == -1.0
    assert imus[-1].orientation_covariance[0] != -1.0
    spin_for(.08)
    assert len(mapping_imus) == mapping_before, "published a stale gyro to mapping"
    assert imus[-1].linear_acceleration_covariance[0] != -1.0
    block_odom[0] = False; block_imu[0] = False
    until(lambda: states and states[-1].state == P6SessionState.INACTIVE and
          (states[-1].health_flags & 7) == 7, 5)
    q = P6Session.Request(); q.api_version = P6Session.Request.API_VERSION
    q.operation = P6Session.Request.ACQUIRE; q.workflow_id = "washbot.phase1.manual.v1"
    future = client.call_async(q); until(future.done)
    assert future.result().status == P6Session.Response.OPENING
    until(lambda: states and states[-1].state == P6SessionState.ACTIVE, 5)
    if scenario == "odom_epoch": peer.odom_epoch += 1
    else: peer.imu_epoch += 1
    until(lambda: states and states[-1].state == P6SessionState.INVALIDATED, 4)
    if scenario == "odom_epoch":
        until(lambda: any(n.endswith("odom_metadata") and v["continuity_latched_invalid"] == "true"
                          for n, v in metadata), 4)
        spin_for(.1); count = len(odoms); spin_for(.3)
        assert len(odoms) == count, "published across odom continuity change"
    else:
        until(lambda: any(n.endswith("imu_metadata") and v["reference_latched_invalid"] == "true"
                          for n, v in metadata), 4)
        spin_for(.1); index = len(imus); spin_for(.3)
        assert all(m.orientation_covariance[0] == -1.0 for m in imus[index:]), "published invalid orientation"
    mapping_before = len(mapping_imus)
    spin_for(.3)
    assert len(mapping_imus) == mapping_before, "published mapping IMU across an epoch change"
    assert not errors, errors
    print("TELEMETRY_PASS", scenario, "partial_validity_and_provenance=YES",
          "mapping_gyro_admission=YES", "case_dir=" + case_dir)
finally:
    if owner.poll() is None:
        owner.send_signal(signal.SIGINT)
        try: owner.wait(timeout=5)
        except subprocess.TimeoutExpired: owner.kill(); owner.wait(timeout=5)
    stop.set(); thread.join(timeout=3); server.close()
    node.destroy_node(); rclpy.shutdown(); log.close()
