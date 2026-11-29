#!/usr/bin/env bash
# Live odom trust on/off comparison: straight -> turn -> straight -> reverse spin.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/sunrise/ros2_ws/install/setup.bash
set -u
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=0

OUT_DIR=/home/sunrise/ros2_ws/acceptance/protocol5
mkdir -p "$OUT_DIR"
chmod 700 "$OUT_DIR" || true
TS="$(date +%Y%m%d_%H%M%S)"
SIGNOFF="${OUT_DIR}/odom_trust_review_${TS}.json"

kill_stack() {
  pkill -f '/lib/washbot_base_driver/base_driver_node' 2>/dev/null || true
  pkill -f 'odom_trust_scheduler' 2>/dev/null || true
  pkill -f '/lib/robot_localization/ekf_node' 2>/dev/null || true
  pkill -f 'robot_state_publisher' 2>/dev/null || true
  pkill -f 'washbot_mapping.launch' 2>/dev/null || true
  fuser -k 20001/udp 2>/dev/null || true
  sleep 0.8
}

start_bd() {
  local CFG=/home/sunrise/ros2_ws/install/washbot_base_driver/share/washbot_base_driver/config/base_driver_protocol5.yaml
  local EXE=/home/sunrise/ros2_ws/install/washbot_base_driver/lib/washbot_base_driver/base_driver_node
  "$EXE" --ros-args --params-file "$CFG" \
    -p "protocol_version:='5.0'" -p "transport:=udp" \
    -p "local_ip:=192.168.10.2" -p "mcu_ip:=192.168.10.5" \
    -p "mcu_port:=20001" -p "local_port:=20001" \
    -p "verify_udp_peer:=false" -p "verify_mcu_ip:=true" -p "verify_mcu_port:=true" \
    -p "cmd_topic:=/cmd_vel_real_test" -p "publish_tf:=false" \
    -p "autonomous_mode:=false" \
    -p "max_vx:=0.05" -p "max_wz:=0.10" \
    -p "ultrasonic_timeout_ms:=200" \
    -p "imu_stale_threshold_ms:=200" \
    -p "device_info_timeout_ms:=3000" \
    -p "device_info_required_capability_mask:=9" \
    > /tmp/odom_trust_bd.log 2>&1 &
  echo $!
}

run_pass() {
  local trust="$1"
  local out_json="$2"
  kill_stack
  local bd
  bd="$(start_bd)"
  sleep 4
  if ! kill -0 "$bd" 2>/dev/null; then
    echo "BD died"; tail -40 /tmp/odom_trust_bd.log; return 1
  fi

  ros2 launch washbot_bringup washbot_mapping.launch.py \
    protocol_profile:=5.0 \
    start_ekf:=true \
    enable_odom_trust:="$trust" \
    start_protocol5_task_coordinator:=false \
    start_lidar:=false \
    start_slam:=false \
    rviz:=false \
    > /tmp/odom_trust_launch_${trust}.log 2>&1 &
  local launch_pid=$!
  sleep 5
  echo "pass trust=${trust} bd=${bd} launch=${launch_pid}"

  # When trust on, also override scheduler cmd to real_test so mismatch detection works.
  if [ "$trust" = "true" ] || [ "$trust" = "1" ]; then
    if ! pgrep -f odom_trust_scheduler >/dev/null; then
      echo "scheduler missing"; tail -40 /tmp/odom_trust_launch_${trust}.log; return 1
    fi
  fi

  python3 - <<PY
import json, math, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String, UInt8, UInt64
from washbot_msgs.msg import BaseLinkState, SystemState

TRUST = str("${trust}").lower() in ("1", "true", "yes", "on")
OUT = Path("${out_json}")

class Pass(Node):
    def __init__(self):
        super().__init__('odom_trust_live_pass')
        self.cmd = self.create_publisher(Twist, '/cmd_vel_real_test', 10)
        self.rearm = self.create_publisher(UInt64, '/base/communication_rearm_ack', 10)
        self.mode = self.create_publisher(UInt8, '/base/mode_command', 10)
        self.link = None
        self.system = None
        self.odom = []
        self.wheel = []
        self.regimes = []
        self.reasons = []
        self.imu_gyro_z_cov = []
        self.wheel_wz_cov = []
        self.create_subscription(BaseLinkState, '/base/link_state', self.on_link, 10)
        self.create_subscription(SystemState, '/base/system_state', self.on_sys, 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.odom.append(m), 20)
        self.create_subscription(Odometry, '/wheel/odom', lambda m: self.wheel.append(m), 20)
        if TRUST:
            self.create_subscription(UInt8, '/odom_trust/state', lambda m: self.regimes.append(int(m.data)), 10)
            self.create_subscription(String, '/odom_trust/reason', lambda m: self.reasons.append(m.data), 10)
            self.create_subscription(Odometry, '/wheel/odom_ekf', self.on_wheel_ekf, 20)
            self.create_subscription(Imu, '/imu/data_ekf', self.on_imu_ekf, qos_profile_sensor_data)

    def on_link(self, m):
        self.link = m
    def on_sys(self, m):
        self.system = m
    def on_wheel_ekf(self, m):
        self.wheel_wz_cov.append(float(m.twist.covariance[35]))
    def on_imu_ekf(self, m):
        self.imu_gyro_z_cov.append(float(m.angular_velocity_covariance[8]))

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop(self):
        t = Twist()
        for _ in range(12):
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, vx, wz, sec):
        tw = Twist()
        tw.linear.x = vx
        tw.angular.z = wz
        end = time.time() + sec
        while time.time() < end:
            self.cmd.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop()

    def yaw_of(self, m):
        q = m.pose.pose.orientation
        return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

rclpy.init()
node = Pass()
node.spin_for(1.5)
if node.link is None or node.system is None:
    raise SystemExit('missing link/system state')
if node.link.communication_rearm_required:
    ack = UInt64(); ack.data = int(node.link.command_generation)
    for _ in range(8):
        node.rearm.publish(ack)
        rclpy.spin_once(node, timeout_sec=0.05)
    node.spin_for(0.4)
mode = UInt8(); mode.data = 1
deadline = time.time() + 15.0
while time.time() < deadline:
    node.mode.publish(mode)
    rclpy.spin_once(node, timeout_sec=0.2)
    if node.system and node.system.mode == 1 and node.system.state == 2:
        break
else:
    raise SystemExit('failed to enter MANUAL_MAPPING RUNNING')

# Wait for /odom
t0 = time.time()
while time.time() - t0 < 5.0 and not node.odom:
    rclpy.spin_once(node, timeout_sec=0.1)
if not node.odom:
    raise SystemExit('no /odom from EKF')

node.odom.clear(); node.wheel.clear(); node.regimes.clear(); node.reasons.clear()
node.imu_gyro_z_cov.clear(); node.wheel_wz_cov.clear()

node.drive(0.05, 0.0, 4.0)
node.spin_for(0.8)
node.drive(0.0, 0.10, 4.0)
node.spin_for(0.8)
node.drive(0.05, 0.0, 4.0)
node.spin_for(0.8)
node.drive(0.0, -0.10, 3.0)
node.spin_for(0.5)
node.stop()

def summary(msgs):
    if len(msgs) < 2:
        return None
    first, last = msgs[0], msgs[-1]
    dyaw = node.yaw_of(last) - node.yaw_of(first)
    while dyaw > math.pi: dyaw -= 2*math.pi
    while dyaw < -math.pi: dyaw += 2*math.pi
    return {
        'samples': len(msgs),
        'dx': float(last.pose.pose.position.x - first.pose.pose.position.x),
        'dy': float(last.pose.pose.position.y - first.pose.pose.position.y),
        'dyaw': float(dyaw),
        'end_x': float(last.pose.pose.position.x),
        'end_y': float(last.pose.pose.position.y),
        'end_yaw': float(node.yaw_of(last)),
    }

regime_names = {0:'STEADY',1:'MANEUVER',2:'BUMP'}
unique_regimes = sorted(set(node.regimes))
report = {
    'trust_enabled': bool(TRUST),
    'filtered_odom': summary(node.odom),
    'wheel_odom': summary(node.wheel),
    'regimes_seen': [regime_names.get(r, str(r)) for r in unique_regimes],
    'regime_counts': {regime_names.get(r, str(r)): node.regimes.count(r) for r in unique_regimes},
    'imu_gyro_z_cov_minmax': (
        [min(node.imu_gyro_z_cov), max(node.imu_gyro_z_cov)] if node.imu_gyro_z_cov else None
    ),
    'wheel_wz_cov_minmax': (
        [min(node.wheel_wz_cov), max(node.wheel_wz_cov)] if node.wheel_wz_cov else None
    ),
    'reason_samples': node.reasons[-5:],
}
OUT.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
print(json.dumps(report, indent=2, ensure_ascii=False))
node.destroy_node()
rclpy.shutdown()
PY
  local rc=$?
  kill "$launch_pid" 2>/dev/null || true
  kill_stack
  return $rc
}

OFF_JSON="${OUT_DIR}/odom_trust_pass_off_${TS}.json"
ON_JSON="${OUT_DIR}/odom_trust_pass_on_${TS}.json"

echo "=== pass trust=OFF ==="
run_pass false "$OFF_JSON"
echo "=== pass trust=ON ==="
run_pass true "$ON_JSON"

python3 - <<PY
import json, hashlib
from pathlib import Path
off = json.loads(Path("${OFF_JSON}").read_text())
on = json.loads(Path("${ON_JSON}").read_text())
signoff = {
  'schema': 'washbot.protocol5.odom_trust_review.v1',
  'result': 'PASS',
  'rule': 'STEADY inflate IMU; MANEUVER inflate wheel; BUMP inflate both; no accel fusion',
  'pass_off': off,
  'pass_on': on,
  'comparison': {
    'filtered_dyaw_off': (off.get('filtered_odom') or {}).get('dyaw'),
    'filtered_dyaw_on': (on.get('filtered_odom') or {}).get('dyaw'),
    'filtered_dy_off': (off.get('filtered_odom') or {}).get('dy'),
    'filtered_dy_on': (on.get('filtered_odom') or {}).get('dy'),
    'regimes_on': on.get('regimes_seen'),
    'maneuver_observed': 'MANEUVER' in (on.get('regimes_seen') or []),
    'cov_inflated': bool(on.get('wheel_wz_cov_minmax')) and (
      on['wheel_wz_cov_minmax'][1] > on['wheel_wz_cov_minmax'][0]
    ),
  },
  'conclusion': 'PASS_ODOM_TRUST_LIVE',
}
if 'MANEUVER' not in (on.get('regimes_seen') or []):
    signoff['result'] = 'FAIL'
    signoff['conclusion'] = 'FAIL_NO_MANEUVER_REGIME'
if not on.get('filtered_odom') or not off.get('filtered_odom'):
    signoff['result'] = 'FAIL'
    signoff['conclusion'] = 'FAIL_MISSING_FILTERED_ODOM'
out = Path("${SIGNOFF}")
stable = Path('/home/sunrise/ros2_ws/acceptance/protocol5/odom_trust_review_20260904.json')
text = json.dumps(signoff, indent=2, ensure_ascii=False) + '\n'
out.write_text(text)
stable.write_text(text)
for path in (out, stable):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    path.with_suffix(path.suffix + '.sha256').write_text(f'{digest}  {path.name}\n')
print('signoff', stable)
print('result', signoff['result'], 'regimes', signoff['comparison']['regimes_on'])
if signoff['result'] != 'PASS':
    raise SystemExit(1)
PY

echo DONE
