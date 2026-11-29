#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Republish /wheel/odom and /imu/data with regime-scaled covariances for EKF."""

from __future__ import annotations

import argparse
import copy
import json
import threading
import queue
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String, UInt8

from .odom_trust import (
    OdomTrustScheduler,
    TrustConfig,
    TrustRegime,
    run_self_test,
    scale_diag,
)


# Twist covariance indices for vx / wz in nav_msgs/Odometry.
TWIST_VX = 0
TWIST_WZ = 35
# Angular-velocity diagonal indices in sensor_msgs/Imu.
GYRO_XX = 0
GYRO_YY = 4
GYRO_ZZ = 8

# Bounded latest-state transport, independent from downstream EKF history.
WHEEL_DEPTH = 5
IMU_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)


# Opt-in timestamp trace; the covariance and stamp policies are unchanged.
import os as _st_os
import time as _st_time

def _scheduler_trace(kind):
    def decorate(fn):
        def traced(self,message,info=None):
            if info is None:info=getattr(self._sync_local,'message_info',None)
            f=self._sync_trace_file
            if not f:return fn(self,message)
            mono=_st_time.monotonic_ns();cpu=_st_time.thread_time_ns()
            wall=self.get_clock().now().nanoseconds
            stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            self._sync_local.accepted=False
            try:return fn(self,message)
            finally:
                d=dict(kind=kind,enter_mono_ns=mono,wall_ns=wall,stamp=stamp,accepted=self._sync_local.accepted,
                       rmw_received_ns=_sync_info_value(info,'received_timestamp'),source_ns=_sync_info_value(info,'source_timestamp'),
                       end_mono_ns=_st_time.monotonic_ns(),cpu_ns=_st_time.thread_time_ns()-cpu)
                self._trace_queue.put(d)
        traced.__name__=fn.__name__
        return traced
    return decorate



from rclpy.executors import SingleThreadedExecutor as _SyncBaseExecutor, ExternalShutdownException

class _SyncExecutor(_SyncBaseExecutor):
    # Installed Humble discards take_message()[1]. Preserve only diagnostic
    # metadata; returning the same message leaves executor scheduling unchanged.
    def _take_subscription(self, sub):
        with sub.handle:
            result=sub.handle.take_message(sub.msg_type,sub.raw)
            if result is not None:
                owner=getattr(sub.callback,'__self__',None)
                if owner is not None:owner._sync_local.message_info=result[1]
                return result[0]
        return None

def _sync_info_value(info,key):
    return info.get(key,0) if isinstance(info,dict) else getattr(info,key,0)

class OdomTrustSchedulerNode(Node):
    """Bridge raw wheel/IMU measurements into EKF-facing trusted topics."""

    def __init__(self) -> None:
        super().__init__("odom_trust_scheduler")
        trace_dir=_st_os.environ.get('MODE48_SYNC_TRACE_DIR')
        self._sync_trace_file=open(_st_os.path.join(trace_dir,'scheduler-%s.jsonl'%_st_os.getpid()),'a',buffering=262144) if trace_dir else None
        self._sync_flush=_st_time.monotonic()
        self._sync_local=threading.local()
        self._input_lock=threading.Lock()
        self._trace_queue=queue.SimpleQueue()
        if self._sync_trace_file:
            self._trace_thread=threading.Thread(target=self._write_trace,daemon=True)
            self._trace_thread.start()
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("cmd_topic", "/cmd_vel_final")
        self.declare_parameter("wheel_odom_ekf_topic", "/wheel/odom_ekf")
        self.declare_parameter("imu_ekf_topic", "/imu/data_ekf")
        self.declare_parameter("state_topic", "/odom_trust/state")
        self.declare_parameter("reason_topic", "/odom_trust/reason")
        self.declare_parameter("wz_turn_enter", 0.05)
        self.declare_parameter("wz_turn_exit", 0.03)
        self.declare_parameter("vx_sign_flip_wz_eps", 0.02)
        self.declare_parameter("cmd_vx_error", 0.08)
        self.declare_parameter("cmd_wz_error", 0.08)
        self.declare_parameter("a_bump", 2.0)
        self.declare_parameter("jerk_xy", 15.0)
        self.declare_parameter("maneuver_hold_sec", 0.8)
        self.declare_parameter("bump_hold_sec", 0.4)
        self.declare_parameter("odom_maneuver_linear_scale", 4.0)
        self.declare_parameter("odom_maneuver_angular_scale", 10.0)
        self.declare_parameter("imu_steady_scale", 15.0)
        self.declare_parameter("bump_odom_scale", 20.0)
        self.declare_parameter("bump_imu_scale", 20.0)
        self.declare_parameter("gravity_m_s2", 9.81)

        cfg = TrustConfig(
            wz_turn_enter=float(self.get_parameter("wz_turn_enter").value),
            wz_turn_exit=float(self.get_parameter("wz_turn_exit").value),
            vx_sign_flip_wz_eps=float(
                self.get_parameter("vx_sign_flip_wz_eps").value
            ),
            cmd_vx_error=float(self.get_parameter("cmd_vx_error").value),
            cmd_wz_error=float(self.get_parameter("cmd_wz_error").value),
            a_bump=float(self.get_parameter("a_bump").value),
            jerk_xy=float(self.get_parameter("jerk_xy").value),
            maneuver_hold_sec=float(
                self.get_parameter("maneuver_hold_sec").value
            ),
            bump_hold_sec=float(self.get_parameter("bump_hold_sec").value),
            odom_maneuver_linear_scale=float(
                self.get_parameter("odom_maneuver_linear_scale").value
            ),
            odom_maneuver_angular_scale=float(
                self.get_parameter("odom_maneuver_angular_scale").value
            ),
            imu_steady_scale=float(
                self.get_parameter("imu_steady_scale").value
            ),
            bump_odom_scale=float(
                self.get_parameter("bump_odom_scale").value
            ),
            bump_imu_scale=float(self.get_parameter("bump_imu_scale").value),
            gravity_m_s2=float(self.get_parameter("gravity_m_s2").value),
        )
        self._scheduler = OdomTrustScheduler(cfg)
        self._cmd_vx = 0.0
        self._cmd_wz = 0.0
        self._have_cmd = False
        self._latest_imu: Optional[Imu] = None
        self._regime = TrustRegime.STEADY

        wheel_in = str(self.get_parameter("wheel_odom_topic").value)
        imu_in = str(self.get_parameter("imu_topic").value)
        cmd_in = str(self.get_parameter("cmd_topic").value)
        wheel_out = str(self.get_parameter("wheel_odom_ekf_topic").value)
        imu_out = str(self.get_parameter("imu_ekf_topic").value)
        state_topic = str(self.get_parameter("state_topic").value)
        reason_topic = str(self.get_parameter("reason_topic").value)
        for name in (wheel_in, imu_in, cmd_in, wheel_out, imu_out, state_topic, reason_topic):
            if not name.startswith("/"):
                raise ValueError(f"topic must be absolute: {name}")

        self._pub_odom = self.create_publisher(Odometry, wheel_out, WHEEL_DEPTH)
        self._pub_imu = self.create_publisher(Imu, imu_out, IMU_QOS)
        self._pub_state = self.create_publisher(UInt8, state_topic, 10)
        self._pub_reason = self.create_publisher(String, reason_topic, 10)

        self.create_subscription(Odometry, wheel_in, self._on_odom, WHEEL_DEPTH)
        self._imu_node=Node('odom_trust_imu',context=self.context,
            cli_args=['--ros-args','-r','__node:=odom_trust_imu'])
        self._imu_node.create_subscription(Imu, imu_in, self._on_imu, IMU_QOS)
        self._imu_executor=_SyncExecutor(context=self.context)
        self._imu_executor.add_node(self._imu_node)
        self._imu_stop=threading.Event()
        self._imu_thread=threading.Thread(target=self._run_imu,name='trust-imu',daemon=True)
        self._imu_thread.start()
        self.create_subscription(Twist, cmd_in, self._on_cmd, 20)
        self.get_logger().info(
            f"odom_trust_scheduler bridging {wheel_in}+{imu_in} "
            f"(cmd={cmd_in}) -> {wheel_out}+{imu_out}"
        )

    def _write_trace(self):
        while True:
            d=self._trace_queue.get()
            if d is None:
                self._sync_trace_file.flush()
                return
            self._sync_trace_file.write(json.dumps(d,separators=(',',':'))+'\n')
            now=_st_time.monotonic()
            if now-self._sync_flush>1:
                self._sync_trace_file.flush();self._sync_flush=now

    def _run_imu(self):
        try:
            while not self._imu_stop.is_set() and self.context.ok():
                self._imu_executor.spin_once(timeout_sec=.05)
        except ExternalShutdownException:
            pass

    def destroy_node(self):
        self._imu_stop.set()
        self._imu_executor.wake()
        self._imu_thread.join()
        self._imu_executor.shutdown()
        self._imu_node.destroy_node()
        if self._sync_trace_file:
            self._trace_queue.put(None)
            self._trace_thread.join()
            self._sync_trace_file.close()
        return super().destroy_node()

    def _input_fresh(self, message):
        stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        accepted=stamp>0 and -.02<=age<=.2
        self._sync_local.accepted=accepted
        return accepted

    def _on_cmd(self, message: Twist) -> None:
        self._cmd_vx = float(message.linear.x)
        self._cmd_wz = float(message.angular.z)
        self._have_cmd = True

    @_scheduler_trace('imu')
    def _on_imu(self, message: Imu) -> None:
        if not self._input_fresh(message):return
        with self._input_lock:
            self._latest_imu = message
            regime = self._regime
        # Republish IMU on every sample using the latest regime scales so EKF
        # keeps receiving gyro_z even between odom ticks.
        decision_scales = self._scheduler.scales_for(regime)
        out = copy.deepcopy(message)
        out.angular_velocity_covariance = scale_diag(
            message.angular_velocity_covariance,
            (GYRO_XX, GYRO_YY, GYRO_ZZ),
            decision_scales.imu_gyro,
        )
        self._pub_imu.publish(out)

    @_scheduler_trace('odom')
    def _on_odom(self, message: Odometry) -> None:
        if not self._input_fresh(message):return
        now = self.get_clock().now().nanoseconds * 1e-9
        vx = float(message.twist.twist.linear.x)
        wz = float(message.twist.twist.angular.z)
        ax = ay = az = None
        with self._input_lock:
            imu = self._latest_imu
        if imu is not None:
            ax = float(imu.linear_acceleration.x)
            ay = float(imu.linear_acceleration.y)
            az = float(imu.linear_acceleration.z)
        decision = self._scheduler.update(
            now,
            vx=vx,
            wz=wz,
            cmd_vx=self._cmd_vx if self._have_cmd else None,
            cmd_wz=self._cmd_wz if self._have_cmd else None,
            ax=ax,
            ay=ay,
            az=az,
        )
        with self._input_lock:
            self._regime = decision.regime

        out = copy.deepcopy(message)
        twist_cov = list(message.twist.covariance)
        twist_cov = scale_diag(
            twist_cov, (TWIST_VX,), decision.scales.odom_linear
        )
        twist_cov = scale_diag(
            twist_cov, (TWIST_WZ,), decision.scales.odom_angular
        )
        out.twist.covariance = twist_cov
        self._pub_odom.publish(out)

        state = UInt8()
        state.data = int(decision.regime)
        self._pub_state.publish(state)
        reason = String()
        reason.data = json.dumps(
            {
                "regime": decision.regime.name,
                "odom_linear_scale": decision.scales.odom_linear,
                "odom_angular_scale": decision.scales.odom_angular,
                "imu_gyro_scale": decision.scales.imu_gyro,
                "maneuver_reason": decision.maneuver_reason,
                "bump_reason": decision.bump_reason,
            },
            separators=(",", ":"),
        )
        self._pub_reason.publish(reason)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Odom/IMU trust scheduler")
    parser.add_argument("--self-test", action="store_true")
    args, ros_args = parser.parse_known_args(argv)
    if args.self_test:
        run_self_test()
        return 0
    rclpy.init(args=ros_args)
    node = OdomTrustSchedulerNode()
    try:
        rclpy.spin(node, executor=_SyncExecutor())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
