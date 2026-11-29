#!/usr/bin/env python3
"""Shared read-only Protocol 4.2 readiness and acceptance checker.

The checker never publishes Twist messages.  It samples BASE_STATE, wheel
odometry, diagnostics and optional mapping topics while the existing base
driver keeps sending zero-speed CMD_VEL frames.  ROS graph metadata is read
through rclpy APIs with retries; no human-readable ROS CLI output is parsed.
"""

import argparse
import json
import math
import pathlib
import sys
import time
from typing import Any, Callable, Dict, List, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from washbot_msgs.msg import BaseState


ODOM_INVALID = 1 << 16
BASIC_FAULT_MASK = (
    (1 << 3)
    | (1 << 7)
    | (1 << 8)
    | (1 << 9)
    | (1 << 10)
    | (1 << 11)
    | (1 << 12)
    | (1 << 13)
    | (1 << 20)
)

SPEED_TOPICS = (
    "/cmd_vel",
    "/cmd_vel_real_test",
    "/cmd_vel_teleop",
    "/cmd_vel_task",
    "/cmd_vel_nav",
    "/cmd_vel_selected",
    "/cmd_vel_final",
    "/cmd_vel_protocol41_test",
)

BLOCKED_NODE_BASENAMES = {
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "lifecycle_manager_navigation",
    "cmd_vel_arbiter",
    "velocity_smoother",
    "collision_monitor",
    "collision_monitor_node",
    "motion_gate",
    "workbay_mapping_manager",
}

PROFILE_DEFAULTS = {
    "base": ("ignore", "ignore", "ignore", "ignore"),
    "joint": ("present", "present", "absent", "absent"),
    "mapping-preflight": ("ignore", "ignore", "absent", "absent"),
    "ekf": ("present", "present", "present", "absent"),
    "mapping": ("present", "present", "present", "present"),
    "mode24": ("present", "present", "present", "present"),
}

ODOM_FINITE_FIELDS = (
    "x_m",
    "y_m",
    "z_m",
    "orientation_x",
    "orientation_y",
    "orientation_z",
    "orientation_w",
    "vx_m_s",
    "vy_m_s",
    "vz_m_s",
    "wx_rad_s",
    "wy_rad_s",
    "wz_rad_s",
)


def _forward_u32(previous: int, current: int) -> bool:
    delta = (current - previous) & 0xFFFFFFFF
    return 0 < delta <= 0x80000000


def _rate(
    count: int,
    first_time: Optional[float],
    last_time: Optional[float],
) -> float:
    if (
        count < 2
        or first_time is None
        or last_time is None
        or last_time <= first_time
    ):
        return 0.0
    return (count - 1) / (last_time - first_time)


def _integer(value: Any, default: int = -1) -> int:
    try:
        return int(str(value), 0)
    except (TypeError, ValueError):
        return default


def _node_fqn(name: str, namespace: str) -> str:
    namespace = namespace.rstrip("/")
    if not namespace:
        return f"/{name}"
    return f"{namespace}/{name}"


def _endpoint_nodes(endpoints: List[Any]) -> List[str]:
    return sorted(
        _node_fqn(endpoint.node_name, endpoint.node_namespace)
        for endpoint in endpoints
    )


def _odom_sample(message: Odometry) -> Dict[str, Any]:
    return {
        "received": time.monotonic(),
        "stamp_ns": (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        ),
        "frame_id": message.header.frame_id,
        "child_frame_id": message.child_frame_id,
        "x_m": float(message.pose.pose.position.x),
        "y_m": float(message.pose.pose.position.y),
        "z_m": float(message.pose.pose.position.z),
        "orientation_x": float(message.pose.pose.orientation.x),
        "orientation_y": float(message.pose.pose.orientation.y),
        "orientation_z": float(message.pose.pose.orientation.z),
        "orientation_w": float(message.pose.pose.orientation.w),
        "vx_m_s": float(message.twist.twist.linear.x),
        "vy_m_s": float(message.twist.twist.linear.y),
        "vz_m_s": float(message.twist.twist.linear.z),
        "wx_rad_s": float(message.twist.twist.angular.x),
        "wy_rad_s": float(message.twist.twist.angular.y),
        "wz_rad_s": float(message.twist.twist.angular.z),
    }


def _is_primary_protocol_status_name(name: str) -> bool:
    """True for washbot_base_driver/protocol4.2 or protocol5.0, not protocol5/imu."""

    prefix = "washbot_base_driver/protocol"
    if not name.startswith(prefix):
        return False
    return "/" not in name[len(prefix) :]


def merge_protocol_diagnostic_statuses(
    statuses: List[Any],
) -> Optional[Dict[str, str]]:
    """Merge Protocol 4.x/5.x statuses from one DiagnosticArray.

    Protocol 5 publishes multiple washbot_base_driver/protocol* entries in one
    array (base, imu, communication, ...). Evaluating only the last entry
    mistook IMU for the base driver and rejected healthy Protocol 5 links.
    """

    merged: Dict[str, str] = {}
    primary_level: Optional[str] = None
    primary_message: Optional[str] = None
    for status in statuses:
        name = getattr(status, "name", "")
        if not name.startswith("washbot_base_driver/protocol"):
            continue
        for item in getattr(status, "values", []):
            merged[item.key] = item.value
        if _is_primary_protocol_status_name(name):
            primary_level = str(status.level)
            primary_message = status.message
        elif primary_level is None:
            primary_level = str(status.level)
            primary_message = status.message
    if not merged:
        return None
    if primary_level is not None:
        merged["_level"] = primary_level
        merged["_message"] = primary_message or ""
    return merged


class Protocol42Check(Node):
    """Accumulate message and graph evidence for every Protocol 4.2 mode."""

    def __init__(self) -> None:
        super().__init__("protocol42_readiness_check")
        self.base: List[Dict[str, Any]] = []
        self.odom: List[Dict[str, Any]] = []
        self.scan: List[Dict[str, Any]] = []
        self.ekf_odom: List[Dict[str, Any]] = []
        self.diagnostics: List[Dict[str, str]] = []
        self.create_subscription(BaseState, "/base/state", self._base_callback, 50)
        self.create_subscription(Odometry, "/wheel/odom", self._odom_callback, 50)
        # /scan is BEST_EFFORT (sensor_data) from scan_fov_stitch / sllidar;
        # RELIABLE default QoS gets zero samples (incompatible RELIABILITY).
        self.create_subscription(
            LaserScan,
            "/scan",
            self._scan_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/odom", self._ekf_callback, 50)
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._diagnostic_callback,
            20,
        )

    def _base_callback(self, message: BaseState) -> None:
        self.base.append(
            {
                "received": time.monotonic(),
                "frame_seq": int(message.frame_seq),
                "boot_id": int(message.boot_id),
                "session_id_echo": int(message.session_id_echo),
                "cmd_seq_echo": int(message.cmd_seq_echo),
                "stamp_ms": int(message.stamp_ms),
                "x_m": float(message.x_mm) / 1000.0,
                "y_m": float(message.y_mm) / 1000.0,
                "yaw_rad": float(message.yaw_mrad) / 1000.0,
                "left_velocity_m_s": float(message.left_velocity_mm_s) / 1000.0,
                "right_velocity_m_s": float(message.right_velocity_mm_s) / 1000.0,
                "left_ticks": int(message.left_ticks),
                "right_ticks": int(message.right_ticks),
                "safety_state": int(message.safety_state),
                "status_flags": int(message.status_flags),
            }
        )

    def _odom_callback(self, message: Odometry) -> None:
        self.odom.append(_odom_sample(message))

    def _scan_callback(self, message: LaserScan) -> None:
        self.scan.append(
            {
                "received": time.monotonic(),
                "stamp_ns": (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                ),
                "frame_id": message.header.frame_id,
                "finite_ranges": sum(
                    math.isfinite(value) for value in message.ranges
                ),
            }
        )

    def _ekf_callback(self, message: Odometry) -> None:
        self.ekf_odom.append(_odom_sample(message))

    def _diagnostic_callback(self, message: DiagnosticArray) -> None:
        # Protocol 5: merge all protocol* statuses in one array (same as
        # protocol42_startup_check) so IMU/comm do not replace base fields.
        merged = merge_protocol_diagnostic_statuses(message.status)
        if merged is not None:
            self.diagnostics.append(merged)

    def graph_snapshot(self) -> Dict[str, Any]:
        """Query endpoint ownership through rclpy instead of ROS CLI text."""

        try:
            nodes = sorted(
                _node_fqn(name, namespace)
                for name, namespace in self.get_node_names_and_namespaces()
            )
            return {
                "error": "",
                "nodes": nodes,
                "wheel_publishers": _endpoint_nodes(
                    self.get_publishers_info_by_topic("/wheel/odom")
                ),
                "scan_publishers": _endpoint_nodes(
                    self.get_publishers_info_by_topic("/scan")
                ),
                "ekf_publishers": _endpoint_nodes(
                    self.get_publishers_info_by_topic("/odom")
                ),
                "map_publishers": _endpoint_nodes(
                    self.get_publishers_info_by_topic("/map")
                ),
                "cmd_subscriptions": _endpoint_nodes(
                    self.get_subscriptions_info_by_topic(
                        "/cmd_vel_real_test"
                    )
                ),
                "speed_publishers": {
                    topic: _endpoint_nodes(
                        self.get_publishers_info_by_topic(topic)
                    )
                    for topic in SPEED_TOPICS
                },
            }
        except Exception as error:  # rclpy graph backends use backend exceptions
            return {
                "error": f"{type(error).__name__}: {error}",
                "nodes": [],
                "wheel_publishers": [],
                "scan_publishers": [],
                "ekf_publishers": [],
                "map_publishers": [],
                "cmd_subscriptions": [],
                "speed_publishers": {},
            }


def retry_graph_snapshot(
    attempts: int,
    query: Callable[[], Dict[str, Any]],
    pause: Optional[Callable[[], None]] = None,
) -> Dict[str, Any]:
    """Retry graph discovery and retain the newest completed snapshot."""

    last_result: Dict[str, Any] = {
        "error": "ROS图查询未完成",
        "nodes": [],
        "wheel_publishers": [],
        "scan_publishers": [],
        "ekf_publishers": [],
        "map_publishers": [],
        "cmd_subscriptions": [],
        "speed_publishers": {},
    }
    last_success: Optional[Dict[str, Any]] = None
    for attempt in range(1, attempts + 1):
        result = query()
        result["attempts_used"] = attempt
        last_result = result
        if not result.get("error"):
            last_success = result
        if pause is not None and attempt < attempts:
            pause()
    return last_success if last_success is not None else last_result


def _expectations(args: argparse.Namespace) -> Dict[str, str]:
    defaults = PROFILE_DEFAULTS[args.profile]
    expectations = {
        "scan": defaults[0],
        "rsp": defaults[1],
        "ekf": defaults[2],
        "slam": defaults[3],
    }
    for name in expectations:
        override = getattr(args, f"expect_{name}")
        if override != "default":
            expectations[name] = override
    if args.require_scan and expectations["scan"] == "ignore":
        expectations["scan"] = "present"
    return expectations


def _append_unique(failures: List[str], reason: str) -> None:
    if reason not in failures:
        failures.append(reason)


def _validate_odom(
    failures: List[str],
    samples: List[Dict[str, Any]],
    topic: str,
    frame_id: str,
    child_frame_id: str,
) -> None:
    if not samples:
        _append_unique(
            failures,
            f"{topic}在指定时间内没有收到真实消息",
        )
        return
    if any(item["stamp_ns"] <= 0 for item in samples):
        _append_unique(failures, f"{topic}消息时间戳为零")
    if any(
        item["frame_id"] != frame_id
        or item["child_frame_id"] != child_frame_id
        for item in samples
    ):
        _append_unique(
            failures,
            f"{topic} frame不匹配，期望{frame_id} -> {child_frame_id}",
        )
    if any(
        not all(math.isfinite(item[field]) for field in ODOM_FINITE_FIELDS)
        for item in samples
    ):
        _append_unique(failures, f"{topic}位置、姿态或速度包含NaN/Inf")
    if any(
        current["stamp_ns"] <= previous["stamp_ns"]
        for previous, current in zip(samples, samples[1:])
    ):
        _append_unique(failures, f"{topic}时间戳没有持续递增")


def _validate_endpoint(
    failures: List[str],
    endpoints: List[str],
    state: str,
    expected_nodes: Any,
    label: str,
) -> None:
    if isinstance(expected_nodes, str):
        allowed = [expected_nodes]
    else:
        allowed = list(expected_nodes)
    if state == "ignore":
        return
    if state == "absent":
        if endpoints:
            _append_unique(
                failures,
                f"{label}应不存在，当前publisher={','.join(endpoints)}",
            )
        return
    if not endpoints:
        _append_unique(failures, f"{label} publisher数量为0")
    elif len(endpoints) != 1 or endpoints[0] not in allowed:
        _append_unique(
            failures,
            f"{label} publisher链不安全：{','.join(endpoints)}",
        )


def _evaluate_messages(
    node: Protocol42Check,
    args: argparse.Namespace,
    expectations: Dict[str, str],
) -> Dict[str, Any]:
    failures: List[str] = []
    warnings: List[str] = []
    base = node.base
    odom = node.odom
    scan = node.scan
    diagnostics = node.diagnostics

    if len(base) < args.minimum_base_samples:
        failures.append(
            f"/base/state在指定时间内没有收到连续真实消息："
            f"samples={len(base)}, need={args.minimum_base_samples}"
        )
    if len(odom) < args.minimum_odom_samples:
        failures.append(
            f"/wheel/odom在指定时间内没有收到连续真实消息："
            f"samples={len(odom)}, need={args.minimum_odom_samples}"
        )
    if expectations["scan"] == "present" and len(scan) < args.minimum_scan_samples:
        failures.append(
            f"/scan在指定时间内没有收到连续真实消息："
            f"samples={len(scan)}, need={args.minimum_scan_samples}"
        )

    if base:
        recent = base[-min(len(base), args.minimum_base_samples):]
        if any(item["status_flags"] & ODOM_INVALID for item in recent):
            failures.append("底盘里程计状态不是VALID：ODOM_INVALID")
        if any(item["status_flags"] & BASIC_FAULT_MASK for item in recent):
            failures.append("检测到底盘故障：驱动、编码器或急停故障位")
        if any(item["safety_state"] != 0 for item in recent):
            failures.append("检测到底盘故障：safety_state不是0")
        if any(item["boot_id"] == 0 for item in recent):
            failures.append("boot_id为0")
        if any(item["session_id_echo"] == 0 for item in recent):
            failures.append("session_id_echo为0")
        if len({item["boot_id"] for item in recent}) != 1:
            failures.append("采样期间boot_id发生变化")
        if any(
            not _forward_u32(previous["stamp_ms"], current["stamp_ms"])
            for previous, current in zip(base, base[1:])
        ):
            failures.append("BASE_STATE stamp_ms没有持续递增")
        if any(
            ((current["frame_seq"] - previous["frame_seq"]) & 0xFFFF)
            > 0x8000
            for previous, current in zip(base, base[1:])
        ):
            failures.append("BASE_STATE frame_seq发生倒退")
        if any(
            ((current["cmd_seq_echo"] - previous["cmd_seq_echo"]) & 0xFFFF)
            > 0x8000
            for previous, current in zip(recent, recent[1:])
        ):
            failures.append("cmd_seq_echo发生倒退")
        if any(
            not all(
                math.isfinite(item[field])
                for field in (
                    "x_m",
                    "y_m",
                    "yaw_rad",
                    "left_velocity_m_s",
                    "right_velocity_m_s",
                )
            )
            for item in base
        ):
            failures.append("/base/state包含NaN/Inf")

        if not args.record_only and len(base) >= 2:
            x_drift = max(item["x_m"] for item in base) - min(
                item["x_m"] for item in base
            )
            y_drift = max(item["y_m"] for item in base) - min(
                item["y_m"] for item in base
            )
            yaw_drift = max(item["yaw_rad"] for item in base) - min(
                item["yaw_rad"] for item in base
            )
            left_tick_drift = max(item["left_ticks"] for item in base) - min(
                item["left_ticks"] for item in base
            )
            right_tick_drift = max(item["right_ticks"] for item in base) - min(
                item["right_ticks"] for item in base
            )
            if max(x_drift, y_drift) > args.max_static_position_drift:
                failures.append("静止位置漂移超限")
            if yaw_drift > args.max_static_yaw_drift:
                failures.append("静止yaw漂移超限")
            if max(left_tick_drift, right_tick_drift) > args.max_static_tick_drift:
                failures.append("静止ticks漂移超限")

    _validate_odom(
        failures,
        odom,
        "/wheel/odom",
        args.expected_odom_frame,
        args.expected_base_frame,
    )

    if expectations["scan"] == "present" and scan:
        if any(item["stamp_ns"] <= 0 for item in scan):
            failures.append("/scan消息时间戳为零")
        if any(item["frame_id"] != args.expected_scan_frame for item in scan):
            failures.append(
                f"/scan frame不匹配，期望{args.expected_scan_frame}"
            )
        if max(item["finite_ranges"] for item in scan) == 0:
            failures.append("/scan没有有限距离数据")

    if expectations["ekf"] == "present":
        _validate_odom(
            failures,
            node.ekf_odom,
            "/odom",
            args.expected_odom_frame,
            args.expected_ekf_base_frame,
        )

    expected_protocol = getattr(args, "protocol_version", "4.2")
    if not diagnostics:
        failures.append("没有收到base_driver诊断")
    else:
        diagnostic = diagnostics[-1]
        if diagnostic.get("protocol_version") != expected_protocol:
            failures.append(
                f"base_driver诊断不是Protocol {expected_protocol}"
            )
        if diagnostic.get("transport_connected") != "true":
            failures.append("base_driver transport未连接")
        if diagnostic.get("session_ready") != "true":
            failures.append(
                f"Protocol {expected_protocol} session未就绪"
            )
        if diagnostic.get("odometry_state") != "VALID":
            failures.append(
                "底盘里程计状态不是VALID："
                f"{diagnostic.get('odometry_state', '<missing>')}"
            )
        if diagnostic.get("wheel_odom_valid") != "true":
            failures.append("wheel_odom_valid不是true")
        safety_state = _integer(diagnostic.get("safety_state"))
        status_flags = _integer(diagnostic.get("status_flags"))
        if safety_state != 0:
            failures.append(
                f"检测到底盘故障：safety_state={safety_state}"
            )
        active_faults = status_flags & BASIC_FAULT_MASK
        if active_faults:
            failures.append(
                f"检测到底盘故障：status_flags=0x{active_faults:x}"
            )
        if diagnostic.get("fault_latched") == "true":
            failures.append("检测到底盘故障：fault_latched=true")
        for counter in (
            "tx_failures",
            "parser_crc_errors",
            "parser_version_errors",
            "parser_length_errors",
            "invalid_datagrams",
            "invalid_payloads",
            "unexpected_udp_sources",
        ):
            if _integer(diagnostic.get(counter)) != 0:
                failures.append(
                    f"底盘诊断计数异常：{counter}="
                    f"{diagnostic.get(counter, '<missing>')}"
                )
        if len(diagnostics) < 2:
            failures.append("base_driver诊断样本不足，无法确认TX/RX持续更新")
        else:
            first_diagnostic = diagnostics[0]
            if _integer(diagnostic.get("tx_frames")) <= _integer(
                first_diagnostic.get("tx_frames")
            ):
                failures.append("base_driver零速CMD_VEL TX计数没有持续增加")
            if _integer(diagnostic.get("base_state_frames")) <= _integer(
                first_diagnostic.get("base_state_frames")
            ):
                failures.append("BASE_STATE RX计数没有持续增加")

    base_rate = _rate(
        len(base),
        base[0]["received"] if base else None,
        base[-1]["received"] if base else None,
    )
    odom_rate = _rate(
        len(odom),
        odom[0]["received"] if odom else None,
        odom[-1]["received"] if odom else None,
    )
    scan_rate = _rate(
        len(scan),
        scan[0]["received"] if scan else None,
        scan[-1]["received"] if scan else None,
    )
    ekf_rate = _rate(
        len(node.ekf_odom),
        node.ekf_odom[0]["received"] if node.ekf_odom else None,
        node.ekf_odom[-1]["received"] if node.ekf_odom else None,
    )
    if base and not args.minimum_rate <= base_rate <= args.maximum_rate:
        failures.append(f"/base/state频率{base_rate:.2f} Hz超出范围")
    if odom and not args.minimum_rate <= odom_rate <= args.maximum_rate:
        failures.append(f"/wheel/odom频率{odom_rate:.2f} Hz超出范围")
    if expectations["scan"] == "present" and scan and scan_rate <= 0.0:
        failures.append("/scan频率无法建立")
    if (
        expectations["ekf"] == "present"
        and node.ekf_odom
        and not args.minimum_rate <= ekf_rate <= args.maximum_rate
    ):
        failures.append(f"/odom频率{ekf_rate:.2f} Hz超出范围")

    if base and abs(base[-1]["left_velocity_m_s"]) > 0.02:
        warnings.append("最后左轮速度不接近0")
    if base and abs(base[-1]["right_velocity_m_s"]) > 0.02:
        warnings.append("最后右轮速度不接近0")

    return {
        "result": "FAIL",
        "profile": args.profile,
        "duration_s": args.duration,
        "record_only": args.record_only,
        "base_samples": len(base),
        "odom_samples": len(odom),
        "scan_samples": len(scan),
        "ekf_odom_samples": len(node.ekf_odom),
        "diagnostic_samples": len(diagnostics),
        "base_rate_hz": base_rate,
        "odom_rate_hz": odom_rate,
        "scan_rate_hz": scan_rate,
        "ekf_odom_rate_hz": ekf_rate,
        "first_base": base[0] if base else None,
        "last_base": base[-1] if base else None,
        "last_diagnostic": diagnostics[-1] if diagnostics else None,
        "failures": failures,
        "warnings": warnings,
    }


def _evaluate_graph(
    failures: List[str],
    graph: Dict[str, Any],
    expectations: Dict[str, str],
) -> None:
    graph_error = graph.get("error", "")
    if graph_error:
        _append_unique(failures, f"ROS图查询失败：{graph_error}")
        return

    nodes = graph["nodes"]
    duplicate_nodes = sorted({node for node in nodes if nodes.count(node) > 1})
    if duplicate_nodes:
        _append_unique(
            failures,
            "检测到重复ROS节点名：" + ",".join(duplicate_nodes),
        )
    if "/base_driver_node" not in nodes:
        _append_unique(failures, "base_driver节点未运行")

    blocked_nodes = sorted(
        node
        for node in nodes
        if node.rsplit("/", 1)[-1] in BLOCKED_NODE_BASENAMES
    )
    if blocked_nodes:
        _append_unique(
            failures,
            "检测到禁止的自动运动节点：" + ",".join(blocked_nodes),
        )

    wheel_publishers = graph["wheel_publishers"]
    if not wheel_publishers:
        _append_unique(failures, "/wheel/odom publisher数量为0")
    elif wheel_publishers != ["/base_driver_node"]:
        _append_unique(
            failures,
            "/wheel/odom publisher链不安全：" + ",".join(wheel_publishers),
        )

    subscriptions = graph["cmd_subscriptions"]
    if "/base_driver_node" not in subscriptions:
        _append_unique(failures, "base_driver没有订阅/cmd_vel_real_test")
    elif subscriptions != ["/base_driver_node"]:
        _append_unique(
            failures,
            "/cmd_vel_real_test订阅链不安全：" + ",".join(subscriptions),
        )

    speed_publishers = {
        topic: publishers
        for topic, publishers in graph["speed_publishers"].items()
        if publishers
    }
    if speed_publishers:
        rendered = "; ".join(
            f"{topic}={','.join(publishers)}"
            for topic, publishers in sorted(speed_publishers.items())
        )
        _append_unique(
            failures,
            "检测到速度publisher：" + rendered,
        )

    _validate_endpoint(
        failures,
        graph["scan_publishers"],
        expectations["scan"],
        # Mode 13: raw sllidar on /scan. Mapping/47: arrow FOV stitch on /scan.
        ("/sllidar_node", "/scan_fov_stitch"),
        "/scan",
    )
    _validate_endpoint(
        failures,
        graph["ekf_publishers"],
        expectations["ekf"],
        "/ekf_filter_node",
        "/odom",
    )
    _validate_endpoint(
        failures,
        graph["map_publishers"],
        expectations["slam"],
        "/slam_toolbox",
        "/map",
    )

    for key, node_name, label in (
        ("rsp", "/robot_state_publisher", "robot_state_publisher"),
        ("ekf", "/ekf_filter_node", "EKF"),
        ("slam", "/slam_toolbox", "SLAM"),
    ):
        state = expectations[key]
        if state == "present" and node_name not in nodes:
            _append_unique(failures, f"{label}节点已经退出")
        elif state == "absent" and node_name in nodes:
            _append_unique(failures, f"{label}节点不应在此阶段运行")


def evaluate_protocol42(
    node: Protocol42Check,
    args: argparse.Namespace,
    graph: Dict[str, Any],
) -> Dict[str, Any]:
    expectations = _expectations(args)
    report = _evaluate_messages(node, args, expectations)
    failures = list(report["failures"])
    _evaluate_graph(failures, graph, expectations)
    report["expectations"] = expectations
    report["graph"] = graph
    report["failures"] = failures
    report["result"] = "PASS" if not failures else "FAIL"
    return report


def safety_recovery_ready(base, odom, started, now):
    """Two seconds of NEW healthy BASE samples; never authorize stale snapshots."""
    healthy = []
    for item in base:
        if item["received"] < started:
            continue
        if item["safety_state"] or item["status_flags"] & (BASIC_FAULT_MASK | ODOM_INVALID):
            healthy = []
        else:
            healthy.append(item)
    return bool(
        len(healthy) >= 20 and odom
        and healthy[-1]["received"] - healthy[0]["received"] >= 2.0
        and now - healthy[-1]["received"] <= 0.2
        and odom[-1]["received"] >= started
        and now - odom[-1]["received"] <= 0.2
        and all(0.0 < b["received"] - a["received"] <= 0.2
                and _forward_u32(a["stamp_ms"], b["stamp_ms"])
                for a, b in zip(healthy, healthy[1:]))
        and len({(x["boot_id"], x["session_id_echo"]) for x in healthy}) == 1
    )


def recover_transient_safety(node, args, graph, report):
    only_safety = ["检测到底盘故障：safety_state不是0"]
    if args.safety_recovery_wait_sec <= 0 or report["failures"] != only_safety:
        return report
    initial = report
    started = time.monotonic()
    print("[安全恢复等待] 保持零速及现有组件；需连续2秒新鲜健康样本，最多等待 "
          f"{args.safety_recovery_wait_sec:g}s", flush=True)
    while rclpy.ok() and time.monotonic() - started < args.safety_recovery_wait_sec:
        rclpy.spin_once(node, timeout_sec=0.1)
        report = evaluate_protocol42(node, args, node.graph_snapshot())
        if report["failures"] and report["failures"] != only_safety:
            break
        if report["result"] == "PASS" and safety_recovery_ready(
                node.base, node.odom, started, time.monotonic()):
            break
    else:
        report["result"] = "FAIL"
        report["failures"] = list(report["failures"]) + ["安全恢复超时：未取得连续2秒新鲜健康样本"]
    report["safety_recovery"] = {
        "initial_failures": initial["failures"], "initial_last_base": initial["last_base"],
        "waited_s": time.monotonic() - started,
        "recovered": report["result"] == "PASS"}
    return report


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--profile",
        choices=tuple(PROFILE_DEFAULTS),
        default="base",
    )
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--safety-recovery-wait-sec", type=float, default=0.0)
    parser.add_argument("--graph-attempts", type=int, default=5)
    parser.add_argument("--graph-retry-period", type=float, default=0.4)
    parser.add_argument("--require-scan", action="store_true")
    parser.add_argument("--record-only", action="store_true")
    parser.add_argument("--output", default="")
    parser.add_argument("--minimum-base-samples", type=int, default=20)
    parser.add_argument("--minimum-odom-samples", type=int, default=20)
    parser.add_argument("--minimum-scan-samples", type=int, default=5)
    parser.add_argument("--minimum-rate", type=float, default=10.0)
    # Protocol 5 base/odom ~50 Hz; keep room above 4.x (~20 Hz) without
    # rejecting healthy Protocol 5 links (old default 40 Hz failed at ~52 Hz).
    parser.add_argument("--maximum-rate", type=float, default=60.0)
    parser.add_argument(
        "--protocol-version",
        default="4.2",
        help="Expected base_driver diagnostic protocol_version",
    )
    parser.add_argument("--max-static-position-drift", type=float, default=0.02)
    parser.add_argument("--max-static-yaw-drift", type=float, default=0.03)
    parser.add_argument("--max-static-tick-drift", type=int, default=20)
    parser.add_argument("--expected-odom-frame", default="odom")
    parser.add_argument("--expected-base-frame", default="base_link")
    parser.add_argument("--expected-ekf-base-frame", default="base_footprint")
    parser.add_argument("--expected-scan-frame", default="rplidar_link")
    for name in ("scan", "rsp", "ekf", "slam"):
        parser.add_argument(
            f"--expect-{name}",
            choices=("default", "ignore", "absent", "present"),
            default="default",
        )
    args = parser.parse_args()
    if not 0.0 <= args.safety_recovery_wait_sec <= 30.0:
        parser.error("--safety-recovery-wait-sec must be in [0, 30]")
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    if args.graph_attempts <= 0:
        parser.error("--graph-attempts must be positive")
    if args.graph_retry_period < 0.0:
        parser.error("--graph-retry-period must be non-negative")
    return args


def main() -> int:
    args = _parse_args()
    rclpy.init()
    node = Protocol42Check()
    deadline = time.monotonic() + args.duration

    def pause_for_discovery() -> None:
        pause_deadline = time.monotonic() + args.graph_retry_period
        while rclpy.ok() and time.monotonic() < pause_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        # Sample topics first (sensor QoS /scan needs stitch up), then audit graph
        # so late lidar/RSP/stitch are visible — early-only snapshot missed them.
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        graph = retry_graph_snapshot(
            args.graph_attempts,
            node.graph_snapshot,
            pause_for_discovery,
        )
        report = evaluate_protocol42(node, args, graph)
        report = recover_transient_safety(node, args, graph, report)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.output:
        output = pathlib.Path(args.output).expanduser()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered + "\n", encoding="utf-8")
        print(f"Saved Protocol 4.2 readiness record: {output}")
    if report["result"] == "PASS":
        if args.profile == "mode24":
            print("READY_FOR_SUPERVISED_INPUT")
        return 0
    for failure in report["failures"]:
        print(f"[拒绝] {failure}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
