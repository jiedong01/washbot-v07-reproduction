from ..model import CheckResult, CheckStatus


def unavailable(name, reason="NOT_AVAILABLE: no ROS observation provider"):
    return CheckResult(name, CheckStatus.SKIP, reason)


def topic(snapshot, name, topic_name):
    if snapshot is None:
        return unavailable(name)
    observed = snapshot.get("topics", {}).get(topic_name)
    if observed is None:
        return CheckResult(name, CheckStatus.FAIL, "Required topic absent", {"topic": topic_name})
    if observed.get("publishers", 0) < 1:
        return CheckResult(name, CheckStatus.FAIL, "No publisher", observed)
    return CheckResult(name, CheckStatus.PASS, "Graph presence only; no freshness assertion", observed)


def sensor(snapshot, name, existing_checker_result=None):
    # Sensor interpretation stays with the existing typed checker, not duplicated here.
    if existing_checker_result is not None:
        if not isinstance(existing_checker_result, CheckResult):
            raise TypeError("Expected CheckResult; stdout PASS/READY is not a result")
        return existing_checker_result
    return unavailable(name, "NOT_AVAILABLE: existing sensor checker adapter not yet connected")


def tf(snapshot, edges):
    if snapshot is None or "tf_edges" not in snapshot:
        return unavailable("tf")
    missing = [edge for edge in edges if list(edge) not in snapshot["tf_edges"]]
    return CheckResult("tf", CheckStatus.FAIL if missing else CheckStatus.PASS, "Missing TF edges" if missing else "", {"required": edges, "missing": missing})


def nav2(snapshot, *, mode48=False):
    if snapshot is None:
        return unavailable("nav2")
    output = "/mode48/nav2/cmd_vel" if mode48 else "/cmd_vel_nav"
    expected = {"controller_server": output, "behavior_server": output}
    missing = [key for key in ("node_outputs", "lifecycle", "action_servers") if key not in snapshot]
    if missing:
        return CheckResult("nav2", CheckStatus.WARN, "Incomplete runtime observation", {"missing": missing, "expected_outputs": expected})
    wrong = {node: snapshot["node_outputs"].get(node) for node, target in expected.items() if snapshot["node_outputs"].get(node) != target}
    inactive = [node for node in expected if snapshot["lifecycle"].get(node) != "active"]
    no_actions = [action for action in ("/follow_path", "/spin", "/drive_on_heading") if action not in snapshot["action_servers"]]
    bad = bool(wrong or inactive or no_actions)
    if mode48 and not bad:
        existing = snapshot.get("mode48_existing_readiness")
        if not isinstance(existing, CheckResult):
            return CheckResult("nav2", CheckStatus.WARN, "Mode48 existing lifecycle/FollowSide/single-owner readiness adapter is not connected", {"expected_outputs": expected})
        if existing.status != CheckStatus.PASS:
            return CheckResult("nav2", existing.status, existing.reason, existing.observed)
    return CheckResult("nav2", CheckStatus.FAIL if bad else CheckStatus.PASS, "Runtime contract mismatch" if bad else "", {"expected_outputs": expected, "wrong_outputs": wrong, "inactive": inactive, "missing_actions": no_actions})


class RosGraphProvider:
    """Read-only ROS graph query; lifecycle/TF observations require adapters."""
    def snapshot(self):
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.node import Node
        except ImportError:
            return None
        context = Context()
        rclpy.init(context=context)
        node = Node("washbot_debug_graph_reader", context=context)
        try:
            rclpy.spin_once(node, timeout_sec=0.2)
            return {"topics": {name: {"topic": name, "publishers": node.count_publishers(name), "types": types} for name, types in node.get_topic_names_and_types()}, "nodes": node.get_node_names()}
        finally:
            node.destroy_node()
            context.shutdown()


def evaluate(names, snapshot=None, mode48=False):
    results = []
    for name in names:
        if name == "nav2":
            result = nav2(snapshot, mode48=mode48)
        elif name in {"lidar", "odom", "imu"}:
            # Graph-only presence is not enough to certify these sensor contracts.
            result = sensor(snapshot, name)
        elif name == "tf":
            result = tf(snapshot, [("odom", "base_link"), ("base_link", "rplidar_link")])
        elif name == "ros_graph":
            result = unavailable(name) if snapshot is None else CheckResult(name, CheckStatus.PASS, "Graph query succeeded; sensor safety not inferred", snapshot)
        else:
            result = unavailable(name, "NOT_AVAILABLE: runtime adapter not yet connected")
        results.append(result)
    return results
