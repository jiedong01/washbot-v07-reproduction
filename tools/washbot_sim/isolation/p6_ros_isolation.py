"""Test-only explicit remapping of absolute P6 interfaces and ROS internals."""
import os
import time

PREFIX = os.environ.get("P6_TEST_PREFIX", "")
BUSINESS_TOPICS = (
    "/base/p6/v1/session_state", "/base/p6/v1/motion_intent",
    "/base/p6/v1/motion_state", "/base/p6/v1/device_state",
    "/base/p6/v1/device_result", "/base/p6/v1/diagnostics",
    "/wheel/odom", "/imu/data", "/base/p6/v1/mapping_imu",
)
BUSINESS_SERVICES = ("/base/p6/v1/session", "/base/p6/v1/device_submit")
INTERNAL_TOPICS = ("/rosout", "/parameter_events")
ALL_NAMES = BUSINESS_TOPICS + BUSINESS_SERVICES + INTERNAL_TOPICS
if PREFIX and (not PREFIX.startswith("/") or PREFIX.endswith("/") or "//" in PREFIX):
    raise RuntimeError("P6_TEST_PREFIX must be a canonical non-root ROS namespace")

def topic(name):
    return PREFIX + name if PREFIX else name

def remap_args():
    result = []
    if PREFIX:
        result += ["-r", "__ns:=" + PREFIX]
        for name in ALL_NAMES:
            result += ["-r", name + ":=" + topic(name)]
    return result

def assert_namespace_graph(node):
    if not PREFIX:
        raise AssertionError("final isolation test requires an explicit topic prefix")
    import rclpy
    end = time.monotonic() + 5
    pubs, subs, services, last_error = {}, {}, {}, ""
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.02)
        try:
            pubs = dict(node.get_publisher_names_and_types_by_node("base_driver_node", PREFIX))
            subs = dict(node.get_subscriber_names_and_types_by_node("base_driver_node", PREFIX))
            services = dict(node.get_service_names_and_types_by_node("base_driver_node", PREFIX))
        except Exception as exc:
            last_error = repr(exc)
            continue
        expected_pubs = set(map(topic, BUSINESS_TOPICS)) - {topic("/base/p6/v1/motion_intent")}
        if expected_pubs <= pubs.keys() and topic("/base/p6/v1/motion_intent") in subs and                 set(map(topic, BUSINESS_SERVICES)) <= services.keys():
            break
    else:
        raise AssertionError("namespaced owner graph incomplete: " +
                             repr((pubs, subs, services, last_error, node.get_node_names_and_namespaces())))
    topic_names = {name for name, _ in node.get_topic_names_and_types()}
    service_names = {name for name, _ in node.get_service_names_and_types()}
    forbidden = set(BUSINESS_TOPICS + BUSINESS_SERVICES + INTERNAL_TOPICS) | {
        "/cmd_vel", "/cmd_vel_dual_final", "/base/camera_command", "/base/mode_command",
        "/base/ultrasonic_state", "/diagnostics",
    }
    present = (topic_names | service_names) & forbidden
    assert not present, "root or legacy endpoints escaped test prefix: " + repr(sorted(present))
    assert all(name.startswith(PREFIX + "/") for name in services), services
    print("ROS_GRAPH_ISOLATION prefix=" + PREFIX +
          " owner_publishers=" + repr(sorted(pubs)) +
          " owner_subscribers=" + repr(sorted(subs)) +
          " owner_services=" + repr(sorted(services)) +
          " root_and_legacy_absent=YES")
