"""ROS visualization of map-frame observations; truth has its own optional topic."""

import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

COLORS = {"valid": (0.16, 0.83, 0.48), "blocked": (0.97, 0.28, 0.21), "unknown": (1.0, 0.75, 0.11)}
HULL = (0.08, 0.68, 0.90)
REFERENCE = (0.56, 0.60, 0.62)


def render(doc, truth=False, *, tour=None):
    rows = []

    def marker(kind, color, z=0.10):
        m = Marker()
        m.header.frame_id = "map"
        m.ns = "vehicle_reference" if truth else "vehicle_perception"
        m.id = len(rows)
        m.type = kind
        m.pose.orientation.w = 1.0
        m.pose.position.z = z
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        rows.append(m)
        return m

    def line(xys, color, closed=False, width=0.035):
        m = marker(Marker.LINE_STRIP, color)
        m.scale.x = width
        m.points = [Point(x=float(x), y=float(y)) for x, y in xys + ([xys[0]] if closed else [])]

    def wheel(point):
        if point is None:
            return
        m = marker(Marker.SPHERE, REFERENCE, 0.14)
        m.pose.position.x, m.pose.position.y = point
        m.scale.x, m.scale.y, m.scale.z = 0.15, 0.15, 0.10

    clear = marker(Marker.LINE_STRIP, REFERENCE)
    clear.action = Marker.DELETEALL
    car = doc.get("vehicle")
    if car is not None:
        line(car["corners_m"], REFERENCE if truth else HULL, True, 0.065 if truth else 0.038)
        a = car["yaw_rad"]
        x, y = car["center_m"]
        dx, dy = 0.5 * car["length_m"] * math.cos(a), 0.5 * car["length_m"] * math.sin(a)
        line([[x - dx, y - dy], [x + dx, y + dy]], REFERENCE if truth else HULL)
        for pt in car["wheel_centers_m"] if truth else [w["position_m"] for w in car["wheels"]]:
            wheel(pt)
    for obj in doc.get("obstacles" if truth else "independent_obstacles", []):
        line(obj["corners_m"], REFERENCE if truth else (0.85, 0.38, 0.14), True, 0.02)
    for p in doc.get("workpoints", []):
        if p["target_pose"] is None:
            continue
        color = COLORS[p["status"]]
        line(p["footprint_m"], color, True)
        pose = p["target_pose"]
        m = marker(Marker.ARROW, color, 0.20)
        m.pose.position.x, m.pose.position.y = pose["x"], pose["y"]
        yaw = pose["yaw"]
        if doc.get("layout") and p["feature"] == "wheel":
            nx, ny = p["normal_m"]
            yaw = math.atan2(-ny, -nx)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = 0.40, 0.085, 0.10
        m = marker(Marker.TEXT_VIEW_FACING, color, 0.48)
        m.scale.z = 0.19
        m.pose.position.x, m.pose.position.y = pose["x"] + 0.08, pose["y"] + 0.08
        m.text = p["id"]
    if tour and tour["home_m"] is not None:
        plan = tour.get("active_path_m") or tour["initial_path_m"]
        for points, color, width in ((plan, (0.41, 0.39, 0.80), 0.032),
                                     (tour["trace_m"], (0.20, 0.48, 0.95), 0.048)):
            if len(points) > 1:
                line(points, color, width=width)
        x, y = tour["home_m"]
        color = (0.20, 0.48, 0.95)
        m = marker(Marker.CYLINDER, color, 0.08)
        m.pose.position.x, m.pose.position.y = x, y
        m.scale.x, m.scale.y, m.scale.z = 0.18, 0.18, 0.04
        m = marker(Marker.TEXT_VIEW_FACING, color, 0.48)
        m.pose.position.x, m.pose.position.y = x, y
        m.scale.z = 0.19
        m.text = "HOME"
    return MarkerArray(markers=rows)
