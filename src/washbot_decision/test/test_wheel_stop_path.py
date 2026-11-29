"""Unit tests for pre-wash wheel-stop path conversion."""

from geometry_msgs.msg import Pose, PoseArray, Quaternion
from washbot_decision.wash_patrol_executor import path_from_pose_array, yaw_from_quaternion


def _pose(x, y, yaw):
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    half = 0.5 * float(yaw)
    pose.orientation = Quaternion(
        x=0.0, y=0.0, z=float(__import__('math').sin(half)), w=float(__import__('math').cos(half))
    )
    return pose


def test_path_from_pose_array_names_and_order():
    message = PoseArray()
    message.poses = [
        _pose(1.0, 2.0, 0.1),
        _pose(3.0, 4.0, 0.2),
        _pose(5.0, 6.0, 0.3),
        _pose(7.0, 8.0, 0.4),
    ]
    path = path_from_pose_array(message)
    assert len(path) == 4
    assert [item[0] for item in path] == [
        'wheel_FL', 'wheel_RL', 'wheel_RR', 'wheel_FR'
    ]
    assert path[0][1:] == (1.0, 2.0, yaw_from_quaternion(
        message.poses[0].orientation.x,
        message.poses[0].orientation.y,
        message.poses[0].orientation.z,
        message.poses[0].orientation.w,
    ))


def test_path_from_pose_array_empty():
    assert path_from_pose_array(PoseArray()) == []
