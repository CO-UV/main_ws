"""Control-law tests driving a real PurePursuit node offline.

The node is constructed against a bare rclpy context: publishers and the TF
broadcaster are created but nothing is spun, so odom_cb can be called directly
and the commanded Twist captured.
"""
import math

import pytest
import rclpy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

from ugv_bringup.pure_pursuit import PurePursuit


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


@pytest.fixture
def follower():
    node = PurePursuit()
    node.sent = []
    node.cmd_pub.publish = node.sent.append
    node.tf_broadcaster.sendTransform = lambda *_: None
    yield node
    node.destroy_node()


def path_message(points):
    message = Path()
    for x, y in points:
        pose = PoseStamped()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        message.poses.append(pose)
    return message


def odometry(x, y, yaw=0.0):
    message = Odometry()
    message.pose.pose.position.x = float(x)
    message.pose.pose.position.y = float(y)
    message.pose.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(yaw / 2.0)
    return message


def drive(follower, x, y, yaw=0.0):
    follower.sent.clear()
    follower.odom_cb(odometry(x, y, yaw))
    return follower.sent[-1] if follower.sent else None


# -- path loading ----------------------------------------------------------


def test_path_is_loaded_and_progress_reset(follower):
    follower.path_cb(path_message([(0, 0), (5, 0)]))
    assert follower.path_xy == [(0.0, 0.0), (5.0, 0.0)]
    assert follower.nearest_index == 0
    assert follower.finished is False


def test_an_empty_path_is_ignored(follower):
    follower.path_cb(path_message([(0, 0), (5, 0)]))
    follower.path_cb(path_message([]))
    assert follower.path_xy == [(0.0, 0.0), (5.0, 0.0)]


def test_republishing_the_same_path_keeps_progress(follower):
    points = [(0, 0), (5, 0), (10, 0)]
    follower.path_cb(path_message(points))
    follower.nearest_index = 1
    follower.path_cb(path_message(points))
    assert follower.nearest_index == 1


def test_a_new_path_restarts_progress(follower):
    follower.path_cb(path_message([(0, 0), (5, 0)]))
    follower.nearest_index = 1
    follower.path_cb(path_message([(0, 0), (9, 9)]))
    assert follower.nearest_index == 0


# -- commanded motion ------------------------------------------------------


def test_no_command_before_a_path_arrives(follower):
    assert drive(follower, 0.0, 0.0) is None


def test_drives_forward_when_aligned_with_the_path(follower):
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    command = drive(follower, 0.0, 0.0, yaw=0.0)
    assert command.linear.x == pytest.approx(follower.max_linear)
    assert command.angular.z == pytest.approx(0.0, abs=1e-6)


def test_turns_in_place_when_the_target_is_well_off_heading(follower):
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    command = drive(follower, 0.0, 0.0, yaw=math.pi)
    assert command.linear.x == pytest.approx(0.0)
    assert abs(command.angular.z) == pytest.approx(follower.max_angular)


def test_keeps_creeping_forward_on_a_mild_heading_error(follower):
    """A wiggly path must never bring the robot to a standstill."""
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    command = drive(follower, 0.0, 0.0, yaw=0.5)
    floor = follower.max_linear * follower.min_speed_ratio
    assert floor <= command.linear.x < follower.max_linear
    assert command.angular.z < 0.0  # steer back towards the path


def test_angular_command_is_clamped(follower):
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    command = drive(follower, 0.0, 0.0, yaw=-math.pi / 2)
    assert abs(command.angular.z) <= follower.max_angular + 1e-9


def test_stops_inside_the_goal_tolerance(follower):
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    command = drive(follower, 10.0 - follower.goal_tolerance / 2, 0.0)
    assert command.linear.x == pytest.approx(0.0)
    assert command.angular.z == pytest.approx(0.0)
    assert follower.finished is True


def test_stays_stopped_once_the_goal_is_reached(follower):
    follower.path_cb(path_message([(0, 0), (10, 0)]))
    drive(follower, 10.0, 0.0)
    command = drive(follower, 10.0, 0.0)
    assert command.linear.x == pytest.approx(0.0)


def test_nearest_index_never_moves_backwards(follower):
    follower.path_cb(path_message([(0, 0), (2, 0), (4, 0), (6, 0), (8, 0)]))
    for x in (0.0, 3.0, 6.0):
        drive(follower, x, 0.0)
    advanced = follower.nearest_index
    assert advanced > 0
    # A path that doubles back past an earlier waypoint must not rewind the
    # pointer, or the robot would re-follow the leg it already drove.
    drive(follower, 0.0, 0.0)
    assert follower.nearest_index >= advanced


def test_steering_does_not_flip_sign_along_a_long_straight_segment(follower):
    """Regression for the target flip-flop on collapsed straight runs.

    Two waypoints 4 m apart used to make the target toggle between them as the
    robot crossed the lookahead radius, commanding a ~180 degree heading flip
    every callback.
    """
    follower.path_cb(path_message([(0, 0), (4, 0), (8, 0)]))
    for step in range(60):
        command = drive(follower, 0.1 * step, 0.0)
        assert abs(command.angular.z) < 0.1, f"heading flip at x={0.1 * step:.1f}"
        assert command.linear.x > 0.0
