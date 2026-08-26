"""Tests for the odometry pose a sighting is anchored to."""
import numpy as np
import pytest

from uav_aruco import geometry
from uav_aruco.odom_source import PoseHistory


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def yaw(radians):
    return (0.0, 0.0, np.sin(radians / 2.0), np.cos(radians / 2.0))


def test_a_stamp_between_two_samples_is_interpolated():
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(10.1, (1.0, 2.0, 3.0), IDENTITY)
    position, _ = history.pose_at(10.04)
    assert position == pytest.approx([0.4, 0.8, 1.2])


def test_orientation_is_interpolated_along_the_short_arc():
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), yaw(0.0))
    history.add(10.1, (0.0, 0.0, 0.0), yaw(np.pi / 2))
    _, orientation = history.pose_at(10.05)
    assert geometry.angle_between(orientation, yaw(np.pi / 4)) < 1e-6


def test_an_exact_stamp_returns_that_sample_untouched():
    history = PoseHistory()
    history.add(10.0, (1.0, 1.0, 1.0), IDENTITY)
    history.add(10.1, (9.0, 9.0, 9.0), IDENTITY)
    position, _ = history.pose_at(10.0)
    assert position == pytest.approx([1.0, 1.0, 1.0])


def test_a_stamp_odometry_has_not_reached_yet_is_refused():
    """The sighting must wait, not be anchored to an extrapolated guess."""
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(10.1, (1.0, 0.0, 0.0), IDENTITY)
    assert history.pose_at(11.0) is None


def test_a_stamp_just_past_the_newest_sample_is_still_usable():
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(10.1, (1.0, 0.0, 0.0), IDENTITY)
    position, _ = history.pose_at(10.15, max_gap_seconds=0.2)
    assert position == pytest.approx([1.0, 0.0, 0.0])


def test_a_gap_wider_than_the_limit_is_refused():
    """Odometry dropped out across the sighting, so its pose is unknown."""
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(15.0, (5.0, 0.0, 0.0), IDENTITY)
    assert history.pose_at(12.5, max_gap_seconds=0.2) is None


def test_an_empty_history_has_no_pose():
    assert PoseHistory().pose_at(10.0) is None


def test_out_of_order_samples_are_dropped():
    """This link redelivers stale frames; one must not corrupt the ordering."""
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(10.2, (2.0, 0.0, 0.0), IDENTITY)
    history.add(10.1, (99.0, 0.0, 0.0), IDENTITY)
    assert len(history) == 2
    position, _ = history.pose_at(10.1)
    assert position == pytest.approx([1.0, 0.0, 0.0])


def test_the_history_stays_bounded():
    history = PoseHistory(capacity=10)
    for index in range(100):
        history.add(float(index), (float(index), 0.0, 0.0), IDENTITY)
    assert len(history) == 10
    assert history.oldest_stamp == 90.0
    assert history.newest_stamp == 99.0


def test_the_lost_odometry_pose_is_refused_not_raised():
    """rgbd_odometry runs with publish_null_when_lost, so a lost frame arrives
    as an all-zero pose. Raising on it killed the whole node."""
    history = PoseHistory()
    assert history.add(10.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)) is False
    assert len(history) == 0


def test_a_non_finite_sample_is_refused():
    history = PoseHistory()
    assert history.add(10.0, (float("nan"), 0.0, 0.0), IDENTITY) is False
    assert history.add(float("inf"), (0.0, 0.0, 0.0), IDENTITY) is False
    assert history.add(10.0, (0.0, 0.0, 0.0), (0.0, 0.0, float("nan"), 1.0)) is False
    assert len(history) == 0


def test_a_usable_sample_reports_that_it_was_kept():
    history = PoseHistory()
    assert history.add(10.0, (0.0, 0.0, 0.0), IDENTITY) is True


def test_clearing_forgets_everything():
    history = PoseHistory()
    history.add(10.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(10.1, (1.0, 0.0, 0.0), IDENTITY)
    history.clear()
    assert len(history) == 0
    assert history.pose_at(10.05) is None


def test_a_stamp_older_than_the_history_is_refused():
    """After a restart the history holds only the new space; a sighting from
    before it must not be anchored to the first sample of the new one."""
    history = PoseHistory()
    history.add(20.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(20.1, (1.0, 0.0, 0.0), IDENTITY)
    assert history.pose_at(19.95, max_gap_seconds=0.2) is None


def test_a_lagging_transform_is_dated_against_the_poses_actually_held():
    """From a logged run: TF read (+0.28,-1.15,-0.22) while the topic read
    (-0.14,+0.96,-0.19) -- 2.16 m apart. The TF value was not wrong, it was
    where the robot had been 1.5 s earlier."""
    history = PoseHistory()
    history.add(100.0, (0.28, -1.15, -0.22), IDENTITY)
    history.add(101.0, (0.10, -0.10, -0.20), IDENTITY)
    history.add(101.5, (-0.14, 0.96, -0.19), IDENTITY)
    stamp, distance = history.closest_to((0.28, -1.15, -0.22))
    assert distance < 0.01
    assert 101.5 - stamp == pytest.approx(1.5)


def test_a_value_the_robot_never_held_is_not_dated_to_a_near_one():
    history = PoseHistory()
    history.add(100.0, (0.0, 0.0, 0.0), IDENTITY)
    history.add(100.1, (0.1, 0.0, 0.0), IDENTITY)
    _, distance = history.closest_to((50.0, 50.0, 50.0))
    assert distance > 10.0


def test_an_empty_history_dates_nothing():
    assert PoseHistory().closest_to((0.0, 0.0, 0.0)) is None
