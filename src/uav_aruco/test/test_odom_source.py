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
