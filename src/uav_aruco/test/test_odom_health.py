"""Telling a visual-odometry hiccup apart from a restart.

Both arrive on the odometry topic and neither is a normal pose, but they mean
opposite things. From one logged run:

    Odometry lost! ... reset after next 9 ...      <- 3 episodes, 1-9 frames
    Odom: quality=0, std dev=0.000000m|0.000000    <- the all-zero pose
    ...
    Odometry automatically reset ...              <- ONCE
    Odom: quality=0, std dev=99.995000m|...       <- variance 9999
    CoreWrapper.cpp: Odometry is reset (identity pose or high variance
      (19998.000000) detected). Increment map id!

Treating every hiccup as a restart threw away runs that were about to confirm;
treating a restart as a hiccup would average two odometry spaces together.
"""
from uav_aruco.aruco_detector_node import _is_odom_restart, _is_usable_odom


IDENTITY = (0.0, 0.0, 0.0, 1.0)
ORIGIN = (0.0, 0.0, 0.0)


def covariance(variance):
    values = [0.0] * 36
    values[0] = variance
    return values


def test_the_all_zero_pose_of_a_lost_frame_is_not_a_pose():
    assert _is_usable_odom(ORIGIN, (0.0, 0.0, 0.0, 0.0)) is False


def test_a_lost_frame_is_not_a_restart():
    """std dev 0, not 99.995: odometry resumes exactly where it left off."""
    assert _is_odom_restart(covariance(0.0)) is False


def test_the_first_pose_of_a_new_space_is_a_restart():
    """std dev 99.995 m -> variance 9999, what rtabmap increments map id on."""
    assert _is_odom_restart(covariance(99.995 ** 2)) is True


def test_an_ordinary_pose_is_not_a_restart():
    """A logged healthy frame: std dev 0.004402 m."""
    assert _is_odom_restart(covariance(0.004402 ** 2)) is False
    assert _is_usable_odom((0.64, -0.48, -0.01), IDENTITY) is True


def test_a_missing_or_malformed_covariance_is_not_a_restart():
    assert _is_odom_restart([]) is False
    assert _is_odom_restart(None) is False
    assert _is_odom_restart(covariance(float("nan"))) is False


def test_the_restart_variance_can_repeat_so_only_the_transition_counts():
    """Acting on every high-variance pose would clear a history that has
    already been rebuilt in the new space."""
    stream = [0.001, 0.001, 99.995 ** 2, 99.995 ** 2, 0.001, 99.995 ** 2]
    was_restarting = False
    transitions = 0
    for variance in stream:
        restarting = _is_odom_restart(covariance(variance))
        if restarting and not was_restarting:
            transitions += 1
        was_restarting = restarting
    assert transitions == 2
