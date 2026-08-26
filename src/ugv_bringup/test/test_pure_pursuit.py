import math
from types import SimpleNamespace

import pytest

from ugv_bringup.pure_pursuit import (
    PurePursuit,
    normalize_angle,
    yaw_from_quaternion,
)


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def follower(path, nearest_index=0, lookahead=0.5):
    """Stand-in carrying only what find_lookahead_target reads."""
    return SimpleNamespace(
        path_xy=list(path), nearest_index=nearest_index, lookahead=lookahead
    )


def lookahead_target(path, robot, nearest_index=0, lookahead=0.5):
    return PurePursuit.find_lookahead_target(
        follower(path, nearest_index, lookahead), robot[0], robot[1]
    )


# -- pure helpers ----------------------------------------------------------


@pytest.mark.parametrize("yaw", [0.0, 0.5, -1.2, 3.0, -3.0])
def test_yaw_from_quaternion_round_trips(yaw):
    assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_yaw_from_quaternion_ignores_roll_and_pitch_free_case():
    # A pure yaw quaternion must not pick up a spurious sign.
    assert yaw_from_quaternion(0.0, 0.0, 1.0, 0.0) == pytest.approx(math.pi)


@pytest.mark.parametrize(
    "angle, expected",
    [
        (0.0, 0.0),
        (math.pi / 2, math.pi / 2),
        (2 * math.pi + 0.3, 0.3),
        (-2 * math.pi - 0.3, -0.3),
        (7.0, 7.0 - 2 * math.pi),
    ],
)
def test_normalize_angle_folds_into_one_turn(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


@pytest.mark.parametrize("angle", [3 * math.pi, -3 * math.pi, math.pi, -math.pi])
def test_normalize_angle_keeps_the_half_turn_equivalent(angle):
    # +pi and -pi are the same heading; only the equivalence is guaranteed.
    result = normalize_angle(angle)
    assert abs(result) == pytest.approx(math.pi)
    assert math.cos(result) == pytest.approx(math.cos(angle))
    assert math.sin(result) == pytest.approx(math.sin(angle), abs=1e-9)


def test_normalize_angle_output_is_always_within_pi():
    for step in range(-40, 41):
        assert abs(normalize_angle(step * 0.7)) <= math.pi + 1e-9


# -- lookahead geometry ----------------------------------------------------


def test_target_sits_on_the_path_at_the_lookahead_distance():
    path = [(0.0, 0.0), (10.0, 0.0)]
    target = lookahead_target(path, robot=(0.0, 0.0), lookahead=2.0)
    assert target == pytest.approx((2.0, 0.0))


def test_target_advances_with_the_robot():
    path = [(0.0, 0.0), (10.0, 0.0)]
    target = lookahead_target(path, robot=(5.0, 0.0), lookahead=2.0)
    assert target == pytest.approx((7.0, 0.0))


def test_target_is_interpolated_not_snapped_to_a_waypoint():
    """The flip-flop fix: the target must be a point on the segment.

    Snapping to the first waypoint at least `lookahead` away made the target
    jump between two waypoints whenever one sat near the lookahead radius.
    """
    path = [(0.0, 0.0), (4.0, 0.0), (8.0, 0.0)]
    target = lookahead_target(path, robot=(1.0, 0.0), lookahead=2.0)
    assert target == pytest.approx((3.0, 0.0))
    assert target not in path


def test_target_varies_continuously_as_the_robot_moves():
    path = [(0.0, 0.0), (4.0, 0.0), (8.0, 0.0)]
    previous = None
    for step in range(20):
        x = 0.1 * step
        # nearest_index as odom_cb would have advanced it.
        nearest = 0 if x < 2.0 else 1
        target = lookahead_target(
            path, robot=(x, 0.0), nearest_index=nearest, lookahead=2.0
        )
        if previous is not None:
            jump = math.hypot(target[0] - previous[0], target[1] - previous[1])
            assert jump < 0.5, f"target jumped {jump:.2f} m at x={x:.1f}"
        previous = target


def test_off_path_robot_is_steered_back_not_sent_straight_at_the_goal():
    """The shelf-crash fix.

    With no circle intersection, falling back to the final goal abandons the
    planned detour and drives straight through whatever it went around. The
    fallback must be the nearest path point instead.
    """
    path = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (10.0, 5.0)]
    goal = path[-1]
    target = lookahead_target(
        path, robot=(0.0, 10.0), nearest_index=0, lookahead=0.5
    )
    assert target != goal
    assert target == pytest.approx(path[0])


def test_zero_length_segments_are_skipped():
    path = [(0.0, 0.0), (0.0, 0.0), (10.0, 0.0)]
    target = lookahead_target(path, robot=(0.0, 0.0), lookahead=2.0)
    assert target == pytest.approx((2.0, 0.0))


def test_search_starts_at_the_nearest_index_and_ignores_passed_path():
    # A path that doubles back: starting the search late must not return a
    # target on the already-travelled leg.
    path = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]
    target = lookahead_target(
        path, robot=(5.0, 1.0), nearest_index=1, lookahead=2.0
    )
    assert target == pytest.approx((5.0, 3.0))


def test_single_point_path_returns_that_point():
    assert lookahead_target([(3.0, 4.0)], robot=(0.0, 0.0)) == pytest.approx(
        (3.0, 4.0)
    )
