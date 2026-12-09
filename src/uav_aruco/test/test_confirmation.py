import math

import numpy as np
import pytest

from uav_aruco import geometry
from uav_aruco.confirmation import ConfirmationTracker, Sighting


IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def sighting(stamp, marker_id=1, position=(1.0, 2.0, 3.0), orientation=IDENTITY,
             pnp_range_m=2.0, depth_range_m=2.1):
    return Sighting(
        marker_id=marker_id,
        stamp=stamp,
        position_m=np.array(position, dtype=float),
        orientation_xyzw=np.asarray(orientation, dtype=float),
        pnp_range_m=pnp_range_m,
        depth_range_m=depth_range_m,
    )


def feed(tracker, stamps, **kwargs):
    """Feed a run of sightings, returning every confirmation emitted."""
    return [
        result
        for result in (tracker.add(sighting(stamp, **kwargs)) for stamp in stamps)
        if result is not None
    ]


def test_confirms_only_after_the_full_hold_time():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    # 2.9 s of continuous detection is not enough.
    assert feed(tracker, np.arange(0.0, 2.9, 0.1)) == []
    # Crossing 3.0 s confirms exactly once.
    confirmations = feed(tracker, np.arange(2.9, 4.0, 0.1))
    assert len(confirmations) == 1
    assert confirmations[0].held_seconds >= 3.0


def test_gap_longer_than_max_gap_restarts_the_clock():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5, min_samples=5)
    # 2.4 s of detection, then a 2 s dropout, then a longer run. The clock must
    # restart at the dropout, so the confirmation belongs to the second run.
    assert feed(tracker, np.arange(0.0, 2.5, 0.1)) == []
    confirmations = feed(tracker, np.arange(4.5, 7.7, 0.1))
    assert len(confirmations) == 1
    assert confirmations[0].first_stamp == pytest.approx(4.5)


def test_gap_within_tolerance_keeps_the_run_alive():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5, min_samples=5)
    stamps = [t for t in np.arange(0.0, 3.2, 0.1) if not 1.0 < t < 1.4]
    assert len(feed(tracker, stamps)) == 1


def test_sparse_run_is_rejected_by_min_samples():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5, min_samples=15)
    # Two stray sightings straddling the window must not confirm anything.
    assert feed(tracker, [0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 2.4, 2.8, 3.2]) == []


def test_out_of_order_frames_are_ignored():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5, min_samples=3)
    tracker.add(sighting(0.0))
    tracker.add(sighting(0.4))
    # A late-arriving older frame must not be counted or extend the run.
    assert tracker.add(sighting(0.2)) is None
    held, samples, _ = tracker.progress()[1]
    assert samples == 2
    assert held == pytest.approx(0.4)


def test_replayed_frame_cannot_confirm_for_free():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=2)
    tracker.add(sighting(0.0))
    for _ in range(50):
        assert tracker.add(sighting(0.0)) is None


def test_one_confirmation_per_marker_for_the_whole_session():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5, min_samples=5)
    assert len(feed(tracker, np.arange(0.0, 6.0, 0.1))) == 1

    # Leaving the image and returning must not replace the first map anchor.
    assert len(feed(tracker, np.arange(10.0, 13.5, 0.1))) == 0


def test_reset_keeps_confirmed_marker_locked():
    tracker = ConfirmationTracker(hold_seconds=0.0, min_samples=1)
    assert tracker.add(sighting(1.0)) is not None
    assert tracker.reset() == []
    assert tracker.expire(100.0) == []
    assert tracker.add(sighting(101.0)) is None


def test_markers_are_tracked_independently():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    for stamp in np.arange(0.0, 2.0, 0.1):
        tracker.add(sighting(stamp, marker_id=1))
    confirmations = feed(tracker, np.arange(0.0, 3.3, 0.1), marker_id=2)
    assert len(confirmations) == 1
    assert confirmations[0].marker_id == 2


def test_position_uses_the_median_so_outliers_do_not_move_it():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    confirmations = []
    for index, stamp in enumerate(np.arange(0.0, 3.3, 0.1)):
        # One badly-fitted PnP pose, as a blurred or occluded frame produces.
        position = (50.0, 50.0, 50.0) if index == 7 else (1.0, 2.0, 3.0)
        confirmations.append(tracker.add(sighting(stamp, position=position)))
    result = next(item for item in confirmations if item is not None)
    assert np.allclose(result.position_m, [1.0, 2.0, 3.0])


def test_reported_spreads_describe_the_samples():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    confirmations = []
    for index, stamp in enumerate(np.arange(0.0, 3.3, 0.1)):
        offset = 0.01 * (index % 3)
        confirmations.append(
            tracker.add(sighting(stamp, position=(1.0 + offset, 2.0, 3.0)))
        )
    result = next(item for item in confirmations if item is not None)
    assert 0.0 <= result.position_spread_m < 0.05
    assert result.orientation_spread_deg == pytest.approx(0.0, abs=1e-6)


def test_ranges_are_summarised_by_median():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    result = feed(tracker, np.arange(0.0, 3.3, 0.1))[0]
    assert result.pnp_range_m == pytest.approx(2.0)
    assert result.depth_range_m == pytest.approx(2.1)


def test_missing_depth_range_reports_none():
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    result = feed(tracker, np.arange(0.0, 3.3, 0.1), depth_range_m=None)[0]
    assert result.depth_range_m is None
    assert result.pnp_range_m == pytest.approx(2.0)


def test_expire_drops_stale_tracks():
    tracker = ConfirmationTracker(hold_seconds=3.0, max_gap_seconds=0.5)
    tracker.add(sighting(0.0))
    assert tracker.expire(0.2) == []
    assert tracker.expire(5.0) == [1]
    assert tracker.progress() == {}


def test_orientation_average_survives_sign_flips():
    # solvePnP may return q or -q for the same rotation.
    angle = math.radians(30.0)
    quaternion = np.array([0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2)])
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=5)
    confirmations = []
    for index, stamp in enumerate(np.arange(0.0, 3.3, 0.1)):
        flipped = quaternion if index % 2 == 0 else -quaternion
        confirmations.append(tracker.add(sighting(stamp, orientation=flipped)))
    result = next(item for item in confirmations if item is not None)
    assert geometry.angle_between(result.orientation_xyzw, quaternion) < 1e-6


@pytest.mark.parametrize(
    "kwargs",
    [
        {"hold_seconds": -1.0},
        {"max_gap_seconds": -1.0},
        {"min_samples": 0},
    ],
)
def test_invalid_settings_are_rejected(kwargs):
    with pytest.raises(ValueError):
        ConfirmationTracker(**kwargs)


def test_reset_drops_every_run_in_progress():
    """Odometry restarted: the samples so far are in a space that is gone."""
    tracker = ConfirmationTracker(hold_seconds=3.0, min_samples=2)
    tracker.add(Sighting(1, 100.0, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])))
    tracker.add(Sighting(2, 100.1, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])))
    assert tracker.reset() == [1, 2]
    assert tracker.progress() == {}


def test_reset_on_an_idle_tracker_reports_nothing():
    assert ConfirmationTracker().reset() == []


def test_dropping_one_marker_lets_it_be_measured_again():
    """A refused confirmation must not leave the track marked confirmed."""
    tracker = ConfirmationTracker(hold_seconds=1.0, max_gap_seconds=0.5, min_samples=2)
    identity = np.array([0.0, 0.0, 0.0, 1.0])
    first = None
    for index in range(6):
        result = tracker.add(
            Sighting(1, 100.0 + index * 0.25, np.zeros(3), identity)
        )
        first = first or result
    assert first is not None
    assert tracker.drop(1) is True
    assert tracker.progress() == {}

    second = None
    for index in range(6):
        result = tracker.add(
            Sighting(1, 110.0 + index * 0.25, np.zeros(3), identity)
        )
        second = second or result
    assert second is not None, "the marker must be able to confirm again"


def test_dropping_an_unknown_marker_reports_nothing_was_dropped():
    assert ConfirmationTracker().drop(7) is False


def test_a_marker_is_recorded_on_the_first_read_when_no_hold_is_asked_for():
    """The default. On this camera a marker is rarely in frame for a second,
    so requiring a hold recorded nothing at all across a day of flights."""
    tracker = ConfirmationTracker(hold_seconds=0.0, min_samples=1)
    result = tracker.add(
        Sighting(1, 100.0, np.array([1.0, 2.0, 3.0]), np.array([0.0, 0.0, 0.0, 1.0]))
    )
    assert result is not None
    assert result.marker_id == 1
    assert result.sample_count == 1
    assert result.held_seconds == 0.0
    assert result.position_m == pytest.approx([1.0, 2.0, 3.0])
    assert result.position_spread_m == 0.0


def test_recording_immediately_still_reports_only_once_per_session():
    """Otherwise every frame of a marker in view rewrites the log."""
    tracker = ConfirmationTracker(hold_seconds=0.0, min_samples=1)
    identity = np.array([0.0, 0.0, 0.0, 1.0])
    results = [
        tracker.add(Sighting(1, 100.0 + i * 0.07, np.zeros(3), identity))
        for i in range(10)
    ]
    assert sum(1 for r in results if r is not None) == 1


def test_the_marker_stays_locked_after_it_leaves_and_returns():
    tracker = ConfirmationTracker(hold_seconds=0.0, max_gap_seconds=0.5, min_samples=1)
    identity = np.array([0.0, 0.0, 0.0, 1.0])
    assert tracker.add(Sighting(1, 100.0, np.zeros(3), identity)) is not None
    assert tracker.add(Sighting(1, 100.1, np.zeros(3), identity)) is None
    assert tracker.add(Sighting(1, 102.0, np.zeros(3), identity)) is None
