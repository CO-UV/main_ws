"""Tests for the pipeline rate readout.

The clock is injected everywhere so a rate can be asserted exactly rather
than slept for.
"""
import pytest

from slam_experiment_gui.topic_rates import (
    STAGES,
    STAGES_BY_KEY,
    TopicRate,
    reading,
)


class _Clock:
    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def test_a_steady_stream_reports_its_rate():
    clock = _Clock()
    rate = TopicRate(clock=clock)
    for _ in range(10):
        rate.mark()
        clock.advance(0.1)

    # Ten arrivals 0.1 s apart span 0.9 s and define nine intervals.
    assert rate.hz() == pytest.approx(10.0, rel=1e-6)


def test_one_arrival_is_not_a_rate():
    clock = _Clock()
    rate = TopicRate(clock=clock)
    rate.mark()
    assert rate.hz() == 0.0
    assert rate.seen() is True


def test_nothing_arriving_reads_zero_not_the_last_known_rate():
    clock = _Clock()
    rate = TopicRate(stale_seconds=2.0, clock=clock)
    for _ in range(5):
        rate.mark()
        clock.advance(0.1)
    assert rate.hz() > 0.0

    clock.advance(2.5)
    assert rate.hz() == 0.0


def test_arrivals_outside_the_window_are_dropped():
    clock = _Clock()
    rate = TopicRate(window_seconds=1.0, clock=clock)
    rate.mark()
    clock.advance(5.0)
    for _ in range(4):
        rate.mark()
        clock.advance(0.25)

    # The 5 s old arrival must not stretch the window and halve the rate.
    assert rate.hz() == pytest.approx(4.0, rel=1e-6)


def test_a_reset_forgets_the_previous_run():
    clock = _Clock()
    rate = TopicRate(clock=clock)
    for _ in range(4):
        rate.mark()
        clock.advance(0.1)
    rate.reset()
    assert rate.seen() is False
    assert rate.hz() == 0.0


def test_never_arrived_and_went_quiet_read_differently():
    """Idle before a run is not a fault; silence after data is."""
    assert reading(0.0, seen=False) == ("—", "대기", "off")
    assert reading(0.0, seen=True) == ("0.0", "끊김", "error")
    assert reading(14.6, seen=True) == ("14.6", "수신 중", "live")


def test_the_stages_follow_the_pipeline_order():
    assert [stage.key for stage in STAGES] == [
        "link", "color", "depth", "registered", "imu", "odom", "rtabmap",
    ]


def test_every_stage_names_a_topic_a_type_and_a_diagnosis():
    for stage in STAGES:
        assert stage.topic.startswith("/")
        assert stage.message
        assert stage.hint
        assert STAGES_BY_KEY[stage.key] is stage


def test_the_measured_topics_match_the_launch_files():
    """These are slam_bringup's defaults; a rename here silently measures air."""
    assert STAGES_BY_KEY["link"].topic == "/uav/camera/color/image_raw/compressed"
    assert STAGES_BY_KEY["color"].topic == "/main/uav/camera/color/image_raw"
    assert STAGES_BY_KEY["depth"].topic == "/main/uav/camera/depth/image_rect_raw"
    assert (
        STAGES_BY_KEY["registered"].topic
        == "/main/uav/camera/depth_registered/image_rect"
    )
    assert STAGES_BY_KEY["imu"].topic == "/uav/imu"
    assert STAGES_BY_KEY["odom"].topic == "/vo/odom"
    assert STAGES_BY_KEY["rtabmap"].topic == "/rtabmap/info"
