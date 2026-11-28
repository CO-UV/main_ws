"""Tests for the rate cards and the window's wiring to them.

The widgets are exercised on a lightweight harness so the test never builds
the full window, which would start a ROS node.
"""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

QtWidgets = pytest.importorskip("PyQt5.QtWidgets")

from slam_experiment_gui.app import SlamExperimentWindow  # noqa: E402
from slam_experiment_gui.rate_card import CAPACITY, RateCard  # noqa: E402
from slam_experiment_gui.topic_rates import STAGES, STAGES_BY_KEY  # noqa: E402


@pytest.fixture(scope="module")
def qt_app():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield app


class _Harness:
    """Only what the rate readout actually touches."""

    _build_rate_box = SlamExperimentWindow._build_rate_box
    _update_rates = SlamExperimentWindow._update_rates

    def __init__(self, snapshot):
        self.ros_monitor = SimpleNamespace(rate_snapshot=lambda: snapshot)
        self.box = self._build_rate_box()


@pytest.fixture
def gui(qt_app):
    def build(snapshot):
        return _Harness(snapshot)

    return build


def test_a_card_is_built_for_every_stage(gui):
    harness = gui({})
    assert list(harness.rate_cards) == [stage.key for stage in STAGES]


def test_a_live_rate_is_shown_with_its_state_in_words(gui):
    harness = gui({"color": (14.62, True)})
    harness._update_rates()
    card = harness.rate_cards["color"]

    assert card.value.text() == "14.6"
    assert card.state.text() == "수신 중"
    assert card.property("tone") == "live"


def test_a_topic_that_stopped_is_an_error_but_an_unused_one_is_not(gui):
    harness = gui({"odom": (0.0, True), "rtabmap": (0.0, False)})
    harness._update_rates()

    assert harness.rate_cards["odom"].state.text() == "끊김"
    assert harness.rate_cards["odom"].property("tone") == "error"
    assert harness.rate_cards["rtabmap"].state.text() == "대기"
    assert harness.rate_cards["rtabmap"].property("tone") == "off"


def test_an_unknown_key_in_the_snapshot_is_ignored(gui):
    """A stage can be dropped from the table without crashing the readout."""
    harness = gui({"nonexistent": (5.0, True)})
    harness._update_rates()


def test_a_card_explains_its_own_topic_in_the_tooltip(qt_app):
    card = RateCard(STAGES_BY_KEY["registered"])
    tooltip = card.toolTip()

    assert "/main/uav/camera/depth_registered/image_rect" in tooltip
    assert "depth registration" in tooltip


def test_the_sparkline_summary_appears_once_there_are_two_readings(qt_app):
    card = RateCard(STAGES_BY_KEY["color"])
    assert "최근" not in card.toolTip()

    card.set_reading("10.0", "수신 중", "live", sample=10.0)
    card.set_reading("20.0", "수신 중", "live", sample=20.0)

    assert "최소 10.0 · 최대 20.0 Hz" in card.toolTip()


def test_the_sparkline_window_is_bounded(qt_app):
    card = RateCard(STAGES_BY_KEY["color"])
    for index in range(CAPACITY * 3):
        card.set_reading("1.0", "수신 중", "live", sample=float(index))

    assert len(card.spark.samples) == CAPACITY
    assert card.spark.samples[-1] == float(CAPACITY * 3 - 1)


def test_a_reset_card_is_idle_again(qt_app):
    card = RateCard(STAGES_BY_KEY["odom"])
    card.set_reading("30.0", "수신 중", "live", sample=30.0)
    card.reset()

    assert card.value.text() == "—"
    assert card.property("tone") == "off"
    assert not card.spark.samples


def _launch_source(name):
    """The launch file in the source tree, or None when running elsewhere."""
    source = Path(__file__).resolve().parents[2]
    candidate = source / name
    return candidate.read_text(encoding="utf-8") if candidate.is_file() else None


@pytest.mark.parametrize(
    "key,launch_file",
    [
        ("link", "uav_camera_receiver/launch/uav_camera_receiver.launch.py"),
        ("color", "uav_camera_receiver/launch/uav_camera_receiver.launch.py"),
        ("depth", "uav_camera_receiver/launch/uav_camera_receiver.launch.py"),
        ("registered", "uav_slam/launch/slam_bringup.launch.py"),
        ("odom", "uav_slam/launch/rgbd_odometry.launch.py"),
    ],
)
def test_each_measured_topic_still_exists_in_its_launch_file(key, launch_file):
    """A rename upstream would leave these cards measuring a dead topic.

    Nothing else connects the two: the cards subscribe by literal name, so a
    topic that moves takes the readout with it and the card reads 0 Hz while
    the pipeline is perfectly healthy.
    """
    text = _launch_source(launch_file)
    if text is None:
        pytest.skip(f"{launch_file} is not available from the install space")
    assert STAGES_BY_KEY[key].topic in text
