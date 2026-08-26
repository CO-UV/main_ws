"""Tests for the GUI's ArUco marker settings.

The widgets and their methods are exercised directly on a lightweight harness
so the test never builds the full window, which would start a ROS node.
"""
import os
from types import SimpleNamespace

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

QtWidgets = pytest.importorskip("PyQt5.QtWidgets")

from slam_experiment_gui.app import SlamExperimentWindow  # noqa: E402


@pytest.fixture(scope="module")
def qt_app():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield app


class _Harness:
    """Only what the marker settings actually touch."""

    _build_marker_box = SlamExperimentWindow._build_marker_box
    _aruco_toggled = SlamExperimentWindow._aruco_toggled
    _update_marker_warning = SlamExperimentWindow._update_marker_warning
    _marker_arguments = SlamExperimentWindow._marker_arguments

    def __init__(self):
        self.start_button = QtWidgets.QPushButton()
        self.process_manager = SimpleNamespace(running=False)
        self.box = self._build_marker_box()


@pytest.fixture
def gui(qt_app):
    return _Harness()


def argument_map(arguments):
    return dict(item.split(":=", 1) for item in arguments)


def test_defaults_name_both_mission_roles(gui):
    values = argument_map(gui._marker_arguments())
    assert values["aruco"] == "true"
    assert values["marker_roles"] == "1:ugv,2:survivor"
    assert values["marker_length"] == "0.181"
    # No hold by default: record the marker as soon as it is read.
    assert values["marker_hold_seconds"] == "0.0"


def test_chosen_ids_reach_the_launch_arguments(gui):
    gui.ugv_id_spin.setValue(3)
    gui.survivor_id_spin.setValue(7)
    values = argument_map(gui._marker_arguments())
    assert values["marker_roles"] == "3:ugv,7:survivor"


def test_every_id_is_detected_unless_restricted(gui):
    gui.ugv_id_spin.setValue(3)
    gui.survivor_id_spin.setValue(7)
    assert argument_map(gui._marker_arguments())["allowed_ids"] == "-1"
    gui.marker_restrict_check.setChecked(True)
    assert argument_map(gui._marker_arguments())["allowed_ids"] == "3,7"


def test_marker_size_and_hold_time_are_passed_through(gui):
    gui.marker_length_spin.setValue(0.15)
    gui.marker_hold_spin.setValue(5.0)
    values = argument_map(gui._marker_arguments())
    assert values["marker_length"] == "0.150"
    assert values["marker_hold_seconds"] == "5.0"


def test_turning_detection_off_sends_only_that(gui):
    gui.aruco_check.setChecked(False)
    assert gui._marker_arguments() == ["aruco:=false"]


def test_marker_widgets_follow_the_detection_checkbox(gui):
    gui.aruco_check.setChecked(False)
    assert not gui.ugv_id_spin.isEnabled()
    assert not gui.marker_length_spin.isEnabled()
    gui.aruco_check.setChecked(True)
    assert gui.ugv_id_spin.isEnabled()
    assert gui.marker_length_spin.isEnabled()


def test_identical_ids_are_refused(gui):
    """Two roles on one ID cannot be told apart afterwards."""
    gui.ugv_id_spin.setValue(4)
    gui.survivor_id_spin.setValue(4)
    with pytest.raises(ValueError, match="같습니다"):
        gui._marker_arguments()


def test_identical_ids_block_the_start_button_and_warn(gui):
    gui.ugv_id_spin.setValue(4)
    gui.survivor_id_spin.setValue(4)
    assert gui.marker_warning.text() != ""
    assert not gui.start_button.isEnabled()

    gui.survivor_id_spin.setValue(5)
    assert gui.marker_warning.text() == ""
    assert gui.start_button.isEnabled()


def test_the_clash_is_ignored_while_detection_is_off(gui):
    gui.ugv_id_spin.setValue(4)
    gui.survivor_id_spin.setValue(4)
    gui.aruco_check.setChecked(False)
    assert gui.marker_warning.text() == ""
    assert gui.start_button.isEnabled()


def test_start_stays_disabled_while_a_run_is_active(gui):
    gui.process_manager.running = True
    gui._update_marker_warning()
    assert not gui.start_button.isEnabled()
