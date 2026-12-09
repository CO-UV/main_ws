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


def test_defaults_describe_the_printed_marker(gui):
    """Dictionary, id and border length are facts about the paper.

    All three are wrong by default in the detector node for this mission's
    marker, so the GUI has to state them rather than inherit them.
    """
    values = argument_map(gui._marker_arguments())
    assert values["aruco"] == "true"
    assert values["marker_dictionary"] == "DICT_4X4_50"
    assert values["marker_roles"] == "1:ugv"
    assert values["marker_length"] == "0.220"


def test_only_the_ugv_role_is_ever_sent(gui):
    """The survivor marker is off the hardware.

    Naming the role here would let a misread be filed as a survivor, and no
    later step can tell that apart from a real sighting.
    """
    for marker_id in (0, 1, 7, 999):
        gui.ugv_id_spin.setValue(marker_id)
        roles = argument_map(gui._marker_arguments())["marker_roles"]
        assert roles == f"{marker_id}:ugv"
        assert "survivor" not in roles


def test_the_chosen_id_reaches_the_launch_arguments(gui):
    gui.ugv_id_spin.setValue(3)
    assert argument_map(gui._marker_arguments())["marker_roles"] == "3:ugv"


def test_the_dictionary_reaches_the_launch_arguments(gui):
    """A wrong dictionary detects nothing at all, so it must not be guessed."""
    gui.marker_dict_combo.setCurrentText("DICT_6X6_50")
    assert argument_map(gui._marker_arguments())["marker_dictionary"] == "DICT_6X6_50"


def test_every_id_is_detected_unless_restricted(gui):
    assert argument_map(gui._marker_arguments())["allowed_ids"] == "-1"
    gui.marker_restrict_check.setChecked(True)
    assert argument_map(gui._marker_arguments())["allowed_ids"] == "1"


def test_restricting_follows_the_chosen_id(gui):
    gui.ugv_id_spin.setValue(12)
    gui.marker_restrict_check.setChecked(True)
    assert argument_map(gui._marker_arguments())["allowed_ids"] == "12"


def test_marker_size_and_hold_time_are_passed_through(gui):
    gui.marker_length_spin.setValue(0.085)
    gui.marker_hold_spin.setValue(1.5)
    values = argument_map(gui._marker_arguments())
    assert values["marker_length"] == "0.085"
    assert values["marker_hold_seconds"] == "1.5"


def test_turning_detection_off_sends_only_that(gui):
    """aruco:=false must not drag along settings the run will not use."""
    gui.aruco_check.setChecked(False)
    assert gui._marker_arguments() == ["aruco:=false"]


def test_marker_widgets_follow_the_detection_checkbox(gui):
    gui.aruco_check.setChecked(False)
    for widget in (gui.marker_dict_combo, gui.ugv_id_spin,
                   gui.marker_length_spin, gui.marker_hold_spin,
                   gui.marker_restrict_check):
        assert not widget.isEnabled()
    gui.aruco_check.setChecked(True)
    for widget in (gui.marker_dict_combo, gui.ugv_id_spin,
                   gui.marker_length_spin, gui.marker_hold_spin,
                   gui.marker_restrict_check):
        assert widget.isEnabled()


def test_start_stays_disabled_while_a_run_is_active(gui):
    gui.process_manager.running = True
    gui._update_marker_warning()
    assert not gui.start_button.isEnabled()
    gui.process_manager.running = False
    gui._update_marker_warning()
    assert gui.start_button.isEnabled()
