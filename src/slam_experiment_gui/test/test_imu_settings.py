"""Tests for the GUI's IMU / gravity settings.

The widgets are exercised on a lightweight harness so the test never builds
the full window, which would start a ROS node.
"""
import os
from types import SimpleNamespace

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

QtWidgets = pytest.importorskip("PyQt5.QtWidgets")

from slam_experiment_gui.app import (  # noqa: E402
    SlamExperimentWindow, reset_countdown_spin,
)


@pytest.fixture(scope="module")
def qt_app():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield app


class _Harness:
    """Only what the IMU settings actually touch."""

    _build_imu_box = SlamExperimentWindow._build_imu_box
    _imu_toggled = SlamExperimentWindow._imu_toggled
    _update_imu_summary = SlamExperimentWindow._update_imu_summary
    _imu_arguments = SlamExperimentWindow._imu_arguments

    def __init__(self):
        self.box = self._build_imu_box()


@pytest.fixture
def gui(qt_app):
    return _Harness()


def argument_map(arguments):
    return dict(item.split(":=", 1) for item in arguments)


def test_gravity_is_on_by_default(gui):
    values = argument_map(gui._imu_arguments())
    assert values["imu"] == "true"
    assert values["gravity_sigma"] == "0.30"


def test_turning_the_imu_off_sends_only_that(gui):
    """imu:=false must not also carry a sigma the run will not use."""
    gui.imu_check.setChecked(False)
    assert gui._imu_arguments() == ["imu:=false"]


def test_sigma_reaches_the_launch_arguments(gui):
    gui.gravity_sigma_spin.setValue(0.10)
    assert argument_map(gui._imu_arguments())["gravity_sigma"] == "0.10"


def test_sigma_zero_still_runs_the_imu(gui):
    """Zero turns off the graph constraint, not the levelled odom start."""
    gui.gravity_sigma_spin.setValue(0.0)
    values = argument_map(gui._imu_arguments())
    assert values["imu"] == "true"
    assert values["gravity_sigma"] == "0.00"


def test_sigma_is_disabled_while_the_imu_is_off(gui):
    gui.imu_check.setChecked(False)
    assert not gui.gravity_sigma_spin.isEnabled()
    gui.imu_check.setChecked(True)
    assert gui.gravity_sigma_spin.isEnabled()


def test_the_three_switch_positions_are_spelled_out(gui):
    """Each combination is a different run; the card has to say which."""
    assert "VO 수평 초기화 + 그래프 중력 구속" in gui.imu_summary.text()

    gui.gravity_sigma_spin.setValue(0.0)
    assert "그래프 구속 없음" in gui.imu_summary.text()

    gui.imu_check.setChecked(False)
    assert "카메라 전용" in gui.imu_summary.text()


def test_the_summary_follows_the_checkbox_back_on(gui):
    gui.imu_check.setChecked(False)
    gui.imu_check.setChecked(True)
    assert "VO 수평 초기화" in gui.imu_summary.text()


class _LaunchHarness(_Harness):
    """Adds what _launch_arguments needs beyond the IMU widgets."""

    _launch_arguments = SlamExperimentWindow._launch_arguments
    _marker_arguments = SlamExperimentWindow._marker_arguments
    _build_marker_box = SlamExperimentWindow._build_marker_box
    _aruco_toggled = SlamExperimentWindow._aruco_toggled
    _update_marker_warning = SlamExperimentWindow._update_marker_warning

    def __init__(self):
        super().__init__()
        self.start_button = QtWidgets.QPushButton()
        self.process_manager = SimpleNamespace(running=False)
        self.marker_box = self._build_marker_box()
        self.decompress_check = QtWidgets.QCheckBox()
        self.registration_check = QtWidgets.QCheckBox()
        self.rviz_check = QtWidgets.QCheckBox()
        self.monitor_check = QtWidgets.QCheckBox()
        for box in (self.decompress_check, self.registration_check,
                    self.rviz_check, self.monitor_check):
            box.setChecked(True)
        self.sync_spin = QtWidgets.QDoubleSpinBox()
        self.sync_spin.setDecimals(3)
        self.sync_spin.setValue(0.05)
        self.queue_spin = QtWidgets.QSpinBox()
        self.queue_spin.setValue(10)
        self.reset_spin = reset_countdown_spin()


def test_the_full_launch_command_carries_the_gravity_settings(qt_app, tmp_path):
    """The A/B switch is worthless if it never reaches ros2 launch."""
    gui = _LaunchHarness()
    gui.gravity_sigma_spin.setValue(0.15)
    values = argument_map(gui._launch_arguments(tmp_path / "rtabmap.db"))

    assert values["imu"] == "true"
    assert values["gravity_sigma"] == "0.15"
    # Still alongside everything else the run needs.
    assert values["decompress"] == "true"
    assert values["aruco"] == "true"


def test_a_camera_only_run_passes_imu_false(qt_app, tmp_path):
    gui = _LaunchHarness()
    gui.imu_check.setChecked(False)
    arguments = gui._launch_arguments(tmp_path / "rtabmap.db")

    assert "imu:=false" in arguments
    assert not any(item.startswith("gravity_sigma:=") for item in arguments)


def test_the_reset_countdown_can_be_set_to_zero(qt_app):
    """0 is RTAB-Map's own default and the range used to start at 1.

    It disables the automatic reset, which a diagnostic run wants to ask
    for; the tooltip carries the warning that it strands odometry.
    """
    gui = _LaunchHarness()
    assert gui.reset_spin.minimum() == 0
    gui.reset_spin.setValue(0)
    assert gui.reset_spin.value() == 0
    assert "0 = reset 안 함" in gui.reset_spin.toolTip()
