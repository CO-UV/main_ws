"""Anchoring a camera-frame detection into the odometry frame.

The regression this guards is a real one: markers from two logged flights were
written ~1.7-2.2 m from anywhere the camera could have seen them, because the
odometry half of the transform contributed nothing and only the static camera
mounting was applied. The recorded marker then sat one marker-range below the
odometry *origin* rather than below the camera.
"""
import numpy as np
import pytest

from uav_aruco import geometry
from uav_aruco.odom_source import PoseHistory


IDENTITY = (0.0, 0.0, 0.0, 1.0)

#: base_link -> color optical frame for the down-facing D435 in camera_only.urdf:
#: optical +z (view direction) is base_link -z.
MOUNT_TRANSLATION = np.array([0.0205, 0.0325, -0.1006])
MOUNT_ROTATION = geometry.quaternion_from_matrix(
    np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
)


def anchor(base_position, base_orientation, marker_in_camera):
    """The path the node walks: odom -> base -> camera -> marker.

    Calls the same helper the node does rather than restating the arithmetic.
    An earlier version of this file recomputed it here, and so kept passing
    while the node itself had dropped the last link of the chain.
    """
    return geometry.chain(
        (base_position, base_orientation),
        (MOUNT_TRANSLATION, MOUNT_ROTATION),
        (marker_in_camera, IDENTITY),
    )[0]


def camera_only(base_position, base_orientation):
    """Where the camera is -- the chain stopped one link short."""
    return geometry.chain(
        (base_position, base_orientation), (MOUNT_TRANSLATION, MOUNT_ROTATION)
    )[0]


def test_a_marker_under_a_flying_camera_lands_under_the_camera():
    """Not under the odometry origin, which is what the logged flights did."""
    base = np.array([0.02, 1.58, -0.53])  # 1.6 m along +y, well away from origin
    marker = anchor(base, IDENTITY, np.array([0.0, 0.0, 1.05]))
    assert marker[0] == pytest.approx(0.02 + 0.0205, abs=0.01)
    assert marker[1] == pytest.approx(1.58 + 0.0325, abs=0.01)
    assert marker[2] == pytest.approx(-0.53 - 0.1006 - 1.05, abs=0.01)


def test_the_anchored_range_equals_the_measured_range():
    base = np.array([0.02, 1.58, -0.53])
    camera = geometry.compose(base, IDENTITY, MOUNT_TRANSLATION, MOUNT_ROTATION)
    observation = np.array([0.12, -0.08, 1.05])
    marker = anchor(base, IDENTITY, observation)
    assert np.linalg.norm(marker - camera[0]) == pytest.approx(
        np.linalg.norm(observation)
    )


def test_dropping_the_odometry_half_reproduces_the_logged_error():
    """The failure signature, so a regression is recognisable, not just red."""
    base = np.array([0.02, 1.58, -0.53])
    observation = np.array([0.0, 0.0, 1.05])
    correct = anchor(base, IDENTITY, observation)
    without_odometry = anchor(np.zeros(3), IDENTITY, observation)
    # Lands one range below the origin instead of below the camera...
    assert without_odometry[2] == pytest.approx(-0.1006 - 1.05, abs=0.01)
    # ...which is exactly the camera's own travel away from the truth.
    assert np.linalg.norm(correct - without_odometry) == pytest.approx(
        np.linalg.norm(base), abs=1e-9
    )


def test_a_static_marker_stays_put_while_the_camera_flies_over_it():
    """A correct anchor makes the samples agree; that is what the spread gate
    measures, and what the logged 0.34 m scatter showed was missing."""
    marker_truth = np.array([0.0205, 1.0325, -1.5])
    history = PoseHistory()
    anchored = []
    for index in range(20):
        stamp = 100.0 + index * 0.07
        base = np.array([0.0, 0.5 + index * 0.05, -0.4])
        history.add(stamp, base, IDENTITY)
        camera = geometry.compose(
            base, IDENTITY, MOUNT_TRANSLATION, MOUNT_ROTATION
        )
        # What the camera would actually measure from there.
        observation = geometry.rotate(
            geometry.multiply(
                np.array([-camera[1][0], -camera[1][1], -camera[1][2], camera[1][3]]),
                IDENTITY,
            ),
            marker_truth - camera[0],
        )
        pose = history.pose_at(stamp)
        assert pose is not None
        anchored.append(anchor(pose[0], pose[1], observation))
    spread = np.linalg.norm(np.vstack(anchored) - marker_truth, axis=1).max()
    assert spread < 1e-6


def test_a_yawed_camera_places_the_marker_in_the_rotated_direction():
    base_orientation = (0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4))  # +90 deg
    marker = anchor(np.zeros(3), base_orientation, np.array([0.30, 0.0, 1.05]))
    # optical +x is base -y; yawed +90 deg that becomes odom +x.
    assert marker[0] == pytest.approx(0.30 - 0.0325, abs=0.01)
    assert marker[2] == pytest.approx(-0.1006 - 1.05, abs=0.01)


def test_the_sighting_is_the_last_link_and_must_not_be_dropped():
    """Stopping at the camera records where the camera was, not the marker.

    Caught by feeding a synthetic marker through the running node: it logged
    (+0.021, +0.033, -0.101) -- the mount offset alone, with the measured
    1.065 m range missing entirely.
    """
    observation = np.array([0.0, 0.0, 1.05])
    stopped_short = camera_only(np.zeros(3), IDENTITY)
    full = anchor(np.zeros(3), IDENTITY, observation)
    assert stopped_short[2] == pytest.approx(-0.1006, abs=1e-4)
    assert full[2] == pytest.approx(-0.1006 - 1.05, abs=1e-4)
    assert np.linalg.norm(full - stopped_short) == pytest.approx(1.05)
