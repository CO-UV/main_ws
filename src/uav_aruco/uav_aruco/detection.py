"""Marker detection backends behind one interface.

The pipeline only needs "given a grayscale frame, return marker id + the four
image corners". Keeping that behind `MarkerDetector` lets the planned
occlusion/truncation-robust learned detector replace the OpenCV one without
touching the tracking, TF and persistence code around it.

OpenCV note: written to run on both the pre-4.7 aruco API (ROS Humble ships
4.5.4) and the >=4.7 ArucoDetector API.
"""
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class MarkerObservation:
    """One marker seen in one frame."""

    marker_id: int
    #: (4, 2) float32 image corners, ArUco order: TL, TR, BR, BL.
    corners: np.ndarray

    @property
    def center(self) -> np.ndarray:
        return self.corners.reshape(4, 2).mean(axis=0)


class MarkerDetector:
    """Interface a detection backend must provide."""

    #: Human-readable backend name, recorded with every confirmed marker so a
    #: stored detection can always be traced back to how it was produced.
    name = "abstract"

    def detect(self, gray: np.ndarray) -> Tuple[List[MarkerObservation], List[np.ndarray]]:
        """Return (observations, rejected_candidates).

        A rejected candidate is a marker-shaped quad whose code could not be
        read -- its (4, 2) image corners. They are worth reporting: a marker
        clipped by the frame edge shows up here and nowhere else, which is
        the difference between "no marker in view" and "the marker is in view
        but cut in half".
        """
        raise NotImplementedError


class OpenCvArucoDetector(MarkerDetector):
    """Classical ArUco detection from the OpenCV contrib module."""

    name = "opencv-aruco"

    def __init__(self, dictionary: str = "DICT_4X4_50") -> None:
        aruco = cv2.aruco
        if not hasattr(aruco, dictionary):
            raise ValueError(f"Unknown ArUco dictionary: {dictionary}")
        self.dictionary_name = dictionary
        self.name = f"opencv-aruco/{dictionary}"
        dictionary_id = getattr(aruco, dictionary)

        if hasattr(aruco, "ArucoDetector"):  # OpenCV >= 4.7
            base = aruco.getPredefinedDictionary(dictionary_id)
            parameters = aruco.DetectorParameters()
            detector = aruco.ArucoDetector(base, parameters)
            self._detect_raw = detector.detectMarkers
        else:  # OpenCV 4.5/4.6 as shipped with ROS Humble
            base = aruco.Dictionary_get(dictionary_id)
            parameters = aruco.DetectorParameters_create()

            def _detect_raw(image):
                return aruco.detectMarkers(image, base, parameters=parameters)

            self._detect_raw = _detect_raw

    def detect(self, gray: np.ndarray) -> Tuple[List[MarkerObservation], List[np.ndarray]]:
        corners, ids, rejected = self._detect_raw(gray)
        observations: List[MarkerObservation] = []
        if ids is not None:
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                observations.append(
                    MarkerObservation(
                        marker_id=int(marker_id),
                        corners=np.asarray(marker_corners, dtype=np.float32).reshape(4, 2),
                    )
                )
        candidates = [
            np.asarray(item, dtype=np.float32).reshape(4, 2)
            for item in (rejected or [])
        ]
        return observations, candidates


def object_points(marker_length: float) -> np.ndarray:
    """Marker corners in its own frame: x right, y up, z out of the face."""
    half = marker_length / 2.0
    return np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float32,
    )


def solve_marker_pose(corners, object_pts, camera_matrix, distortion):
    """Return (position_m, quaternion_xyzw) of the marker in the optical frame.

    The optical frame convention is x right, y down, z forward out of the lens.
    Returns None when solvePnP fails.
    """
    from .geometry import quaternion_from_matrix

    ok, rvec, tvec = cv2.solvePnP(
        object_pts,
        np.asarray(corners, dtype=np.float32).reshape(4, 2),
        camera_matrix,
        distortion,
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if not ok:
        return None
    rotation, _ = cv2.Rodrigues(rvec)
    return (
        np.asarray(tvec, dtype=np.float64).reshape(3),
        quaternion_from_matrix(rotation),
        np.asarray(rvec, dtype=np.float64).reshape(3),
    )


def parse_marker_roles(raw: str) -> dict:
    """Parse "1:ugv,2:survivor" into {1: "ugv", 2: "survivor"}."""
    roles = {}
    for token in str(raw).replace(" ", "").split(","):
        if not token:
            continue
        marker_id, _, role = token.partition(":")
        if not role:
            raise ValueError(f"Marker role entry needs an ID:role pair: {token!r}")
        try:
            roles[int(marker_id)] = role
        except ValueError as error:
            raise ValueError(f"Marker role ID must be an integer: {token!r}") from error
    return roles


def parse_allowed_ids(raw: str) -> set:
    """Parse a whitelist; "-1" or empty keeps every marker."""
    ids = set()
    for token in str(raw).replace(" ", "").split(","):
        if token:
            try:
                ids.add(int(token))
            except ValueError:
                continue
    return ids or {-1}


def is_allowed(marker_id: int, allowed: Sequence[int]) -> bool:
    return -1 in allowed or marker_id in allowed


def touches_border(corners, width: int, height: int, margin: int = 3) -> bool:
    """Whether a candidate runs into the edge of the image.

    ArUco needs the whole marker plus its white quiet zone, so one hanging off
    the frame is never decoded -- it is only ever a rejected candidate. That is
    a different problem from a marker that is not there, and the only place it
    can be seen is here.
    """
    points = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
    return bool(
        points[:, 0].min() <= margin
        or points[:, 1].min() <= margin
        or points[:, 0].max() >= width - 1 - margin
        or points[:, 1].max() >= height - 1 - margin
    )
