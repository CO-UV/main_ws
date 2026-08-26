"""The odometry pose a sighting is anchored to, taken from the odometry topic.

Why not TF
----------
A marker is stored in the odometry frame so it lands in the same space as
RTAB-Map's exported cloud. But RTAB-Map does not read that pose from TF -- it
subscribes to the odometry *topic* and writes what it receives into
``Node.pose``. Reading the same pose from TF is a second, independent path to
the same number, and the two can disagree: anything that publishes a transform
for ``base_link`` (a leftover UGV node broadcasting ``map -> base_link``, say)
silently reparents the frame, and the odometry component of the lookup
collapses without raising -- markers then land near the odometry origin instead
of under the camera.

Taking the pose from the topic RTAB-Map itself consumes removes that whole
class of failure: the marker is anchored to exactly the pose the map was built
from, by construction.

The camera's own mounting (``base_link -> <color optical frame>``) still comes
from TF. That part is genuinely static, published once by
robot_state_publisher, and is not what goes wrong.

Nothing here imports ROS, so the interpolation stays unit-testable.
"""
import bisect
from typing import List, Optional, Tuple

import numpy as np

from . import geometry


class PoseHistory:
    """Time-ordered odometry poses with interpolation at an image stamp.

    Odometry arrives at frame rate while a sighting must be anchored at its own
    image stamp, so the pose is interpolated between the two samples bracketing
    it rather than snapped to the nearest one.
    """

    def __init__(self, capacity: int = 600) -> None:
        if capacity < 2:
            raise ValueError("capacity must be at least 2")
        self.capacity = capacity
        self._stamps: List[float] = []
        self._positions: List[np.ndarray] = []
        self._orientations: List[np.ndarray] = []

    def __len__(self) -> int:
        return len(self._stamps)

    @property
    def newest_stamp(self) -> Optional[float]:
        return self._stamps[-1] if self._stamps else None

    @property
    def oldest_stamp(self) -> Optional[float]:
        return self._stamps[0] if self._stamps else None

    def clear(self) -> None:
        """Forget every sample.

        Called when odometry restarts: the poses after a reset are in a new
        space, and interpolating from one side of that break to the other
        produces a pose that was never true.
        """
        self._stamps.clear()
        self._positions.clear()
        self._orientations.clear()

    def add(self, stamp: float, position, orientation) -> bool:
        """Record one odometry sample; return whether it was usable.

        Rejects rather than raises. This runs in a subscription callback, and
        an exception there kills the whole node -- which is exactly what a
        lost-odometry message, published with an all-zero pose, once did.
        """
        stamp = float(stamp)
        if not np.isfinite(stamp):
            return False
        # Out-of-order samples are dropped: this link delivers stale frames,
        # and inserting one behind the newest would corrupt the bracketing.
        if self._stamps and stamp <= self._stamps[-1]:
            return False
        position = np.asarray(position, dtype=np.float64).reshape(3)
        orientation = np.asarray(orientation, dtype=np.float64).reshape(4)
        if not (np.all(np.isfinite(position)) and np.all(np.isfinite(orientation))):
            return False
        if float(np.linalg.norm(orientation)) < 1e-9:
            return False
        self._stamps.append(stamp)
        self._positions.append(position)
        self._orientations.append(geometry.normalize(orientation))
        if len(self._stamps) > self.capacity:
            excess = len(self._stamps) - self.capacity
            del self._stamps[:excess]
            del self._positions[:excess]
            del self._orientations[:excess]
        return True

    def closest_to(self, position):
        """Return (stamp, distance) of the held pose nearest `position`.

        Used to date a transform that disagrees with the topic: if the TF
        value matches a pose the robot held some seconds ago, the transform
        stream is behind, which is a different fault from two publishers
        writing different values for the same instant.
        """
        if not self._stamps:
            return None
        target = np.asarray(position, dtype=np.float64).reshape(3)
        distances = np.linalg.norm(np.vstack(self._positions) - target, axis=1)
        index = int(np.argmin(distances))
        return self._stamps[index], float(distances[index])

    def pose_at(
        self, stamp: float, max_gap_seconds: float = 0.2
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Return (position, orientation_xyzw) at `stamp`, or None.

        Returns None when the stamp is not bracketed by two samples within
        `max_gap_seconds`. Never extrapolates: a sighting that odometry has not
        caught up with yet must wait, not be anchored to a guess.
        """
        if not self._stamps:
            return None
        stamp = float(stamp)
        index = bisect.bisect_left(self._stamps, stamp)

        if index < len(self._stamps) and self._stamps[index] == stamp:
            return self._positions[index].copy(), self._orientations[index].copy()
        if index == 0:
            # Older than anything held. Either the history was just cleared
            # because odometry restarted, or the buffer has wrapped past this
            # sighting. Both mean the pose for this stamp is gone, not that the
            # oldest sample is a fair stand-in for it.
            return None
        if index == len(self._stamps):
            # Newer than anything held: odometry trails the image it is
            # computed from by about a frame, so accept the newest sample
            # within the gap and let anything older wait for the next one.
            edge = len(self._stamps) - 1
            if stamp - self._stamps[edge] <= max_gap_seconds:
                return self._positions[edge].copy(), self._orientations[edge].copy()
            return None

        before, after = self._stamps[index - 1], self._stamps[index]
        if after - before > max_gap_seconds:
            return None
        ratio = (stamp - before) / (after - before)
        position = (
            self._positions[index - 1]
            + (self._positions[index] - self._positions[index - 1]) * ratio
        )
        orientation = geometry.slerp(
            self._orientations[index - 1], self._orientations[index], ratio
        )
        return position, orientation
