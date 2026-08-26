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

    def add(self, stamp: float, position, orientation) -> None:
        """Record one odometry sample.

        Out-of-order samples are dropped: this link delivers stale frames, and
        inserting one behind the newest would corrupt the bracketing search.
        """
        stamp = float(stamp)
        if self._stamps and stamp <= self._stamps[-1]:
            return
        self._stamps.append(stamp)
        self._positions.append(np.asarray(position, dtype=np.float64).reshape(3))
        self._orientations.append(geometry.normalize(orientation))
        if len(self._stamps) > self.capacity:
            excess = len(self._stamps) - self.capacity
            del self._stamps[:excess]
            del self._positions[:excess]
            del self._orientations[:excess]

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
        if index == 0 or index == len(self._stamps):
            # Before the first or after the last sample: only accept an exact
            # enough match at the boundary, never a linear extrapolation.
            edge = 0 if index == 0 else len(self._stamps) - 1
            if abs(self._stamps[edge] - stamp) <= max_gap_seconds:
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
