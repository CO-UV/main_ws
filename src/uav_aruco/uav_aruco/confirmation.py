"""Turn a stream of per-frame sightings into confirmed marker detections.

`hold_seconds` is how long a marker must stay in view before it counts.
"Continuously" tolerates the frame drops this Wi-Fi link produces -- a gap
longer than `max_gap_seconds` breaks the run and restarts the clock -- while
`min_samples` rejects a run that only survived because two stray sightings
happened to straddle the window.

hold_seconds=0 with min_samples=1 records the first sighting outright. That
is the default: on this camera a marker is rarely in frame for as much as a
second, so waiting for a hold recorded nothing at all. It also means a single
misread lands in the log, so restrict `allowed_ids` to the markers actually
flown.

All timestamps are image `header.stamp` seconds, never wall clock, so a
confirmation means "the marker was visible for 3 s of captured video" rather
than "3 s passed on the main PC while frames trickled in".

Nothing here imports ROS or OpenCV.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from . import geometry


@dataclass(frozen=True)
class Sighting:
    """One marker, in one frame, already resolved into the reference frame."""

    marker_id: int
    stamp: float
    position_m: np.ndarray
    orientation_xyzw: np.ndarray
    pnp_range_m: Optional[float] = None
    depth_range_m: Optional[float] = None


@dataclass(frozen=True)
class Confirmation:
    """A marker accepted as really being there."""

    marker_id: int
    first_stamp: float
    last_stamp: float
    sample_count: int
    position_m: np.ndarray
    orientation_xyzw: np.ndarray
    #: 95th percentile distance of the samples from the reported position.
    position_spread_m: float
    #: 95th percentile angle of the samples from the reported orientation.
    orientation_spread_deg: float
    pnp_range_m: Optional[float]
    depth_range_m: Optional[float]

    @property
    def held_seconds(self) -> float:
        return self.last_stamp - self.first_stamp


@dataclass
class _Track:
    marker_id: int
    sightings: List[Sighting] = field(default_factory=list)
    confirmed: bool = False

    @property
    def first_stamp(self) -> float:
        return self.sightings[0].stamp

    @property
    def last_stamp(self) -> float:
        return self.sightings[-1].stamp

    @property
    def held_seconds(self) -> float:
        return self.last_stamp - self.first_stamp


def _aggregate(sightings: List[Sighting]):
    """Median position and averaged orientation, plus their spreads.

    The median resists the occasional badly-fitted PnP pose that a partially
    occluded or motion-blurred frame produces, which a mean would not.
    """
    positions = np.vstack([item.position_m for item in sightings])
    position = np.median(positions, axis=0)
    spread = float(
        np.percentile(np.linalg.norm(positions - position, axis=1), 95)
    )

    orientations = np.vstack([item.orientation_xyzw for item in sightings])
    orientation = geometry.average_quaternion(orientations)
    angles = np.degrees(
        [geometry.angle_between(orientation, item) for item in orientations]
    )
    return position, spread, orientation, float(np.percentile(angles, 95))


def _median_or_none(values) -> Optional[float]:
    present = [value for value in values if value is not None]
    return float(np.median(present)) if present else None


class ConfirmationTracker:
    """Accumulate sightings and emit at most one confirmation per marker ID."""

    def __init__(
        self,
        hold_seconds: float = 3.0,
        max_gap_seconds: float = 0.5,
        min_samples: int = 15,
    ) -> None:
        if hold_seconds < 0.0:
            raise ValueError("hold_seconds cannot be negative")
        if max_gap_seconds <= 0.0:
            raise ValueError("max_gap_seconds must be positive")
        if min_samples < 1:
            raise ValueError("min_samples must be at least 1")
        self.hold_seconds = hold_seconds
        self.max_gap_seconds = max_gap_seconds
        self.min_samples = min_samples
        self._tracks: Dict[int, _Track] = {}

    def add(self, sighting: Sighting) -> Optional[Confirmation]:
        """Feed one sighting; return a Confirmation when a run completes."""
        track = self._tracks.get(sighting.marker_id)
        if track is not None:
            # A physical mission marker keeps one stable anchor for the whole
            # detector process.  Letting it confirm again after leaving the
            # image used to replace the good RViz pose with a later pose that
            # could not always be transformed into the map frame.
            if track.confirmed:
                return None
            if sighting.stamp <= track.last_stamp:
                # Wi-Fi/DDS can deliver an older frame after a newer one.
                # Accepting it would corrupt the run's ordering and let a
                # replayed frame extend the held time for free.
                return None
            if sighting.stamp - track.last_stamp > self.max_gap_seconds:
                track = None
        if track is None:
            track = _Track(marker_id=sighting.marker_id)
            self._tracks[sighting.marker_id] = track

        track.sightings.append(sighting)
        if track.confirmed:
            return None
        if track.held_seconds < self.hold_seconds:
            return None
        if len(track.sightings) < self.min_samples:
            return None

        track.confirmed = True
        position, spread, orientation, angle_spread = _aggregate(track.sightings)
        return Confirmation(
            marker_id=track.marker_id,
            first_stamp=track.first_stamp,
            last_stamp=track.last_stamp,
            sample_count=len(track.sightings),
            position_m=position,
            orientation_xyzw=orientation,
            position_spread_m=spread,
            orientation_spread_deg=angle_spread,
            pnp_range_m=_median_or_none([s.pnp_range_m for s in track.sightings]),
            depth_range_m=_median_or_none([s.depth_range_m for s in track.sightings]),
        )

    def drop(self, marker_id: int) -> bool:
        """Forget the run for one marker so it can be measured again.

        A confirmation the caller refuses must not leave the track marked
        confirmed, or the marker is locked out until it leaves the view.
        """
        return self._tracks.pop(int(marker_id), None) is not None

    def reset(self) -> List[int]:
        """Drop unconfirmed runs while retaining accepted marker IDs.

        Used when odometry restarts: the sightings already collected are in the
        old odometry space, and averaging them with the ones that follow would
        report a position that is in neither. Confirmed markers retain their
        first anchor and must not be detected again in the new odometry space.
        """
        dropped = sorted(
            marker_id
            for marker_id, track in self._tracks.items()
            if not track.confirmed
        )
        self._tracks = {
            marker_id: track
            for marker_id, track in self._tracks.items()
            if track.confirmed
        }
        return dropped

    def expire(self, now_stamp: float) -> List[int]:
        """Drop runs whose marker stopped being seen. Returns dropped IDs."""
        dropped = [
            marker_id
            for marker_id, track in self._tracks.items()
            if not track.confirmed
            and now_stamp - track.last_stamp > self.max_gap_seconds
        ]
        for marker_id in dropped:
            del self._tracks[marker_id]
        return dropped

    def progress(self) -> Dict[int, tuple]:
        """Per marker: (held seconds, sample count, already confirmed)."""
        return {
            marker_id: (track.held_seconds, len(track.sightings), track.confirmed)
            for marker_id, track in self._tracks.items()
        }
