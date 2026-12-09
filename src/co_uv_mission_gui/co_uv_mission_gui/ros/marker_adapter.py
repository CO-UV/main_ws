import re
from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class MarkerEvent:
    marker_type: str
    marker_id: int
    position_map: Tuple[float, float, float]
    timestamp: float
    confidence: float = 1.0


class FirstDetectionFilter:
    def __init__(self):
        self.seen = set()

    def accept(self, event):
        key = (event.marker_type, event.marker_id)
        if key in self.seen:
            return False
        self.seen.add(key)
        return True


# The ArUco detector labels markers with the roles it was launched with
# ("1:ugv,2:survivor"); the mission GUI names the same two differently.
ROLE_ALIASES = {"ugv": "vehicle", "survivor": "victim"}
# The vehicle is ID 2 and the survivor ID 1 - the reverse of the ordering the
# detector's own default assumed.
ID_ROLES = {2: "vehicle", 1: "victim"}


def aligned_positions_by_role(markers):
    """Mission roles mapped to their horizontally aligned map positions.

    A live sighting is published in the SLAM map frame, but Nav2 plans on the
    grid built from the levelled cloud. Only these coordinates share a frame
    with that grid, so only these belong in a path request.
    """
    positions = {}
    for marker in markers or []:
        position = marker.get("aligned_position_m")
        if not position:
            continue
        role = ROLE_ALIASES.get(str(marker.get("role", "")), "")
        if role not in ("vehicle", "victim"):
            role = ID_ROLES.get(marker.get("marker_id"), role)
        if role in ("vehicle", "victim"):
            positions.setdefault(role, tuple(float(v) for v in position))
    return positions


# The detector writes "<role> #<aruco id>" on each marker's label.
LABEL_PATTERN = re.compile(r"^(?P<role>\S+)\s+#(?P<marker_id>\d+)$")


def marker_events(markers, timestamp):
    """Confirmed sightings, pairing each body pose with its label's role.

    The detector numbers these visualization markers by display index - body
    2k, label 2k+1 - so `Marker.id` says nothing about which ArUco marker it
    is. The role and the real id appear only in the label text, so that is
    what decides the role.
    """
    bodies = {}
    labels = {}
    for marker in markers:
        match = LABEL_PATTERN.match((getattr(marker, "text", "") or "").strip())
        if match:
            labels[marker.id // 2] = (match.group("role"),
                                      int(match.group("marker_id")))
        else:
            bodies[marker.id // 2] = marker.pose.position
    events = []
    for pair, (name, marker_id) in sorted(labels.items()):
        position = bodies.get(pair)
        if position is None:
            continue
        role = ROLE_ALIASES.get(name, name)
        if role not in ("vehicle", "victim"):
            continue
        events.append(MarkerEvent(
            role, marker_id, (position.x, position.y, position.z), timestamp))
    return events
