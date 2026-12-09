import json
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Tuple


@dataclass
class MissionContext:
    mission_id: str
    root: Path
    # As sighted live, in the SLAM map frame.
    vehicle_position_map: Optional[Tuple[float, float, float]] = None
    victim_position_map: Optional[Tuple[float, float, float]] = None
    # As carried through horizontal alignment, in the frame Nav2 plans in.
    vehicle_position_aligned: Optional[Tuple[float, float, float]] = None
    victim_position_aligned: Optional[Tuple[float, float, float]] = None
    #: Map-frame [x, y] points the planned route has to pass through, in
    #: order. Nav2 returns the cheapest route, which is not always the one the
    #: mission wants, and no cost setting can express "around, not through".
    #: Empty plans start straight to the goal, as before.
    via_points: List[Tuple[float, float]] = field(default_factory=list)
    outputs: dict = field(default_factory=dict)

    @classmethod
    def create(cls, missions_root: Path, via_points=()):
        mission_id = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        root = missions_root / mission_id
        for child in ("slam", "map", "navigation", "bag"):
            (root / child).mkdir(parents=True, exist_ok=True)
        result = cls(mission_id, root, via_points=[
            [float(point[0]), float(point[1])] for point in via_points
        ])
        result.save()
        return result

    @staticmethod
    def load_via_points(path: Path):
        """Read the route's via points from a JSON list of [x, y] pairs.

        A missing or unreadable file is not an error: the mission then plans
        straight to the survivor, which is the right fallback for a field the
        operator has not laid out a route through.
        """
        try:
            payload = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return []
        points = payload.get("via_points") if isinstance(payload, dict) else payload
        if not isinstance(points, list):
            return []
        result = []
        for point in points:
            try:
                result.append((float(point[0]), float(point[1])))
            except (TypeError, ValueError, IndexError, KeyError):
                return []
        return result

    @property
    def database(self):
        return self.root / "slam" / "rtabmap.db"

    @property
    def bag(self):
        """Recording directory, named after the run like the SLAM session.

        `ros2 bag record -o` refuses an existing directory, so only the parent
        is created up front.
        """
        return self.root / "bag" / self.mission_id

    def save(self):
        payload = asdict(self)
        payload["root"] = str(self.root)
        (self.root / "mission.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
