"""Append-only record of confirmed markers, written beside the RTAB-Map DB.

One JSON object per line, flushed and fsynced on write: a SLAM run that is
killed mid-session still leaves every marker confirmed before that point
readable, which a rewritten JSON array would not.

Coordinate frames -- the important part
---------------------------------------
`reference_frame` (odom) is the canonical record. RTAB-Map's cloud export uses
raw odometry poses (`rtabmap-export --opt 3`), so a marker stored in the odom
frame lives in exactly the same space as the exported submap cloud and can be
carried through horizontal alignment with that submap's own rotation and
translation.

`map_frame` is the graph-optimized pose. It is what RViz shows during the run,
but loop closures move it relative to the exported cloud, so it must not be
used to place markers on a post-processed map. It is stored for reference
only.
"""
import json
import os
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np


SCHEMA_VERSION = 1


def _pose(position, orientation) -> Dict:
    return {
        "position_m": [float(value) for value in np.asarray(position).reshape(3)],
        "orientation_xyzw": [
            float(value) for value in np.asarray(orientation).reshape(4)
        ],
    }


def confirmation_record(
    confirmation,
    role: str,
    reference_frame: str,
    detector: str,
    marker_length_m: float,
    map_frame: Optional[str] = None,
    map_position=None,
    map_orientation=None,
    confirmed_at: Optional[str] = None,
    map_pose_at_stamp: bool = True,
) -> Dict:
    """Build the dictionary written for one confirmed marker."""
    record = {
        "schema_version": SCHEMA_VERSION,
        "marker_id": int(confirmation.marker_id),
        "role": role,
        "detector": detector,
        "marker_length_m": float(marker_length_m),
        "confirmed_at": confirmed_at,
        "first_stamp": float(confirmation.first_stamp),
        "last_stamp": float(confirmation.last_stamp),
        "held_seconds": float(confirmation.held_seconds),
        "sample_count": int(confirmation.sample_count),
        "position_spread_m": float(confirmation.position_spread_m),
        "orientation_spread_deg": float(confirmation.orientation_spread_deg),
        "pnp_range_m": confirmation.pnp_range_m,
        "depth_range_m": confirmation.depth_range_m,
        "reference_frame": reference_frame,
        "reference_pose": _pose(
            confirmation.position_m, confirmation.orientation_xyzw
        ),
        "map_frame": None,
    }
    if map_frame is not None and map_position is not None:
        note = (
            "graph-optimized pose, for live display only; post-processed "
            "maps must be placed from reference_pose"
        )
        if not map_pose_at_stamp:
            note += (
                "; taken from the latest correction rather than the one at "
                "this sighting's stamp"
            )
        record["map_frame"] = {
            "frame_id": map_frame,
            "note": note,
            "at_sighting_stamp": bool(map_pose_at_stamp),
            **_pose(map_position, map_orientation),
        }
    return record


def append_record(path: Path, record: Dict) -> None:
    """Append one record durably."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    line = json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n"
    with path.open("a", encoding="utf-8") as stream:
        stream.write(line)
        stream.flush()
        os.fsync(stream.fileno())


def read_records(path: Path) -> List[Dict]:
    """Read every well-formed record, skipping partial trailing lines."""
    path = Path(path)
    if not path.is_file():
        return []
    records = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(record, dict) and "marker_id" in record:
            records.append(record)
    return records


def latest_per_marker(records: List[Dict]) -> List[Dict]:
    """Keep the most recent confirmation of each marker ID in a legacy log.

    Kept for inspecting logs produced before marker IDs became session-locked.
    Live and post-processed map display intentionally uses first_per_marker().
    """
    newest: Dict[int, Dict] = {}
    for record in records:
        marker_id = record.get("marker_id")
        previous = newest.get(marker_id)
        if previous is None or record.get("last_stamp", 0.0) >= previous.get(
            "last_stamp", 0.0
        ):
            newest[marker_id] = record
    return [newest[key] for key in sorted(newest)]


def first_per_marker(records: List[Dict]) -> List[Dict]:
    """Keep the first confirmation of each marker ID.

    New detector sessions only confirm an ID once. This also makes older logs
    containing duplicate confirmations safe: a later, untransformable record
    cannot replace the first stable RViz/map anchor.
    """
    first: Dict[int, Dict] = {}
    for record in records:
        marker_id = int(record.get("marker_id"))
        if marker_id not in first:
            first[marker_id] = record
    return [first[key] for key in sorted(first)]
