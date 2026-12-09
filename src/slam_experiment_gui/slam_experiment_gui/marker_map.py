"""Carry confirmed ArUco markers through the map's horizontal alignment.

Horizontal alignment levels each map_id's cloud independently and joins the
submaps at their boundary poses, so a marker must receive the transform of
the submap it was seen in -- applying anything else, or applying nothing at
all, leaves it floating next to a levelled map.

The chain is:

    marker (odom frame, stamp)
      -> map_id, from the RTAB-Map Node whose stamp is closest
      -> that node's odom -> optimized correction, when the cloud was exported
         from graph-optimized poses rather than raw odometry
      -> that submap's rotation/translation, from the alignment metadata
      -> aligned position, identical to how the submap's points were moved

The correction step is what keeps a marker on the map once loop closures are
replayed: the marker is logged in the odometry frame, and on a flight long
enough to drift, that frame is up to a metre away from where the optimized
cloud puts the same ground.

A marker whose submap was excluded from alignment (RTAB-Map keeps single-node
map IDs from odometry resets, which cannot produce a stable ground plane) has
no transform. It is reported as unaligned rather than guessed at, because a
marker placed in the wrong spot is worse than a marker that is missing.
"""
import json
import os
import sqlite3
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


ALGORITHM_VERSION = 2
#: A marker stamp further than this from any node stamp is still resolved, but
#: flagged: the submap it lands in is likely not the one it was seen in.
STAMP_TOLERANCE_S = 1.0


def _quaternion_from_matrix(matrix) -> List[float]:
    m = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        values = [
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
            0.25 * s,
        ]
    elif m[0, 0] >= m[1, 1] and m[0, 0] >= m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        values = [
            0.25 * s,
            (m[0, 1] + m[1, 0]) / s,
            (m[0, 2] + m[2, 0]) / s,
            (m[2, 1] - m[1, 2]) / s,
        ]
    elif m[1, 1] >= m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        values = [
            (m[0, 1] + m[1, 0]) / s,
            0.25 * s,
            (m[1, 2] + m[2, 1]) / s,
            (m[0, 2] - m[2, 0]) / s,
        ]
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        values = [
            (m[0, 2] + m[2, 0]) / s,
            (m[1, 2] + m[2, 1]) / s,
            0.25 * s,
            (m[1, 0] - m[0, 1]) / s,
        ]
    quaternion = np.array(values, dtype=np.float64)
    return [float(value) for value in quaternion / np.linalg.norm(quaternion)]


def _quaternion_multiply(left, right) -> List[float]:
    x1, y1, z1, w1 = np.asarray(left, dtype=np.float64).reshape(4)
    x2, y2, z2, w2 = np.asarray(right, dtype=np.float64).reshape(4)
    product = np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]
    )
    return [float(value) for value in product / np.linalg.norm(product)]


def node_stamps(database: Path) -> List[Tuple[float, int, int]]:
    """Return (stamp, node_id, map_id) for every node, ordered by stamp."""
    connection = sqlite3.connect(f"file:{Path(database)}?mode=ro", uri=True)
    try:
        rows = connection.execute(
            "SELECT stamp, id, map_id FROM Node "
            "WHERE stamp IS NOT NULL AND map_id >= 0 ORDER BY stamp"
        ).fetchall()
    finally:
        connection.close()
    return [(float(a), int(b), int(c)) for a, b, c in rows]


def resolve_submap(stamp: float, nodes: Sequence[Tuple[float, int, int]]) -> Optional[Dict]:
    """Find the map_id whose node is closest in time to a marker stamp."""
    if not nodes:
        return None
    stamps = np.fromiter((item[0] for item in nodes), dtype=np.float64, count=len(nodes))
    index = int(np.argmin(np.abs(stamps - stamp)))
    node_stamp, node_id, map_id = nodes[index]
    delta = abs(node_stamp - stamp)
    return {
        "map_id": map_id,
        "nearest_node_id": node_id,
        "nearest_node_stamp": node_stamp,
        "stamp_delta_s": float(delta),
        "within_tolerance": bool(delta <= STAMP_TOLERANCE_S),
    }


def submap_corrections(metadata: Dict, metadata_dir: Path) -> Dict[int, Dict]:
    """Load each map's per-node odom -> optimized correction, if it has one.

    A cloud exported with raw odometry poses has no correction file and needs
    none. A missing file for a map that claims one is reported by raising: a
    marker silently left in the odometry frame would sit metres off the map.
    """
    corrections: Dict[int, Dict] = {}
    for entry in metadata.get("maps", []):
        detail = entry.get("pose_correction")
        if not detail:
            continue
        path = Path(metadata_dir) / detail["file"]
        if not path.is_file():
            raise FileNotFoundError(
                f"Alignment metadata references a missing pose correction: {path}"
            )
        with np.load(path) as archive:
            corrections[int(entry["map_id"])] = {
                "stamps": archive["stamps"],
                "correction": archive["correction"],
            }
    return corrections


def correction_at(correction: Dict, stamp: float) -> np.ndarray:
    """The correction sampled at the node closest in time to a stamp."""
    stamps = correction["stamps"]
    index = int(np.argmin(np.abs(stamps - float(stamp))))
    return np.asarray(correction["correction"][index], dtype=np.float64)


def submap_transforms(metadata: Dict) -> Dict[int, Dict]:
    """Index the alignment metadata's per-map transforms by map_id."""
    transforms = {}
    for entry in metadata.get("maps", []):
        transform = entry.get("transform")
        if not transform:
            continue
        transforms[int(entry["map_id"])] = {
            "rotation": np.asarray(transform["rotation"], dtype=np.float64).reshape(3, 3),
            "translation_m": np.asarray(
                transform["translation_m"], dtype=np.float64
            ).reshape(3),
        }
    return transforms


def align_markers(
    records: Sequence[Dict],
    database: Path,
    metadata: Dict,
    metadata_dir: Optional[Path] = None,
) -> Dict:
    """Apply each marker's own submap transform. Never guesses a missing one."""
    nodes = node_stamps(database)
    transforms = submap_transforms(metadata)
    corrections = submap_corrections(
        metadata, Path(metadata_dir) if metadata_dir else Path(database).parent
    )
    excluded = {
        int(item["map_id"]): item for item in metadata.get("excluded_maps", [])
    }

    aligned: List[Dict] = []
    unaligned: List[Dict] = []
    for record in records:
        reference = record.get("reference_pose")
        if not reference:
            unaligned.append({**record, "reason": "record has no reference_pose"})
            continue
        # The marker's own window, not a single instant: use the middle of the
        # run that confirmed it.
        stamp = 0.5 * (
            float(record.get("first_stamp", 0.0)) + float(record.get("last_stamp", 0.0))
        )
        submap = resolve_submap(stamp, nodes)
        if submap is None:
            unaligned.append({**record, "reason": "database has no timestamped nodes"})
            continue

        map_id = submap["map_id"]
        transform = transforms.get(map_id)
        if transform is None:
            reason = (
                f"map_id {map_id} was excluded from horizontal alignment "
                f"({excluded.get(map_id, {}).get('node_count', '?')} nodes)"
                if map_id in excluded
                else f"map_id {map_id} has no alignment transform"
            )
            unaligned.append({**record, "submap": submap, "reason": reason})
            continue

        position = np.asarray(
            reference["position_m"], dtype=np.float64
        ).reshape(3)
        orientation = list(reference["orientation_xyzw"])
        correction = corrections.get(map_id)
        if correction is not None:
            # Same node the submap was resolved against, so the marker moves
            # exactly as the points recorded beside it did.
            matrix = correction_at(correction, submap["nearest_node_stamp"])
            position = matrix[:3, :3] @ position + matrix[:3, 3]
            orientation = _quaternion_multiply(
                _quaternion_from_matrix(matrix[:3, :3]), orientation
            )

        rotation = transform["rotation"]
        position = rotation @ position + transform["translation_m"]
        orientation = _quaternion_multiply(
            _quaternion_from_matrix(rotation), orientation
        )
        aligned.append(
            {
                "marker_id": record["marker_id"],
                "role": record.get("role", "unknown"),
                "detector": record.get("detector"),
                "confirmed_at": record.get("confirmed_at"),
                "held_seconds": record.get("held_seconds"),
                "sample_count": record.get("sample_count"),
                "position_spread_m": record.get("position_spread_m"),
                "marker_length_m": record.get("marker_length_m"),
                "submap": submap,
                "source_frame": record.get("reference_frame"),
                "source_position_m": reference["position_m"],
                "pose_correction_applied": correction is not None,
                "aligned_position_m": [float(value) for value in position],
                "aligned_orientation_xyzw": orientation,
            }
        )

    return {
        "format": "ArUco markers carried through per-submap horizontal alignment",
        "algorithm_version": ALGORITHM_VERSION,
        "transform_formula": (
            "aligned_xyz = rotation @ (correction @ reference_xyz) + translation_m"
        ),
        "database": str(Path(database).resolve()),
        "marker_count": len(aligned),
        "markers": aligned,
        "unaligned": unaligned,
    }


def place_markers_on_direct_export(
    records: Sequence[Dict], optimization: int
) -> Dict:
    """Place markers on a cloud exported straight from the database.

    Used when horizontal alignment is switched off, so there are no per-submap
    transforms to apply. Which stored pose matches the cloud depends on the
    pose mode the export used:

    * ``--opt 3`` replays each node's raw odometry pose, the same space the
      marker's reference pose was recorded in, so the marker needs no
      transform at all. Submaps from different map IDs overlap in this view,
      and the marker overlaps with them the same way -- it stays consistent
      with the cloud actually on screen.
    * ``--opt 0/1/2`` replay graph-optimized poses. The matching record is the
      map-frame pose, but that was a snapshot taken when the marker was
      confirmed; loop closures after that moved the graph underneath it, so it
      is an approximation and is labelled as one.
    """
    raw_odometry = int(optimization) == 3
    markers: List[Dict] = []
    unaligned: List[Dict] = []
    for record in records:
        if raw_odometry:
            source = record.get("reference_pose")
            frame = record.get("reference_frame")
            accuracy = "exact: same pose space as the exported cloud"
        else:
            source = record.get("map_frame")
            frame = (source or {}).get("frame_id")
            accuracy = (
                "approximate: map-frame snapshot from confirmation time, not "
                "re-optimized with the graph"
            )
        if not source:
            unaligned.append(
                {
                    **record,
                    "reason": (
                        "no map-frame pose was recorded, so the marker cannot "
                        "be placed on a graph-optimized cloud; export with raw "
                        "odometry poses (--optimization 3) instead"
                        if not raw_odometry
                        else "record has no reference_pose"
                    ),
                }
            )
            continue
        markers.append(
            {
                "marker_id": record["marker_id"],
                "role": record.get("role", "unknown"),
                "detector": record.get("detector"),
                "confirmed_at": record.get("confirmed_at"),
                "held_seconds": record.get("held_seconds"),
                "sample_count": record.get("sample_count"),
                "position_spread_m": record.get("position_spread_m"),
                "marker_length_m": record.get("marker_length_m"),
                "source_frame": frame,
                "source_position_m": source["position_m"],
                "accuracy": accuracy,
                "aligned_position_m": [float(v) for v in source["position_m"]],
                "aligned_orientation_xyzw": [
                    float(v) for v in source["orientation_xyzw"]
                ],
            }
        )
    return {
        "format": "ArUco markers placed on a directly exported cloud",
        "algorithm_version": ALGORITHM_VERSION,
        "optimization": int(optimization),
        "transform_formula": "aligned_xyz = source_xyz (no submap transform)",
        "marker_count": len(markers),
        "markers": markers,
        "unaligned": unaligned,
    }


def marker_log_candidates(database: Path) -> List[Path]:
    """Where a run's marker log may sit, newest naming convention first."""
    parent = Path(database).resolve().parent
    return [parent / "aruco_markers.jsonl", parent / "markers.jsonl"]


def find_marker_log(database: Path) -> Optional[Path]:
    for candidate in marker_log_candidates(database):
        if candidate.is_file():
            return candidate
    return None


def load_marker_records(database: Path) -> List[Dict]:
    """Read the run's confirmed markers, newest confirmation per marker ID."""
    # Imported here so the GUI package does not hard-depend on uav_aruco just
    # to open a map folder that has no markers.
    from uav_aruco.marker_log import first_per_marker, read_records

    log_path = find_marker_log(database)
    if log_path is None:
        return []
    return first_per_marker(read_records(log_path))


def _write_overlay(
    result: Dict, log_path: Path, output_dir: Path, filename: str, description: str
) -> Tuple[Path, Dict]:
    result["marker_log"] = str(log_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / filename
    temporary = output_dir / f".{output_path.name}.tmp"
    temporary.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, output_path)

    print(
        f"Placed {result['marker_count']} ArUco marker(s) {description}"
        + (
            f"; {len(result['unaligned'])} could not be placed"
            if result["unaligned"]
            else ""
        ),
        flush=True,
    )
    for item in result["unaligned"]:
        print(
            f"  marker {item.get('marker_id')} [{item.get('role')}] unplaced: "
            f"{item.get('reason')}",
            flush=True,
        )
    return output_path, result


def build_marker_overlay(
    database: Path, metadata: Dict, output_dir: Path
) -> Optional[Tuple[Path, Dict]]:
    """Write the aligned marker file next to the aligned cloud.

    Returns None when the run recorded no markers, which is normal for a SLAM
    session flown without any.
    """
    records = load_marker_records(database)
    if not records:
        return None
    return _write_overlay(
        # The pose corrections sit beside the aligned cloud, which is where
        # this overlay is written too.
        align_markers(records, database, metadata, metadata_dir=output_dir),
        find_marker_log(database),
        output_dir,
        "aligned_markers.json",
        "onto the levelled map",
    )


def build_direct_marker_overlay(
    database: Path, optimization: int, output_dir: Path
) -> Optional[Tuple[Path, Dict]]:
    """Write the marker file for a cloud exported without horizontal alignment."""
    records = load_marker_records(database)
    if not records:
        return None
    return _write_overlay(
        place_markers_on_direct_export(records, optimization),
        find_marker_log(database),
        output_dir,
        f"markers_opt{int(optimization)}.json",
        f"onto the cloud exported with --opt {int(optimization)}",
    )
