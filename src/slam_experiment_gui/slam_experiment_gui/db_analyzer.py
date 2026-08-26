"""Read-only post-run analysis of an RTAB-Map SQLite database."""

import sqlite3
from pathlib import Path
from typing import Any, Dict, List, Set, Tuple


LINK_TYPES = {
    0: "neighbor",
    1: "global_closure",
    2: "local_space_closure",
    3: "local_time_closure",
    4: "user_closure",
    5: "virtual_closure",
    6: "neighbor_merged",
    7: "pose_prior",
    8: "landmark",
    9: "gravity",
}


def analyze_database(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        raise FileNotFoundError(path)
    connection = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        node_count, first_stamp, last_stamp = connection.execute(
            "SELECT COUNT(*), MIN(stamp), MAX(stamp) FROM Node"
        ).fetchone()
        maps: List[Dict[str, Any]] = []
        rows = connection.execute(
            "SELECT map_id,COUNT(*),MIN(id),MAX(id),MIN(stamp),MAX(stamp) "
            "FROM Node GROUP BY map_id ORDER BY map_id"
        )
        for map_id, count, first_node, last_node, start, end in rows:
            maps.append(
                {
                    "map_id": map_id,
                    "node_count": count,
                    "first_node": first_node,
                    "last_node": last_node,
                    "duration_seconds": max(
                        0.0, (end or 0.0) - (start or 0.0)
                    ),
                }
            )

        link_counts = {
            LINK_TYPES.get(kind, str(kind)): count
            for kind, count in connection.execute(
                "SELECT type,COUNT(*) FROM Link GROUP BY type ORDER BY type"
            )
        }
        cross_map: Set[Tuple[int, int, int]] = set()
        query = (
            "SELECT a.map_id,b.map_id,l.type FROM Link l "
            "JOIN Node a ON a.id=l.from_id JOIN Node b ON b.id=l.to_id "
            "WHERE a.map_id<>b.map_id"
        )
        for left, right, kind in connection.execute(query):
            a, b = sorted((left, right))
            cross_map.add((a, b, kind))

        return {
            "database": str(path),
            "size_bytes": path.stat().st_size,
            "node_count": node_count,
            "duration_seconds": max(
                0.0, (last_stamp or 0.0) - (first_stamp or 0.0)
            ),
            "map_count": len(maps),
            "reset_count": max(0, len(maps) - 1),
            "maps": maps,
            "link_counts": link_counts,
            "cross_map_links": [
                {
                    "left_map": left,
                    "right_map": right,
                    "type": LINK_TYPES.get(kind, str(kind)),
                }
                for left, right, kind in sorted(cross_map)
            ],
        }
    finally:
        connection.close()
