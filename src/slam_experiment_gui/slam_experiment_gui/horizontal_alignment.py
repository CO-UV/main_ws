"""Automatic per-map horizontal alignment for RTAB-Map databases."""

import json
import os
import sqlite3
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


ALGORITHM_VERSION = 2
#: rtabmap-export --opt: 0=full global, 1=iterative global, 2=stored poses,
#: 3=raw odometry. Anything but 3 replays the pose graph, so the loop closures
#: RTAB-Map found are actually used and the floor stops drifting apart on a
#: long flight. 3 was the original choice and it costs ~2 m of height drift
#: over 90 s of camera-only odometry.
DEFAULT_OPTIMIZATION = 1
PLY_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("red", "u1"),
        ("green", "u1"),
        ("blue", "u1"),
        ("nx", "<f4"),
        ("ny", "<f4"),
        ("nz", "<f4"),
        ("curvature", "<f4"),
    ]
)
EXPECTED_PROPERTIES = [
    ("float", "x"),
    ("float", "y"),
    ("float", "z"),
    ("uchar", "red"),
    ("uchar", "green"),
    ("uchar", "blue"),
    ("float", "nx"),
    ("float", "ny"),
    ("float", "nz"),
    ("float", "curvature"),
]


@dataclass(frozen=True)
class Submap:
    map_id: int
    node_count: int
    first_node_id: int
    last_node_id: int
    first_position: np.ndarray
    last_position: np.ndarray


@dataclass
class Cloud:
    xyz: np.ndarray
    rgb: np.ndarray
    normals: np.ndarray
    curvature: np.ndarray


def position_from_pose(pose: bytes) -> np.ndarray:
    values = np.frombuffer(pose, dtype="<f4")
    if len(values) != 12:
        raise RuntimeError(f"Unsupported RTAB-Map pose blob size: {len(pose)}")
    return values[[3, 7, 11]].astype(np.float64)


def discover_submaps(database: Path) -> List[Submap]:
    """Return ordered map IDs having usable first and last odometry poses."""
    connection = sqlite3.connect(f"file:{database}?mode=ro", uri=True)
    try:
        groups = connection.execute(
            "SELECT map_id, count(*) FROM Node "
            "WHERE map_id >= 0 GROUP BY map_id ORDER BY min(id)"
        ).fetchall()
        result = []
        for map_id, node_count in groups:
            first = connection.execute(
                "SELECT id, pose FROM Node WHERE map_id=? AND pose IS NOT NULL "
                "ORDER BY id LIMIT 1",
                (map_id,),
            ).fetchone()
            last = connection.execute(
                "SELECT id, pose FROM Node WHERE map_id=? AND pose IS NOT NULL "
                "ORDER BY id DESC LIMIT 1",
                (map_id,),
            ).fetchone()
            if first is None or last is None:
                continue
            result.append(
                Submap(
                    map_id=int(map_id),
                    node_count=int(node_count),
                    first_node_id=int(first[0]),
                    last_node_id=int(last[0]),
                    first_position=position_from_pose(first[1]),
                    last_position=position_from_pose(last[1]),
                )
            )
        return result
    finally:
        connection.close()


def select_submaps(submaps: Sequence[Submap], minimum_nodes: int = 2) -> List[Submap]:
    """Drop reset-only map IDs, but keep a lone one-node database usable."""
    selected = [item for item in submaps if item.node_count >= minimum_nodes]
    if not selected and submaps:
        selected = [max(submaps, key=lambda item: item.node_count)]
    return selected


def _existing_tables(connection: sqlite3.Connection) -> set:
    return {
        row[0]
        for row in connection.execute(
            "SELECT name FROM sqlite_master WHERE type='table'"
        )
    }


def create_submap_database(
    source: Path, target: Path, map_id: int, keep_optimized: bool = False
) -> None:
    """Create a consistent temporary DB containing only one map ID.

    The stored optimized poses cover every map ID, so they no longer match a
    database filtered down to one. They are cleared unless the caller asks to
    keep them, which only ``--opt 2`` (replay the stored poses) needs.
    """
    source_connection = sqlite3.connect(f"file:{source}?mode=ro", uri=True)
    target_connection = sqlite3.connect(target)
    try:
        source_connection.backup(target_connection)
    finally:
        source_connection.close()
        target_connection.close()

    connection = sqlite3.connect(target)
    try:
        connection.execute("PRAGMA foreign_keys=OFF")
        tables = _existing_tables(connection)
        connection.execute("BEGIN IMMEDIATE")
        if "Link" in tables:
            connection.execute(
                "DELETE FROM Link WHERE "
                "from_id IN (SELECT id FROM Node WHERE map_id!=?) OR "
                "to_id IN (SELECT id FROM Node WHERE map_id!=?)",
                (map_id, map_id),
            )
        for table, column in (
            ("Feature", "node_id"),
            ("GlobalDescriptor", "node_id"),
            ("Statistics", "id"),
            ("Data", "id"),
        ):
            if table in tables:
                connection.execute(
                    f"DELETE FROM {table} WHERE {column} IN "
                    "(SELECT id FROM Node WHERE map_id!=?)",
                    (map_id,),
                )
        connection.execute("DELETE FROM Node WHERE map_id!=?", (map_id,))

        if "Admin" in tables and not keep_optimized:
            columns = {
                row[1] for row in connection.execute("PRAGMA table_info(Admin)")
            }
            optimized = sorted(name for name in columns if name.startswith("opt_"))
            if optimized:
                assignments = ", ".join(f'"{name}"=NULL' for name in optimized)
                connection.execute(f"UPDATE Admin SET {assignments}")
        if "Info" in tables:
            columns = {
                row[1] for row in connection.execute("PRAGMA table_info(Info)")
            }
            if "last_sign_added" in columns:
                connection.execute(
                    "UPDATE Info SET last_sign_added=(SELECT max(id) FROM Node)"
                )
        connection.commit()
        check = connection.execute("PRAGMA quick_check").fetchone()[0]
        if check != "ok":
            raise RuntimeError(f"Filtered map {map_id} DB failed quick_check: {check}")
    finally:
        connection.close()


def export_submap_command(
    database: Path,
    output_dir: Path,
    output_name: str,
    decimation: int,
    voxel: float,
    max_range: float,
    optimization: int = DEFAULT_OPTIMIZATION,
) -> List[str]:
    return [
        "rtabmap-export",
        "--cloud",
        # Export the poses that assembled this cloud in the same pass. A marker
        # is logged in the odometry frame, so moving it onto an optimized cloud
        # needs both pose spaces for the node it was seen at.
        "--poses",
        "--poses_format",
        "10",
        "--opt",
        str(int(optimization)),
        "--decimation",
        str(decimation),
        "--voxel",
        str(voxel),
        "--max_range",
        str(max_range),
        "--output",
        output_name,
        "--output_dir",
        str(output_dir),
        str(database),
    ]


#: Exported pose stamps are printed with six decimals, so a match against the
#: database's full-precision stamp is never exact.
STAMP_MATCH_S = 1e-3


def _matrix_from_quaternion(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = np.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise RuntimeError("Cannot build a rotation from a zero quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def read_exported_poses(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """Read a ``--poses_format 10`` file as stamps and 4x4 matrices."""
    values = np.loadtxt(path, comments="#", ndmin=2)
    if len(values) == 0:
        raise RuntimeError(f"No poses were exported: {path}")
    if values.shape[1] != 8:
        raise RuntimeError(f"Unsupported pose file layout: {path}")
    stamps = values[:, 0].astype(np.float64)
    matrices = np.tile(np.eye(4), (len(values), 1, 1))
    matrices[:, :3, 3] = values[:, 1:4]
    for index, row in enumerate(values):
        matrices[index, :3, :3] = _matrix_from_quaternion(*row[4:8])
    order = np.argsort(stamps)
    return stamps[order], matrices[order]


def odometry_poses(database: Path, map_id: int) -> Tuple[np.ndarray, np.ndarray]:
    """Read one map ID's raw odometry poses as stamps and 4x4 matrices."""
    connection = sqlite3.connect(f"file:{database}?mode=ro", uri=True)
    try:
        rows = connection.execute(
            "SELECT stamp, pose FROM Node WHERE map_id=? AND pose IS NOT NULL "
            "ORDER BY stamp",
            (map_id,),
        ).fetchall()
    finally:
        connection.close()
    stamps = np.array([float(row[0]) for row in rows], dtype=np.float64)
    matrices = np.tile(np.eye(4), (len(rows), 1, 1))
    for index, (_, blob) in enumerate(rows):
        values = np.frombuffer(blob, dtype="<f4")
        if len(values) != 12:
            raise RuntimeError(f"Unsupported RTAB-Map pose blob size: {len(blob)}")
        matrices[index, :3, :4] = values.reshape(3, 4).astype(np.float64)
    return stamps, matrices


def pose_corrections(
    odometry: Tuple[np.ndarray, np.ndarray],
    optimized: Tuple[np.ndarray, np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Per-node ``optimized = correction @ odometry`` transforms.

    This is the map->odom correction the pose graph applied, sampled at each
    node. Nodes the export dropped, and nodes whose stamps do not line up, are
    left out rather than paired with the wrong pose.
    """
    odometry_stamps, odometry_poses_ = odometry
    optimized_stamps, optimized_poses = optimized
    if len(odometry_stamps) == 0 or len(optimized_stamps) == 0:
        return np.empty(0), np.empty((0, 4, 4))
    nearest = np.searchsorted(odometry_stamps, optimized_stamps).clip(
        1, len(odometry_stamps) - 1
    )
    left = np.abs(optimized_stamps - odometry_stamps[nearest - 1])
    right = np.abs(optimized_stamps - odometry_stamps[nearest])
    index = np.where(left <= right, nearest - 1, nearest)
    matched = np.minimum(left, right) <= STAMP_MATCH_S
    correction = (
        optimized_poses[matched] @ np.linalg.inv(odometry_poses_[index[matched]])
    )
    return optimized_stamps[matched], correction


def read_cloud(path: Path) -> Cloud:
    with path.open("rb") as stream:
        vertex_count: Optional[int] = None
        properties = []
        in_vertices = False
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"Invalid PLY header: {path}")
            text = line.decode("ascii").strip()
            if text == "format binary_little_endian 1.0":
                pass
            elif text.startswith("format "):
                raise RuntimeError("Only binary little-endian PLY is supported")
            elif text.startswith("element vertex "):
                vertex_count = int(text.split()[-1])
                in_vertices = True
            elif text.startswith("element "):
                in_vertices = False
            elif in_vertices and text.startswith("property "):
                properties.append(tuple(text.split()[1:]))
            elif text == "end_header":
                break

        if vertex_count is None or properties != EXPECTED_PROPERTIES:
            raise RuntimeError(f"Unsupported PLY vertex layout: {properties}")
        records = np.fromfile(stream, dtype=PLY_DTYPE, count=vertex_count)
        if len(records) != vertex_count:
            raise RuntimeError(f"Truncated PLY vertex data: {path}")

    xyz = np.column_stack([records[name] for name in ("x", "y", "z")])
    finite = np.all(np.isfinite(xyz), axis=1)
    return Cloud(
        xyz=xyz[finite].astype(np.float64),
        rgb=np.column_stack(
            [records[name] for name in ("red", "green", "blue")]
        )[finite].copy(),
        normals=np.column_stack(
            [records[name] for name in ("nx", "ny", "nz")]
        )[finite].astype(np.float64),
        curvature=np.asarray(records["curvature"])[finite].astype(np.float64),
    )


def write_cloud(path: Path, cloud: Cloud) -> None:
    count = len(cloud.xyz)
    if not (
        len(cloud.rgb) == count
        and len(cloud.normals) == count
        and len(cloud.curvature) == count
    ):
        raise ValueError("Cloud arrays must have the same length")
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        "comment Automatically leveled RTAB-Map submap cloud\n"
        f"element vertex {count}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "property float nx\nproperty float ny\nproperty float nz\n"
        "property float curvature\nend_header\n"
    ).encode("ascii")
    records = np.empty(count, dtype=PLY_DTYPE)
    for index, name in enumerate(("x", "y", "z")):
        records[name] = cloud.xyz[:, index]
    for index, name in enumerate(("red", "green", "blue")):
        records[name] = cloud.rgb[:, index]
    for index, name in enumerate(("nx", "ny", "nz")):
        records[name] = cloud.normals[:, index]
    records["curvature"] = cloud.curvature
    with path.open("wb") as stream:
        stream.write(header)
        stream.write(records.tobytes())


def fit_horizontal_rotation(xyz: np.ndarray) -> Tuple[np.ndarray, Dict]:
    """Fit a clipped global plane and return a raw-to-horizontal rotation."""
    if len(xyz) < 3:
        raise RuntimeError("At least three finite points are required")
    mask = np.ones(len(xyz), dtype=bool)
    coefficient = np.zeros(3)
    residual = np.zeros(len(xyz))
    for _ in range(6):
        if int(mask.sum()) < 3:
            raise RuntimeError("Too few plane inliers")
        design = np.column_stack(
            [xyz[mask, 0], xyz[mask, 1], np.ones(int(mask.sum()))]
        )
        coefficient = np.linalg.lstsq(design, xyz[mask, 2], rcond=None)[0]
        predicted = (
            coefficient[0] * xyz[:, 0]
            + coefficient[1] * xyz[:, 1]
            + coefficient[2]
        )
        residual = xyz[:, 2] - predicted
        center = float(np.median(residual[mask]))
        sigma = float(1.4826 * np.median(np.abs(residual[mask] - center)))
        mask = np.abs(residual - center) <= max(0.08, 2.5 * sigma)

    z_axis = np.array([-coefficient[0], -coefficient[1], 1.0])
    z_axis /= np.linalg.norm(z_axis)
    if z_axis[2] < 0:
        z_axis *= -1
    raw_x = np.array([1.0, 0.0, 0.0])
    x_axis = raw_x - np.dot(raw_x, z_axis) * z_axis
    if np.linalg.norm(x_axis) < 1e-9:
        raw_x = np.array([0.0, 1.0, 0.0])
        x_axis = raw_x - np.dot(raw_x, z_axis) * z_axis
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    rotation = np.vstack([x_axis, y_axis, z_axis])
    diagnostics = {
        "method": "six-pass clipped z=ax+by+c regression",
        "z_equals_ax_plus_by_plus_c": coefficient.tolist(),
        "normal_xyz": z_axis.tolist(),
        "tilt_deg": float(
            np.degrees(np.arccos(np.clip(z_axis[2], -1.0, 1.0)))
        ),
        "inlier_fraction": float(mask.mean()),
        "residual_m_percentiles": {
            key: float(value)
            for key, value in zip(
                ("min", "p05", "p50", "p95", "max"),
                np.percentile(residual, [0, 5, 50, 95, 100]),
            )
        },
    }
    return rotation, diagnostics


def transform_cloud(cloud: Cloud, rotation: np.ndarray, translation: np.ndarray) -> Cloud:
    xyz = (rotation @ cloud.xyz.T).T + translation
    normals = (rotation @ np.nan_to_num(cloud.normals).T).T
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-12
    normals[valid] /= lengths[valid, None]
    normals[~valid] = 0.0
    return Cloud(xyz, cloud.rgb, normals, cloud.curvature)


def merge_clouds(clouds: Sequence[Cloud]) -> Cloud:
    if not clouds:
        raise RuntimeError("No clouds were exported from the selected map IDs")
    return Cloud(
        xyz=np.vstack([cloud.xyz for cloud in clouds]),
        rgb=np.vstack([cloud.rgb for cloud in clouds]),
        normals=np.vstack([cloud.normals for cloud in clouds]),
        curvature=np.concatenate([cloud.curvature for cloud in clouds]),
    )


def horizontal_output_stem(
    decimation: int,
    voxel: float,
    max_range: float,
    optimization: int = DEFAULT_OPTIMIZATION,
) -> str:
    """Name the products after every setting that changes them.

    The optimization level belongs in the name: it moves every point in the
    cloud, and without it a rebuild at a different level silently reuses the
    previous level's files.
    """
    return (
        f"horizontal_opt{int(optimization)}_d{decimation}"
        f"_v{voxel:.3f}_r{max_range:.3f}"
    ).replace(".", "p")


def _cache_key(
    database: Path,
    decimation: int,
    voxel: float,
    max_range: float,
    optimization: int,
) -> Dict:
    stat = database.stat()
    return {
        "algorithm_version": ALGORITHM_VERSION,
        "database_size": stat.st_size,
        "database_mtime_ns": stat.st_mtime_ns,
        "decimation": decimation,
        "voxel_m": voxel,
        "max_range_m": max_range,
        "optimization": int(optimization),
    }


def build_horizontal_cloud(
    database: Path,
    output_dir: Path,
    decimation: int = 4,
    voxel: float = 0.03,
    max_range: float = 5.0,
    regenerate: bool = False,
    optimization: int = DEFAULT_OPTIMIZATION,
) -> Tuple[Path, Dict]:
    """Export, level and join all useful map IDs, with a persistent cache."""
    database = database.resolve()
    output_dir = output_dir.resolve()
    if not database.is_file():
        raise FileNotFoundError(database)
    if decimation < 1 or voxel < 0 or max_range < 0:
        raise ValueError("Invalid cloud export settings")
    if int(optimization) not in (0, 1, 2, 3):
        raise ValueError("Optimization must be one of 0, 1, 2 or 3")
    output_dir.mkdir(parents=True, exist_ok=True)

    stem = horizontal_output_stem(decimation, voxel, max_range, optimization)
    merged_path = output_dir / f"{stem}_merged.ply"
    metadata_path = output_dir / f"{stem}.json"
    cache_key = _cache_key(
        database, decimation, voxel, max_range, optimization
    )
    if not regenerate and merged_path.is_file() and metadata_path.is_file():
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            if metadata.get("cache_key") == cache_key:
                print(f"Using cached horizontal cloud: {merged_path}", flush=True)
                return merged_path, metadata
        except (OSError, json.JSONDecodeError):
            pass

    discovered = discover_submaps(database)
    selected = select_submaps(discovered)
    if not selected:
        raise RuntimeError("The database has no map IDs with usable odometry poses")

    print(
        "Horizontal alignment map IDs: "
        + ", ".join(f"{item.map_id}({item.node_count} nodes)" for item in selected),
        flush=True,
    )
    metadata_maps = []
    aligned_clouds = []
    previous_last_aligned = None

    with tempfile.TemporaryDirectory(prefix=".horizontal_build_", dir=output_dir) as temp:
        temporary = Path(temp)
        for submap in selected:
            filtered_db = temporary / f"map_{submap.map_id}.db"
            create_submap_database(
                database,
                filtered_db,
                submap.map_id,
                keep_optimized=int(optimization) == 2,
            )
            raw_name = f"map_{submap.map_id}_raw"
            print(f"Exporting map ID {submap.map_id}...", flush=True)
            subprocess.run(
                export_submap_command(
                    filtered_db,
                    temporary,
                    raw_name,
                    decimation,
                    voxel,
                    max_range,
                    optimization,
                ),
                check=True,
            )
            raw_path = temporary / f"{raw_name}_cloud.ply"
            if not raw_path.is_file():
                print(f"Skipping map ID {submap.map_id}: no cloud", flush=True)
                continue
            raw_cloud = read_cloud(raw_path)
            if len(raw_cloud.xyz) < 3:
                print(f"Skipping map ID {submap.map_id}: fewer than 3 points", flush=True)
                continue

            # The cloud is assembled from the exported poses, so the join
            # between submaps and the markers must ride those same poses --
            # not the raw odometry the Node table still stores.
            exported = read_exported_poses(temporary / f"{raw_name}_poses.txt")
            correction_metadata = None
            first_position = submap.first_position
            last_position = submap.last_position
            if int(optimization) != 3:
                first_position = exported[1][0][:3, 3]
                last_position = exported[1][-1][:3, 3]
                stamps, corrections = pose_corrections(
                    odometry_poses(database, submap.map_id), exported
                )
                if not len(stamps):
                    raise RuntimeError(
                        f"Map ID {submap.map_id}: no exported pose matched a "
                        "database node stamp, so markers could not be moved "
                        "onto the optimized cloud"
                    )
                correction_name = f"{stem}_map{submap.map_id}_poses.npz"
                np.savez_compressed(
                    temporary / correction_name,
                    stamps=stamps,
                    correction=corrections,
                )
                os.replace(
                    temporary / correction_name, output_dir / correction_name
                )
                shift = np.linalg.norm(corrections[:, :3, 3], axis=1)
                correction_metadata = {
                    "formula": (
                        "optimized_xyz = correction @ odometry_xyz, taken at "
                        "the node nearest in time"
                    ),
                    "optimization": int(optimization),
                    "file": correction_name,
                    "node_count": int(len(stamps)),
                    "position_shift_m_percentiles": {
                        key: float(value)
                        for key, value in zip(
                            ("min", "p50", "p95", "max"),
                            np.percentile(shift, [0, 50, 95, 100]),
                        )
                    },
                }

            rotation, plane = fit_horizontal_rotation(raw_cloud.xyz)
            if previous_last_aligned is None:
                translation = np.zeros(3)
                join = None
            else:
                translation = previous_last_aligned - rotation @ first_position
                join = {
                    "previous_aligned_last_position_m": previous_last_aligned.tolist(),
                    "current_raw_first_node": submap.first_node_id,
                    "current_raw_first_position_m": first_position.tolist(),
                }
            aligned = transform_cloud(raw_cloud, rotation, translation)
            previous_last_aligned = rotation @ last_position + translation
            aligned_clouds.append(aligned)

            map_output_name = f"{stem}_map{submap.map_id}.ply"
            temporary_map_output = temporary / map_output_name
            write_cloud(temporary_map_output, aligned)
            os.replace(temporary_map_output, output_dir / map_output_name)
            metadata_maps.append(
                {
                    "map_id": submap.map_id,
                    "node_count": submap.node_count,
                    "first_node_id": submap.first_node_id,
                    "last_node_id": submap.last_node_id,
                    "point_count": int(len(aligned.xyz)),
                    "plane": plane,
                    "pose_correction": correction_metadata,
                    "transform": {
                        "formula": "aligned_xyz = rotation @ raw_xyz + translation_m",
                        "rotation": rotation.tolist(),
                        "translation_m": translation.tolist(),
                    },
                    "join": join,
                    "output": map_output_name,
                }
            )

        merged = merge_clouds(aligned_clouds)
        temporary_merged = temporary / merged_path.name
        write_cloud(temporary_merged, merged)
        os.replace(temporary_merged, merged_path)

    selected_ids = {item.map_id for item in selected}
    excluded = [
        {"map_id": item.map_id, "node_count": item.node_count}
        for item in discovered
        if item.map_id not in selected_ids
    ]
    metadata = {
        "format": "automatically leveled RTAB-Map submaps",
        "database": str(database),
        "cache_key": cache_key,
        "optimization": int(optimization),
        "join_policy": (
            "Each map is leveled independently; consecutive last/first exported "
            "positions are translated to the same aligned point."
        ),
        "maps": metadata_maps,
        "excluded_maps": excluded,
        "point_count": int(len(merged.xyz)),
        "output": str(merged_path),
    }
    temporary_metadata = output_dir / f".{metadata_path.name}.tmp"
    temporary_metadata.write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    os.replace(temporary_metadata, metadata_path)
    print(f"Horizontal cloud ready: {merged_path}", flush=True)
    return merged_path, metadata
