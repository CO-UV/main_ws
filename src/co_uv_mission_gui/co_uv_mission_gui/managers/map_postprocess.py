"""Finite map post-processing command built from the existing SLAM GUI code."""
import argparse
import json
from pathlib import Path

from slam_experiment_gui.elevation_map import (
    build_2p5d_map, build_nav2_map, output_directory_name,
)
from slam_experiment_gui.horizontal_alignment import DEFAULT_OPTIMIZATION
from slam_experiment_gui.map_cloud_viewer import (
    build_horizontal_cloud, build_marker_overlay,
)


def marker_positions(markers):
    """The XY of every marker that alignment could place on the map."""
    return [
        (position[0], position[1])
        for marker in markers
        if (position := marker.get("aligned_position_m"))
    ]


def process(database: Path, output_root: Path,
            optimization: int = DEFAULT_OPTIMIZATION):
    if not database.is_file():
        raise FileNotFoundError(database)
    aligned_dir = output_root / "map" / "horizontal_aligned_auto"
    cloud, alignment = build_horizontal_cloud(
        database, aligned_dir, decimation=4, voxel=0.03,
        max_range=5.0, regenerate=False, optimization=optimization,
    )
    marker_overlay = build_marker_overlay(database, alignment, aligned_dir)
    markers = marker_overlay[1].get("markers", []) if marker_overlay else []
    grid_dir = output_root / "navigation" / output_directory_name(0.05, 2)
    flattened, metadata = build_2p5d_map(
        cloud, grid_dir, resolution=0.05, min_points=2, regenerate=False,
    )
    # The rover and the survivor stand on the ground, so the map is right to
    # see them and a route still has to start at one and end at the other.
    map_yaml, nav_metadata = build_nav2_map(
        grid_dir, markers=marker_positions(markers),
    )
    manifest = {
        "optimization": int(optimization),
        "raw_aligned_cloud": str(cloud),
        "flattened_cloud": str(flattened),
        "map_yaml": str(map_yaml),
        "map_metadata": metadata,
        "navigation_metadata": nav_metadata,
        "markers": markers,
    }
    path = output_root / "map" / "postprocess.json"
    path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("database", type=Path)
    parser.add_argument("output_root", type=Path)
    parser.add_argument(
        "--optimization", type=int, choices=(0, 1, 2, 3),
        default=DEFAULT_OPTIMIZATION,
    )
    args = parser.parse_args(argv)
    process(
        args.database.resolve(), args.output_root.resolve(), args.optimization
    )


if __name__ == "__main__":
    main()
