"""Generate a cached 2.5D elevation map from a horizontally aligned PLY."""

import json
import os
from pathlib import Path
from typing import Dict, Tuple

import cv2
import numpy as np

from .horizontal_alignment import Cloud, read_cloud, write_cloud


ALGORITHM_VERSION = 1
NAV2_ALGORITHM_VERSION = 3
MAX_GRID_CELLS = 25_000_000


def output_directory_name(resolution: float, min_points: int) -> str:
    return f"map_2p5d_r{resolution:.3f}_n{min_points}".replace(".", "p")


def aggregate_grid(
    aligned: np.ndarray,
    rgb: np.ndarray,
    resolution: float,
    min_points: int,
) -> Tuple[Dict[str, np.ndarray], Dict]:
    """Aggregate a horizontal cloud into one height sample per XY cell."""
    if len(aligned) == 0:
        raise RuntimeError("The horizontal cloud has no finite points")
    padding = resolution
    lower = (
        np.floor((aligned[:, :2].min(axis=0) - padding) / resolution)
        * resolution
    )
    upper = (
        np.ceil((aligned[:, :2].max(axis=0) + padding) / resolution)
        * resolution
    )
    width, height = np.ceil((upper - lower) / resolution).astype(int) + 1
    if width <= 0 or height <= 0:
        raise RuntimeError("Invalid 2.5D grid dimensions")
    if int(width) * int(height) > MAX_GRID_CELLS:
        raise RuntimeError(
            f"2.5D grid is too large: {width}x{height} cells. "
            "Check the cloud for pose outliers or use a coarser resolution."
        )

    scaled_cells = (aligned[:, :2] - lower) / resolution
    cells = np.floor(scaled_cells + 1e-6).astype(np.int64)
    inside = np.all((cells >= 0) & (cells < [width, height]), axis=1)
    cells = cells[inside]
    values = aligned[inside, 2]
    colors = rgb[inside]
    flat = cells[:, 1] * width + cells[:, 0]
    order = np.argsort(flat)
    flat = flat[order]
    values = values[order]
    colors = colors[order]
    unique, starts, counts = np.unique(flat, return_index=True, return_counts=True)

    elevation = np.full(height * width, np.nan, dtype=np.float32)
    top = np.full(height * width, np.nan, dtype=np.float32)
    roughness = np.full(height * width, np.nan, dtype=np.float32)
    density = np.zeros(height * width, dtype=np.uint16)
    color = np.zeros((height * width, 3), dtype=np.uint8)

    for key, start, count in zip(unique, starts, counts):
        density[key] = min(int(count), np.iinfo(np.uint16).max)
        if count < min_points:
            continue
        cell_height = values[start:start + count]
        low, median, high = np.percentile(cell_height, [10, 50, 90])
        elevation[key] = median
        top[key] = high
        roughness[key] = high - low
        color[key] = np.median(
            colors[start:start + count], axis=0
        ).astype(np.uint8)

    layers = {
        "elevation_m": elevation.reshape(height, width),
        "top_elevation_m": top.reshape(height, width),
        "roughness_m": roughness.reshape(height, width),
        "density": density.reshape(height, width),
        "color_rgb": color.reshape(height, width, 3),
    }
    occupied = int(np.isfinite(layers["elevation_m"]).sum())
    if occupied == 0:
        raise RuntimeError(
            "No 2.5D cells satisfied the minimum point count; lower --grid-min-points"
        )
    details = {
        "resolution_m": resolution,
        "min_points_per_cell": min_points,
        "width": int(width),
        "height": int(height),
        "lower_left_xy_m": lower.tolist(),
        "upper_right_xy_m": upper.tolist(),
        "occupied_cells": occupied,
        "coverage_fraction": float(occupied / (int(width) * int(height))),
    }
    return layers, details


def colorize(values: np.ndarray) -> Tuple[np.ndarray, Tuple[float, float]]:
    valid = np.isfinite(values)
    if not np.any(valid):
        raise RuntimeError("Cannot colorize an empty elevation layer")
    low, high = np.percentile(values[valid], [2, 98])
    if high <= low:
        high = low + 1e-6
    normalized = np.clip((values - low) * 255.0 / (high - low), 0, 255)
    normalized = np.nan_to_num(normalized).astype(np.uint8)
    bgr = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    bgr[~valid] = (24, 24, 24)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    return rgb, (float(low), float(high))


def write_png(path: Path, image: np.ndarray) -> None:
    if not cv2.imwrite(str(path), np.flipud(image)):
        raise RuntimeError(f"Could not write image: {path}")


def write_height16(path: Path, values: np.ndarray) -> Dict:
    valid = np.isfinite(values)
    minimum = float(np.nanmin(values))
    millimeters = np.rint((values - minimum) * 1000.0) + 1.0
    encoded = np.zeros(values.shape, dtype=np.uint16)
    encoded[valid] = np.clip(millimeters[valid], 1, 65535).astype(np.uint16)
    write_png(path, encoded)
    return {
        "unknown_value": 0,
        "height_m": "minimum_height_m + (value - 1) / 1000 for value > 0",
        "minimum_height_m": minimum,
    }


def _disk(cells: int) -> np.ndarray:
    return cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (2 * cells + 1, 2 * cells + 1)
    )


def map_boundary_obstacles(
    known: np.ndarray, extra_margin_cells: int = 0
) -> np.ndarray:
    """A wall along the edge of the mapped area, on the *unmapped* side.

    Nothing was observed past this edge, so the vehicle must not end up with
    its body over ground nobody has seen. Nav2 provides exactly that once the
    edge is lethal: a lethal cell inflates `robot_radius` of untraversable
    space around it, which holds the vehicle centre one robot radius inside
    the edge.

    Placing the wall on the unmapped side rather than on the mapped floor is
    the whole point. A wall drawn on the floor spends that floor twice -- once
    for the wall itself and again for the inflation the wall then radiates
    inwards -- and on a small map that is the difference between most of the
    floor being usable and almost none of it. Measured on a 2.0 x 3.4 m map,
    a 0.10 m wall on the floor left 18% of it drivable where a wall on the
    unmapped side left 31%, for identical clearance from the edge.

    Only unknown space reaching the grid border counts as the edge. Unknown
    pockets enclosed by mapped floor are occlusion holes -- the camera never
    saw that patch of an otherwise continuous surface -- and walling those off
    would carve up floor the UGV can actually drive. The grid is cropped to
    the observed extent, so the array border is itself an edge; padding the
    input with unknown makes that case fall out of the same flood fill.

    `extra_margin_cells` adds keep-out *beyond* the robot radius by eating
    into the mapped floor, for when the reconstruction near the edge is not
    trusted. It is off by default because it is expensive on a small map.
    """
    unknown = np.pad(~known, 1, constant_values=True).astype(np.uint8)
    _, labels = cv2.connectedComponents(unknown, connectivity=4)
    outside = labels == labels[0, 0]
    padded_known = np.pad(known, 1, constant_values=False)

    # One lethal cell on the unmapped side is enough; Nav2 supplies the depth.
    wall = outside & (cv2.dilate(padded_known.astype(np.uint8), _disk(1)) > 0)
    if extra_margin_cells > 0:
        inward = cv2.dilate(outside.astype(np.uint8), _disk(extra_margin_cells)) > 0
        wall = wall | (inward & padded_known)
    result = wall[1:-1, 1:-1]

    # Where mapped floor runs into the array border there is no unmapped cell
    # to carry the wall, so the outermost mapped cells have to be it.
    border = np.zeros(known.shape, dtype=bool)
    border[0, :] = border[-1, :] = True
    border[:, 0] = border[:, -1] = True
    return result | (border & known)


def classify_traversability(
    layers: Dict[str, np.ndarray],
    max_step_height: float = 0.30,
    max_roughness: float = 0.50,
    min_obstacle_cells: int = 2,
    boundary_margin_cells: int = 0,
    wall_map_edge: bool = True,
) -> Tuple[np.ndarray, Dict]:
    """Classify the 2.5D surface as a Nav2-style occupancy grid.

    The input elevation raster is already levelled per RTAB-Map map ID.  A
    slow residual bend in the reconstructed floor is therefore still
    traversable; only abrupt changes between adjacent cells and a large
    vertical spread inside one cell are treated as static obstacles.

    Returned values follow nav_msgs/OccupancyGrid conventions: unknown=-1,
    free=0, occupied=100.  Row zero is the lower (minimum Y) map row.
    """
    if max_step_height <= 0 or max_roughness <= 0:
        raise ValueError("Traversability thresholds must be positive")
    if min_obstacle_cells <= 0:
        raise ValueError("Minimum obstacle component size must be positive")

    elevation = layers["elevation_m"]
    roughness = layers["roughness_m"]
    if elevation.ndim != 2 or roughness.shape != elevation.shape:
        raise ValueError("Elevation and roughness must be matching 2-D arrays")

    known = np.isfinite(elevation)
    obstacle = known & np.isfinite(roughness) & (roughness > max_roughness)

    # Mark both sides of an abrupt edge.  This keeps a vertical object top
    # from becoming a tiny free island and is later expanded by Nav2's robot
    # footprint/inflation layer rather than by this static-map conversion.
    for axis in (0, 1):
        lower = np.take(elevation, range(elevation.shape[axis] - 1), axis=axis)
        upper = np.take(elevation, range(1, elevation.shape[axis]), axis=axis)
        jump = (
            np.isfinite(lower)
            & np.isfinite(upper)
            & (np.abs(upper - lower) > max_step_height)
        )
        lower_slice = [slice(None), slice(None)]
        upper_slice = [slice(None), slice(None)]
        lower_slice[axis] = slice(0, -1)
        upper_slice[axis] = slice(1, None)
        obstacle[tuple(lower_slice)] |= jump
        obstacle[tuple(upper_slice)] |= jump

    removed_cells = 0
    if min_obstacle_cells > 1 and np.any(obstacle):
        component_count, labels, stats, _ = cv2.connectedComponentsWithStats(
            obstacle.astype(np.uint8), connectivity=8
        )
        keep = np.zeros(component_count, dtype=bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_obstacle_cells
        filtered = keep[labels]
        removed_cells = int(obstacle.sum() - filtered.sum())
        obstacle = filtered

    # Applied after the noise filter so the edge wall, which is large by
    # construction, cannot rescue speckles that touch it.
    boundary = (
        map_boundary_obstacles(known, boundary_margin_cells)
        if wall_map_edge
        else np.zeros(known.shape, dtype=bool)
    )

    occupancy = np.full(elevation.shape, -1, dtype=np.int8)
    occupancy[known] = 0
    occupancy[obstacle] = 100
    occupancy[boundary] = 100
    details = {
        "unknown_cells": int((occupancy < 0).sum()),
        "free_cells": int((occupancy == 0).sum()),
        "occupied_cells": int((occupancy == 100).sum()),
        "max_step_height_m": max_step_height,
        "max_roughness_m": max_roughness,
        "min_obstacle_component_cells": min_obstacle_cells,
        "removed_isolated_obstacle_cells": removed_cells,
        "boundary_margin_cells": int(boundary_margin_cells),
        "boundary_obstacle_cells": int(boundary.sum()),
        "boundary_mapped_cells_consumed": int((boundary & known).sum()),
    }
    return occupancy, details


def _write_binary_pgm(path: Path, occupancy: np.ndarray) -> None:
    """Write occupancy using the ROS map_server trinary pixel convention."""
    pixels = np.full(occupancy.shape, 205, dtype=np.uint8)
    pixels[occupancy == 0] = 254
    pixels[occupancy == 100] = 0
    # Image row zero is the top, while our grid row zero is minimum Y.
    pixels = np.flipud(pixels)
    header = f"P5\n{pixels.shape[1]} {pixels.shape[0]}\n255\n".encode("ascii")
    temporary = path.with_name(f".{path.name}.tmp")
    with temporary.open("wb") as stream:
        stream.write(header)
        stream.write(pixels.tobytes())
    os.replace(temporary, path)


def _nav2_cache_key(
    height_map_path: Path,
    max_step_height: float,
    max_roughness: float,
    min_obstacle_cells: int,
    boundary_margin_m: float,
) -> Dict:
    stat = height_map_path.stat()
    return {
        "algorithm_version": NAV2_ALGORITHM_VERSION,
        "source_size": stat.st_size,
        "source_mtime_ns": stat.st_mtime_ns,
        "max_step_height_m": max_step_height,
        "max_roughness_m": max_roughness,
        "min_obstacle_component_cells": min_obstacle_cells,
        "boundary_margin_m": boundary_margin_m,
    }


def build_nav2_map(
    map_2p5d_dir: Path,
    max_step_height: float = 0.30,
    max_roughness: float = 0.50,
    min_obstacle_cells: int = 2,
    boundary_margin_m: float = 0.0,
    regenerate: bool = False,
) -> Tuple[Path, Dict]:
    """Convert cached 2.5D layers to a map_server PGM/YAML pair.

    `boundary_margin_m` walls off a band just inside the edge of the mapped
    area, because nothing was observed beyond that edge and the planner should
    not route through it.

    The wall is drawn on the unmapped side, so by default it costs no mapped
    floor: the keep-out is exactly the robot_radius Nav2 inflates around any
    lethal cell, which is the clearance the vehicle physically needs.
    `boundary_margin_m` buys keep-out beyond that by eating mapped floor, and
    is expensive on a small map -- see map_boundary_obstacles.
    """
    map_2p5d_dir = map_2p5d_dir.resolve()
    height_map_path = map_2p5d_dir / "height_map.npz"
    source_metadata_path = map_2p5d_dir / "metadata.json"
    if not height_map_path.is_file() or not source_metadata_path.is_file():
        raise FileNotFoundError(
            f"2.5D products are incomplete in {map_2p5d_dir}"
        )
    if max_step_height <= 0 or max_roughness <= 0:
        raise ValueError("Traversability thresholds must be positive")
    if min_obstacle_cells <= 0:
        raise ValueError("Minimum obstacle component size must be positive")
    if boundary_margin_m < 0:
        raise ValueError("Boundary margin cannot be negative")

    yaml_path = map_2p5d_dir / "nav2_map.yaml"
    pgm_path = map_2p5d_dir / "nav2_map.pgm"
    metadata_path = map_2p5d_dir / "nav2_map_metadata.json"
    cache_key = _nav2_cache_key(
        height_map_path,
        max_step_height,
        max_roughness,
        min_obstacle_cells,
        boundary_margin_m,
    )
    if (
        not regenerate
        and yaml_path.is_file()
        and pgm_path.is_file()
        and metadata_path.is_file()
    ):
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            if metadata.get("cache_key") == cache_key:
                print(f"Using cached Nav2 map: {yaml_path}", flush=True)
                return yaml_path, metadata
        except (OSError, json.JSONDecodeError):
            pass

    print("Generating Nav2 2-D traversability map...", flush=True)
    source_metadata = json.loads(source_metadata_path.read_text(encoding="utf-8"))
    with np.load(height_map_path) as archive:
        layers = {
            "elevation_m": archive["elevation_m"],
            "roughness_m": archive["roughness_m"],
        }
        resolution = float(archive["resolution_m"])
        lower_left = archive["lower_left_xy_m"].astype(float)
    occupancy, classification = classify_traversability(
        layers,
        max_step_height=max_step_height,
        max_roughness=max_roughness,
        min_obstacle_cells=min_obstacle_cells,
        boundary_margin_cells=int(round(boundary_margin_m / resolution)),
    )
    classification["boundary_margin_m"] = boundary_margin_m
    consumed = classification["boundary_mapped_cells_consumed"]
    reclaimable = classification["free_cells"] + consumed
    if reclaimable > 0:
        lost = consumed / reclaimable
        classification["boundary_free_loss_fraction"] = float(lost)
        if lost > 0.20:
            print(
                f"Warning: --boundary-margin {boundary_margin_m:.2f} m gave up "
                f"{lost * 100:.0f}% of the mapped floor on a "
                f"{occupancy.shape[1] * resolution:.1f} x "
                f"{occupancy.shape[0] * resolution:.1f} m map, on top of the "
                "robot_radius Nav2 already keeps clear of the edge. Lower it "
                "if the planner cannot find a route.",
                flush=True,
            )

    _write_binary_pgm(pgm_path, occupancy)
    yaml_text = (
        "image: nav2_map.pgm\n"
        "mode: trinary\n"
        f"resolution: {resolution:.9g}\n"
        f"origin: [{lower_left[0]:.9g}, {lower_left[1]:.9g}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
    temporary_yaml = map_2p5d_dir / ".nav2_map.yaml.tmp"
    temporary_yaml.write_text(yaml_text, encoding="utf-8")
    os.replace(temporary_yaml, yaml_path)

    preview = np.zeros((*occupancy.shape, 3), dtype=np.uint8)
    preview[occupancy < 0] = (96, 96, 96)
    preview[occupancy == 0] = (255, 255, 255)
    preview[occupancy == 100] = (0, 0, 0)
    write_png(map_2p5d_dir / "nav2_traversability.png", preview)

    metadata = {
        "format": "Nav2 trinary occupancy map from a 2.5D elevation grid",
        "source_2p5d_metadata": str(source_metadata_path),
        "source_cloud": source_metadata.get("source_cloud"),
        "cache_key": cache_key,
        "map_yaml": str(yaml_path),
        "map_image": str(pgm_path),
        "preview_image": str(map_2p5d_dir / "nav2_traversability.png"),
        "resolution_m": resolution,
        "origin_xy_yaw": [float(lower_left[0]), float(lower_left[1]), 0.0],
        "width": int(occupancy.shape[1]),
        "height": int(occupancy.shape[0]),
        "classification": classification,
        "pixel_encoding": {"occupied": 0, "unknown": 205, "free": 254},
        "array_orientation": (
            "Occupancy row index increases with +Y; PGM rows are vertically "
            "flipped for ROS map_server."
        ),
    }
    temporary_metadata = map_2p5d_dir / ".nav2_map_metadata.json.tmp"
    temporary_metadata.write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    os.replace(temporary_metadata, metadata_path)
    print(f"Nav2 map ready: {yaml_path}", flush=True)
    return yaml_path, metadata


def surface_cloud(
    layers: Dict[str, np.ndarray],
    grid: Dict,
    colors: np.ndarray,
) -> Cloud:
    elevation = layers["elevation_m"]
    valid_y, valid_x = np.nonzero(np.isfinite(elevation))
    lower = np.asarray(grid["lower_left_xy_m"])
    resolution = float(grid["resolution_m"])
    xyz = np.column_stack(
        [
            lower[0] + (valid_x + 0.5) * resolution,
            lower[1] + (valid_y + 0.5) * resolution,
            elevation[valid_y, valid_x],
        ]
    )
    normals = np.zeros((len(xyz), 3), dtype=np.float64)
    normals[:, 2] = 1.0
    return Cloud(
        xyz=xyz,
        rgb=colors[valid_y, valid_x],
        normals=normals,
        curvature=layers["roughness_m"][valid_y, valid_x].astype(np.float64),
    )


def _cache_key(cloud_path: Path, resolution: float, min_points: int) -> Dict:
    stat = cloud_path.stat()
    return {
        "algorithm_version": ALGORITHM_VERSION,
        "source_size": stat.st_size,
        "source_mtime_ns": stat.st_mtime_ns,
        "resolution_m": resolution,
        "min_points_per_cell": min_points,
    }


def build_2p5d_map(
    cloud_path: Path,
    output_dir: Path,
    resolution: float = 0.05,
    min_points: int = 2,
    regenerate: bool = False,
) -> Tuple[Path, Dict]:
    """Create a 2.5D surface and raster products from a horizontal cloud."""
    cloud_path = cloud_path.resolve()
    output_dir = output_dir.resolve()
    if not cloud_path.is_file():
        raise FileNotFoundError(cloud_path)
    if resolution <= 0 or min_points <= 0:
        raise ValueError("Grid resolution and minimum points must be positive")
    output_dir.mkdir(parents=True, exist_ok=True)
    surface_path = output_dir / "surface_2p5d.ply"
    metadata_path = output_dir / "metadata.json"
    cache_key = _cache_key(cloud_path, resolution, min_points)
    if not regenerate and surface_path.is_file() and metadata_path.is_file():
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            if metadata.get("cache_key") == cache_key:
                print(f"Using cached 2.5D map: {surface_path}", flush=True)
                return surface_path, metadata
        except (OSError, json.JSONDecodeError):
            pass

    print(f"Generating {resolution:.3f} m 2.5D elevation grid...", flush=True)
    cloud = read_cloud(cloud_path)
    layers, grid = aggregate_grid(
        cloud.xyz, cloud.rgb, resolution=resolution, min_points=min_points
    )
    elevation_rgb, elevation_range = colorize(layers["elevation_m"])
    roughness_rgb, roughness_range = colorize(layers["roughness_m"])

    np.savez_compressed(
        output_dir / "height_map.npz",
        **layers,
        resolution_m=np.float64(resolution),
        lower_left_xy_m=np.asarray(grid["lower_left_xy_m"]),
    )
    write_png(
        output_dir / "elevation_color.png",
        cv2.cvtColor(elevation_rgb, cv2.COLOR_RGB2BGR),
    )
    write_png(
        output_dir / "roughness_color.png",
        cv2.cvtColor(roughness_rgb, cv2.COLOR_RGB2BGR),
    )
    orthophoto = cv2.cvtColor(layers["color_rgb"], cv2.COLOR_RGB2BGR)
    orthophoto[~np.isfinite(layers["elevation_m"])] = (24, 24, 24)
    write_png(output_dir / "color_orthophoto.png", orthophoto)
    height16 = write_height16(
        output_dir / "elevation_16bit.png", layers["elevation_m"]
    )

    height_surface = surface_cloud(layers, grid, elevation_rgb)
    rgb_surface = surface_cloud(layers, grid, layers["color_rgb"])
    write_cloud(surface_path, height_surface)
    write_cloud(output_dir / "surface_2p5d_rgb.ply", rgb_surface)

    valid_heights = layers["elevation_m"][np.isfinite(layers["elevation_m"])]
    metadata = {
        "format": "2.5D elevation map from horizontally aligned RTAB-Map cloud",
        "source_cloud": str(cloud_path),
        "cache_key": cache_key,
        "source_point_count": int(len(cloud.xyz)),
        "surface_point_count": int(len(height_surface.xyz)),
        "grid": grid,
        "elevation_m_percentiles": {
            key: float(value)
            for key, value in zip(
                ("min", "p02", "p05", "p50", "p95", "p98", "max"),
                np.percentile(valid_heights, [0, 2, 5, 50, 95, 98, 100]),
            )
        },
        "elevation_color_range_m": list(elevation_range),
        "roughness_color_range_m": list(roughness_range),
        "elevation_16bit_encoding": height16,
        "rviz_surface": str(surface_path),
        "rgb_surface": str(output_dir / "surface_2p5d_rgb.ply"),
        "array_orientation": (
            "NPZ row index increases with +Y; PNG files are vertically flipped "
            "so +Y points upward on screen."
        ),
    }
    temporary_metadata = output_dir / ".metadata.json.tmp"
    temporary_metadata.write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    os.replace(temporary_metadata, metadata_path)
    print(f"2.5D map ready: {surface_path}", flush=True)
    return surface_path, metadata
