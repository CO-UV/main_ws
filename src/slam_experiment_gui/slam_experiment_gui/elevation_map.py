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
#: Radius of the disk that estimates the ground under each cell. It has to be
#: wider than the obstacles being looked for, or an obstacle becomes its own
#: ground and disappears. 0.30 m clears a traffic cone lying on its side.
GROUND_RADIUS_M = 0.30
#: Radius cleared around each confirmed ArUco marker. The rover and the
#: survivor are objects standing on the ground, so the height rule marks the
#: cells they occupy: the vehicle becomes an obstacle in its own map and the
#: goal is never free space. Wide enough to free the body under a marker,
#: tight enough to leave a cone standing beside one.
MARKER_CLEARANCE_M = 0.35
#: How far a surface must stand above that ground to be an obstacle. A cone on
#: its side peaks around 0.25 m, but only at its peak: most of its footprint
#: sits between 0.05 and 0.15 m, so a threshold set at the peak marks the tip
#: and leaves the body free. Measured over 21 fallen cones in
#: 2026-09-03_07-39-31, as the fraction of each cone's footprint marked:
#:
#:   0.20 m -> 39%      0.15 m -> 61%      0.12 m -> 74%      0.10 m -> 82%
#:
#: with cells away from any cone going 1.2% -> 1.3% -> 1.7% -> 1.9% of the
#: map.
#:
#: 0.13 marks a fallen cone down to nearly flat, which is what the mission
#: needs seen, and it is also low enough to mark the UGV and the survivor
#: themselves -- both stand more than 0.13 m off the ground. Start and goal
#: therefore land on obstacles in their own map, and whatever consumes this
#: has to allow them to sit a little off their markers.
MIN_OBSTACLE_HEIGHT_M = 0.13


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


def height_above_ground(
    surface: np.ndarray, known: np.ndarray, radius_cells: int
) -> np.ndarray:
    """How far each cell's surface stands above the ground beneath it.

    A grey-scale morphological opening -- erode, then dilate, with a disk
    wider than the object -- strips anything narrower than the disk off the
    surface and leaves the ground it was standing on. The difference is the
    object's own height, measured against its own surroundings rather than
    against one plane fitted to the whole map, so a slow bend in the
    reconstructed floor does not register and a low object on a sloping
    stretch still does.

    Unknown cells enter the erosion as +inf, so a hole in the map can never
    pull the ground estimate down and invent an obstacle beside itself.
    """
    if radius_cells < 1:
        raise ValueError("Ground radius must cover at least one cell")
    element = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (2 * radius_cells + 1, 2 * radius_cells + 1)
    )
    filled = np.where(known, surface, np.inf).astype(np.float32)
    eroded = cv2.erode(filled, element)
    # A window with nothing known in it erodes to +inf. Dropping it to -inf
    # keeps the dilation from spreading that emptiness over real ground.
    eroded = np.where(np.isfinite(eroded), eroded, -np.inf)
    ground = cv2.dilate(eroded, element)
    height = np.where(known & np.isfinite(ground), surface - ground, np.nan)
    return height.astype(np.float64)


def marker_clearance_mask(
    shape: Tuple[int, int],
    lower_left: np.ndarray,
    resolution: float,
    markers,
    radius: float,
) -> np.ndarray:
    """Cells within `radius` of a confirmed marker's XY position.

    The markers stand on the two things the mission has to plan between, and
    both are objects the height rule is right to see. Clearing a disc around
    each is what lets a route start at the rover and end at the survivor.
    """
    cleared = np.zeros(shape, dtype=bool)
    if radius <= 0:
        return cleared
    height, width = shape
    rows, columns = np.mgrid[0:height, 0:width]
    centre_x = lower_left[0] + (columns + 0.5) * resolution
    centre_y = lower_left[1] + (rows + 0.5) * resolution
    for x, y in markers:
        cleared |= (centre_x - float(x)) ** 2 + (
            centre_y - float(y)
        ) ** 2 <= radius * radius
    return cleared


def classify_traversability(
    layers: Dict[str, np.ndarray],
    max_step_height: float = 0.30,
    max_roughness: float = 0.50,
    min_obstacle_cells: int = 2,
    min_obstacle_height: float = MIN_OBSTACLE_HEIGHT_M,
    ground_radius_cells: int = 6,
    cleared: np.ndarray = None,
) -> Tuple[np.ndarray, Dict]:
    """Classify the 2.5D surface as a Nav2-style occupancy grid.

    The input elevation raster is already levelled per RTAB-Map map ID.  A
    slow residual bend in the reconstructed floor is therefore still
    traversable.  Three things make a cell an obstacle:

    * an abrupt change in height between neighbouring cells,
    * a large vertical spread inside one cell, and
    * a surface standing above the ground around it.

    `cleared` exempts cells from all three. It carries the discs around the
    confirmed markers: the rover and the survivor are real objects and the
    rules are right to see them, but a route has to be able to start at one
    and finish at the other.

    The first two only see an object by its edges or its sides, so they find
    a standing cone and miss the same cone lying on its side: it is barely a
    step up, and it is flat enough inside a cell.  The third measures the
    object against the ground under it and catches it.

    Returned values follow nav_msgs/OccupancyGrid conventions: unknown=-1,
    free=0, occupied=100.  Row zero is the lower (minimum Y) map row.
    """
    if max_step_height <= 0 or max_roughness <= 0:
        raise ValueError("Traversability thresholds must be positive")
    if min_obstacle_cells <= 0:
        raise ValueError("Minimum obstacle component size must be positive")
    if min_obstacle_height <= 0:
        raise ValueError("Minimum obstacle height must be positive")

    elevation = layers["elevation_m"]
    roughness = layers["roughness_m"]
    if elevation.ndim != 2 or roughness.shape != elevation.shape:
        raise ValueError("Elevation and roughness must be matching 2-D arrays")

    known = np.isfinite(elevation)
    obstacle = known & np.isfinite(roughness) & (roughness > max_roughness)

    # The top of each cell, not its median: a cone lying across a cell
    # boundary only fills part of the cell, and the median averages it away
    # against the road beside it.
    surface = layers.get("top_elevation_m")
    if surface is None:
        surface = elevation
    height = height_above_ground(surface, known, ground_radius_cells)
    standing = np.isfinite(height) & (height > min_obstacle_height)
    obstacle |= standing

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

    # Before the component filter, so clearing a marker cannot leave a stub
    # of its object behind as an isolated island the filter then keeps.
    cleared_cells = 0
    if cleared is not None:
        if cleared.shape != elevation.shape:
            raise ValueError("Cleared mask must match the elevation grid")
        cleared_cells = int((obstacle & cleared).sum())
        obstacle = obstacle & ~cleared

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

    occupancy = np.full(elevation.shape, -1, dtype=np.int8)
    occupancy[known] = 0
    occupancy[obstacle] = 100
    details = {
        "unknown_cells": int((occupancy < 0).sum()),
        "free_cells": int((occupancy == 0).sum()),
        "occupied_cells": int((occupancy == 100).sum()),
        "max_step_height_m": max_step_height,
        "max_roughness_m": max_roughness,
        "min_obstacle_component_cells": min_obstacle_cells,
        "min_obstacle_height_m": min_obstacle_height,
        "ground_radius_cells": int(ground_radius_cells),
        "standing_above_ground_cells": int(standing.sum()),
        "cleared_around_markers_cells": cleared_cells,
        "removed_isolated_obstacle_cells": removed_cells,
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
    min_obstacle_height: float,
    ground_radius: float,
    markers,
    marker_clearance: float,
) -> Dict:
    stat = height_map_path.stat()
    return {
        "algorithm_version": NAV2_ALGORITHM_VERSION,
        "source_size": stat.st_size,
        "source_mtime_ns": stat.st_mtime_ns,
        "max_step_height_m": max_step_height,
        "max_roughness_m": max_roughness,
        "min_obstacle_component_cells": min_obstacle_cells,
        "min_obstacle_height_m": min_obstacle_height,
        "ground_radius_m": ground_radius,
        "marker_clearance_m": marker_clearance,
        "marker_positions_xy_m": [
            [round(float(x), 4), round(float(y), 4)] for x, y in markers
        ],
    }


def build_nav2_map(
    map_2p5d_dir: Path,
    max_step_height: float = 0.30,
    max_roughness: float = 0.50,
    min_obstacle_cells: int = 2,
    regenerate: bool = False,
    min_obstacle_height: float = MIN_OBSTACLE_HEIGHT_M,
    ground_radius: float = GROUND_RADIUS_M,
    markers=(),
    marker_clearance: float = MARKER_CLEARANCE_M,
) -> Tuple[Path, Dict]:
    """Convert cached 2.5D layers to a map_server PGM/YAML pair."""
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
    if min_obstacle_height <= 0 or ground_radius <= 0:
        raise ValueError("Obstacle height and ground radius must be positive")
    if marker_clearance < 0:
        raise ValueError("Marker clearance cannot be negative")
    markers = [(float(x), float(y)) for x, y in markers]

    yaml_path = map_2p5d_dir / "nav2_map.yaml"
    pgm_path = map_2p5d_dir / "nav2_map.pgm"
    metadata_path = map_2p5d_dir / "nav2_map_metadata.json"
    cache_key = _nav2_cache_key(
        height_map_path,
        max_step_height,
        max_roughness,
        min_obstacle_cells,
        min_obstacle_height,
        ground_radius,
        markers,
        marker_clearance,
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
            "top_elevation_m": archive["top_elevation_m"],
        }
        resolution = float(archive["resolution_m"])
        lower_left = archive["lower_left_xy_m"].astype(float)
    occupancy, classification = classify_traversability(
        layers,
        max_step_height=max_step_height,
        max_roughness=max_roughness,
        min_obstacle_cells=min_obstacle_cells,
        min_obstacle_height=min_obstacle_height,
        ground_radius_cells=max(1, int(round(ground_radius / resolution))),
        cleared=marker_clearance_mask(
            layers["elevation_m"].shape,
            lower_left,
            resolution,
            markers,
            marker_clearance,
        ),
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
        "ground_radius_m": ground_radius,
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
