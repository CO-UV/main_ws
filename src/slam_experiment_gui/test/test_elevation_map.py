import json

import numpy as np
import pytest

from slam_experiment_gui.elevation_map import (
    aggregate_grid,
    build_2p5d_map,
    build_nav2_map,
    classify_traversability,
    height_above_ground,
    marker_clearance_mask,
    output_directory_name,
)
from slam_experiment_gui.horizontal_alignment import Cloud, read_cloud, write_cloud


def test_aggregate_grid_uses_median_height_and_minimum_count():
    xyz = np.array(
        [
            [0.01, 0.01, 1.0],
            [0.02, 0.02, 3.0],
            [0.11, 0.01, 8.0],
        ]
    )
    rgb = np.array([[10, 20, 30], [30, 40, 50], [90, 90, 90]], dtype=np.uint8)

    layers, details = aggregate_grid(xyz, rgb, resolution=0.1, min_points=2)

    valid = layers["elevation_m"][np.isfinite(layers["elevation_m"])]
    assert valid.tolist() == [2.0]
    assert details["occupied_cells"] == 1
    assert layers["density"].max() == 2


def test_build_2p5d_map_writes_surface_rasters_and_cache(tmp_path, capsys):
    x, y = np.meshgrid(np.linspace(0, 0.9, 10), np.linspace(0, 0.9, 10))
    xyz = np.column_stack([x.ravel(), y.ravel(), 0.2 * x.ravel()])
    count = len(xyz)
    cloud = Cloud(
        xyz=xyz,
        rgb=np.column_stack(
            [
                np.linspace(0, 255, count, dtype=np.uint8),
                np.full(count, 100, dtype=np.uint8),
                np.full(count, 200, dtype=np.uint8),
            ]
        ),
        normals=np.tile([0.0, 0.0, 1.0], (count, 1)),
        curvature=np.zeros(count),
    )
    source = tmp_path / "horizontal.ply"
    output = tmp_path / "map_2p5d"
    write_cloud(source, cloud)

    surface, metadata = build_2p5d_map(
        source, output, resolution=0.1, min_points=1
    )
    cached_surface, cached_metadata = build_2p5d_map(
        source, output, resolution=0.1, min_points=1
    )

    assert surface == cached_surface
    assert metadata == cached_metadata
    assert metadata["source_point_count"] == count
    assert metadata["surface_point_count"] == count
    assert len(read_cloud(surface).xyz) == count
    assert (output / "surface_2p5d_rgb.ply").is_file()
    assert (output / "height_map.npz").is_file()
    assert (output / "elevation_color.png").is_file()
    assert (output / "roughness_color.png").is_file()
    assert (output / "elevation_16bit.png").is_file()
    assert (output / "color_orthophoto.png").is_file()
    assert json.loads((output / "metadata.json").read_text()) == metadata
    assert "Using cached 2.5D map" in capsys.readouterr().out


def test_output_directory_name_is_stable():
    assert output_directory_name(0.05, 2) == "map_2p5d_r0p050_n2"


def test_traversability_keeps_gradual_floor_and_marks_abrupt_step():
    elevation = np.zeros((5, 6), dtype=np.float32)
    elevation[:, 1] = 0.02
    elevation[:, 2] = 0.04
    elevation[2, 4] = 0.55
    elevation[0, 5] = np.nan
    roughness = np.zeros_like(elevation)

    occupancy, details = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        max_step_height=0.30,
        max_roughness=0.50,
        min_obstacle_cells=1,
    )

    assert occupancy[0, 0] == 0
    assert occupancy[2, 4] == 100
    assert occupancy[0, 5] == -1
    assert details["occupied_cells"] > 0
    assert details["free_cells"] > details["occupied_cells"]


def test_build_nav2_map_writes_map_server_files(tmp_path):
    x, y = np.meshgrid(np.linspace(0, 0.9, 10), np.linspace(0, 0.9, 10))
    xyz = np.column_stack([x.ravel(), y.ravel(), 0.1 * x.ravel()])
    cloud = Cloud(
        xyz=xyz,
        rgb=np.full((len(xyz), 3), 150, dtype=np.uint8),
        normals=np.tile([0.0, 0.0, 1.0], (len(xyz), 1)),
        curvature=np.zeros(len(xyz)),
    )
    source = tmp_path / "horizontal.ply"
    output = tmp_path / "map_2p5d"
    write_cloud(source, cloud)
    build_2p5d_map(source, output, resolution=0.1, min_points=1)

    yaml_path, metadata = build_nav2_map(output)
    cached_yaml, cached_metadata = build_nav2_map(output)

    assert yaml_path == cached_yaml
    assert metadata == cached_metadata
    yaml_text = yaml_path.read_text(encoding="utf-8")
    assert "image: nav2_map.pgm" in yaml_text
    assert "resolution: 0.1" in yaml_text
    assert "mode: trinary" in yaml_text
    assert (output / "nav2_map.pgm").is_file()
    assert (output / "nav2_traversability.png").is_file()
    assert metadata["classification"]["free_cells"] == len(xyz)


def flat_grid(size=41, value=0.0):
    return np.full((size, size), value, dtype=np.float32)


def test_height_above_ground_measures_an_object_not_the_floor_it_stands_on():
    surface = flat_grid()
    surface[20:24, 20:24] = 0.25
    known = np.ones_like(surface, dtype=bool)

    height = height_above_ground(surface, known, radius_cells=6)

    assert np.isclose(height[21, 21], 0.25, atol=1e-6)
    assert np.isclose(height[5, 5], 0.0, atol=1e-6)


def test_height_above_ground_ignores_a_slope():
    # A ramp climbing 2 cm per cell is 0.8 m tall end to end, and none of it
    # is an obstacle. Measuring against one global plane would call the far
    # end a wall.
    surface = (np.arange(41, dtype=np.float32) * 0.02)[None, :].repeat(41, 0)
    known = np.ones_like(surface, dtype=bool)

    height = height_above_ground(surface, known, radius_cells=6)

    assert np.nanmax(height) < 0.13


def test_height_above_ground_does_not_invent_an_obstacle_beside_a_hole():
    surface = flat_grid()
    known = np.ones_like(surface, dtype=bool)
    known[10:20, 10:20] = False
    surface[~known] = np.nan

    height = height_above_ground(surface, known, radius_cells=6)

    assert np.nanmax(height) < 1e-6


def test_a_low_flat_object_is_an_obstacle_even_without_a_step_or_roughness():
    # A cone on its side: 0.25 m tall, so no 0.30 m step, and flat enough
    # across a cell that its roughness stays well under the threshold.
    elevation = flat_grid()
    elevation[20:23, 18:26] = 0.25
    roughness = np.zeros_like(elevation)

    edges_only, _ = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        min_obstacle_cells=1,
        min_obstacle_height=1e6,
    )
    occupancy, details = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        min_obstacle_cells=1,
    )

    assert not (edges_only == 100).any()
    assert occupancy[21, 21] == 100
    assert occupancy[5, 5] == 0
    assert details["standing_above_ground_cells"] > 0


def test_the_top_of_a_cell_is_what_stands_above_the_ground():
    # The object covers part of each cell, so the median height barely moves
    # while the top of the cell carries its full height.
    elevation = flat_grid()
    elevation[20:23, 18:26] = 0.05
    top = flat_grid()
    top[20:23, 18:26] = 0.25
    roughness = np.zeros_like(elevation)

    occupancy, _ = classify_traversability(
        {
            "elevation_m": elevation,
            "roughness_m": roughness,
            "top_elevation_m": top,
        },
        min_obstacle_cells=1,
    )

    assert occupancy[21, 21] == 100


def test_a_ground_radius_narrower_than_the_object_hides_it():
    elevation = flat_grid()
    elevation[15:28, 15:28] = 0.25
    roughness = np.zeros_like(elevation)

    occupancy, _ = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        min_obstacle_cells=1,
        ground_radius_cells=2,
    )

    # Only the object's own rim survives the opening; its middle became its
    # own ground. This is why the radius has to exceed the obstacle width.
    assert occupancy[21, 21] == 0


def test_the_clearance_mask_covers_a_disc_around_each_marker():
    mask = marker_clearance_mask(
        (5, 5), np.array([0.0, 0.0]), 1.0, [(0.5, 0.5), (4.5, 4.5)], 1.0)

    assert mask[0, 0] and mask[4, 4]
    assert mask[0, 1] and mask[1, 0]
    assert not mask[2, 2]
    assert not mask[0, 4]


def test_no_markers_clears_nothing():
    mask = marker_clearance_mask((3, 3), np.array([0.0, 0.0]), 1.0, [], 1.0)
    assert not mask.any()


def test_a_zero_radius_clears_nothing():
    mask = marker_clearance_mask(
        (3, 3), np.array([0.0, 0.0]), 1.0, [(1.5, 1.5)], 0.0)
    assert not mask.any()


def test_the_object_under_a_marker_stops_being_an_obstacle():
    # The rover and the survivor stand on the ground, so the height rule is
    # right to see them -- and a route still has to start at one and end at
    # the other.
    elevation = flat_grid()
    elevation[19:23, 19:23] = 0.40
    roughness = np.zeros_like(elevation)
    layers = {"elevation_m": elevation, "roughness_m": roughness}

    seen, _ = classify_traversability(layers, min_obstacle_cells=1)
    cleared_mask = marker_clearance_mask(
        elevation.shape, np.array([0.0, 0.0]), 0.05, [(1.05, 1.05)], 0.35)
    freed, details = classify_traversability(
        layers, min_obstacle_cells=1, cleared=cleared_mask)

    assert seen[21, 21] == 100
    assert freed[21, 21] == 0
    assert details["cleared_around_markers_cells"] > 0


def test_clearing_leaves_an_obstacle_outside_the_disc_standing():
    elevation = flat_grid()
    elevation[19:23, 19:23] = 0.40   # under the marker
    elevation[19:23, 32:36] = 0.40   # a cone 0.6 m away
    roughness = np.zeros_like(elevation)
    cleared_mask = marker_clearance_mask(
        elevation.shape, np.array([0.0, 0.0]), 0.05, [(1.05, 1.05)], 0.35)

    freed, _ = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        min_obstacle_cells=1, cleared=cleared_mask)

    assert freed[21, 21] == 0
    assert freed[21, 33] == 100


def test_a_cleared_cell_with_no_data_stays_unknown():
    elevation = flat_grid()
    elevation[21, 21] = np.nan
    roughness = np.zeros_like(elevation)
    cleared_mask = marker_clearance_mask(
        elevation.shape, np.array([0.0, 0.0]), 0.05, [(1.05, 1.05)], 0.35)

    freed, _ = classify_traversability(
        {"elevation_m": elevation, "roughness_m": roughness},
        min_obstacle_cells=1, cleared=cleared_mask)

    assert freed[21, 21] == -1


def test_a_mismatched_clearance_mask_is_refused():
    elevation = flat_grid()
    with pytest.raises(ValueError):
        classify_traversability(
            {"elevation_m": elevation, "roughness_m": np.zeros_like(elevation)},
            cleared=np.zeros((3, 3), dtype=bool))
