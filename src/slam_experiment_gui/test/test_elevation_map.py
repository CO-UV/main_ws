import json

import numpy as np

from slam_experiment_gui.elevation_map import (
    aggregate_grid,
    build_2p5d_map,
    build_nav2_map,
    classify_traversability,
    map_boundary_obstacles,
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
        # This grid is all border, so the edge wall would hide what is being
        # tested here: the step and roughness classification itself.
        wall_map_edge=False,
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

    # Boundary padding off, so this stays a test of the flat-surface
    # classification rather than of the no-go band.
    yaml_path, metadata = build_nav2_map(output, boundary_margin_m=0.0)
    cached_yaml, cached_metadata = build_nav2_map(output, boundary_margin_m=0.0)

    assert yaml_path == cached_yaml
    assert metadata == cached_metadata
    yaml_text = yaml_path.read_text(encoding="utf-8")
    assert "image: nav2_map.pgm" in yaml_text
    assert "resolution: 0.1" in yaml_text
    assert "mode: trinary" in yaml_text
    assert (output / "nav2_map.pgm").is_file()
    assert (output / "nav2_traversability.png").is_file()
    assert metadata["classification"]["free_cells"] == len(xyz)


def test_boundary_padding_is_on_by_default_and_invalidates_the_cache(tmp_path):
    xyz = np.array(
        [[x * 0.1, y * 0.1, 0.0] for y in range(20) for x in range(20)],
        dtype=np.float64,
    )
    cloud = Cloud(
        xyz=xyz,
        rgb=np.full((len(xyz), 3), 200, dtype=np.uint8),
        normals=np.tile([0.0, 0.0, 1.0], (len(xyz), 1)),
        curvature=np.zeros(len(xyz)),
    )
    source = tmp_path / "horizontal.ply"
    output = tmp_path / "map_2p5d"
    write_cloud(source, cloud)
    build_2p5d_map(source, output, resolution=0.1, min_points=1)

    _, default_metadata = build_nav2_map(output)
    assert default_metadata["classification"]["boundary_obstacle_cells"] > 0
    # By default the wall costs no mapped floor at all.
    assert default_metadata["classification"]["boundary_mapped_cells_consumed"] == 0
    assert default_metadata["classification"]["boundary_margin_m"] == 0.0

    # A different margin must not be served from the previous run's cache.
    _, wider = build_nav2_map(output, boundary_margin_m=0.5)
    assert (
        wider["classification"]["boundary_mapped_cells_consumed"]
        > default_metadata["classification"]["boundary_mapped_cells_consumed"]
    )


def test_a_negative_boundary_margin_is_rejected(tmp_path):
    xyz = np.array(
        [[x * 0.1, y * 0.1, 0.0] for y in range(10) for x in range(10)],
        dtype=np.float64,
    )
    cloud = Cloud(
        xyz=xyz,
        rgb=np.full((len(xyz), 3), 200, dtype=np.uint8),
        normals=np.tile([0.0, 0.0, 1.0], (len(xyz), 1)),
        curvature=np.zeros(len(xyz)),
    )
    source = tmp_path / "horizontal.ply"
    output = tmp_path / "map_2p5d"
    write_cloud(source, cloud)
    build_2p5d_map(source, output, resolution=0.1, min_points=1)

    import pytest

    with pytest.raises(ValueError, match="Boundary margin"):
        build_nav2_map(output, boundary_margin_m=-0.1)


# -- map edge wall ---------------------------------------------------------


def known_grid(shape=(20, 20)):
    return np.ones(shape, dtype=bool)


def half_mapped(shape=(30, 30), columns=15):
    known = np.zeros(shape, dtype=bool)
    known[:, :columns] = True
    return known


def test_the_wall_sits_on_unmapped_cells_not_on_the_floor():
    """The whole point: a wall on the floor costs that floor twice."""
    known = half_mapped()
    wall = map_boundary_obstacles(known, extra_margin_cells=0)
    interior = np.zeros(known.shape, dtype=bool)
    interior[1:-1, 1:-1] = True
    # Along the frontier the wall lands just outside the mapped area.
    assert wall[10, 15]
    assert not (wall & known & interior).any()


def test_the_wall_hugs_the_edge_of_the_mapped_area():
    wall = map_boundary_obstacles(half_mapped(), 0)
    assert wall[10, 15]          # touching the floor
    assert not wall[10, 20]      # deep in unmapped space
    assert not wall[10, 10]      # deep in mapped floor


def test_floor_running_into_the_array_border_still_gets_a_wall():
    """There is no unmapped cell out there to carry it, so the floor does."""
    wall = map_boundary_obstacles(known_grid((20, 20)), 0)
    assert wall[0].all() and wall[-1].all()
    assert wall[:, 0].all() and wall[:, -1].all()
    assert not wall[5:15, 5:15].any()


def test_an_enclosed_occlusion_hole_is_not_treated_as_the_map_edge():
    """A patch the camera never saw must not become a wall.

    Walling off every unknown cell would carve up floor the UGV can drive,
    because an RGB-D flight leaves occlusion holes all over a continuous
    surface.
    """
    known = np.ones((40, 40), dtype=bool)
    known[18:22, 18:22] = False
    wall = map_boundary_obstacles(known, 0)
    assert not wall[16:24, 16:24].any()
    assert wall[0].all()


def test_a_hole_reaching_the_border_is_part_of_the_outside():
    known = np.ones((30, 30), dtype=bool)
    known[0:10, 12:16] = False
    wall = map_boundary_obstacles(known, 0)
    assert wall[9, 12:16].any()


def test_extra_margin_eats_into_the_mapped_floor():
    known = half_mapped()
    plain = map_boundary_obstacles(known, 0)
    padded = map_boundary_obstacles(known, 3)
    assert padded.sum() > plain.sum()
    # The extra keep-out is taken from mapped floor, which is what makes it
    # expensive on a small map.
    assert (padded & known).sum() > (plain & known).sum()
    assert padded[10, 12]
    assert not padded[10, 8]


def test_extra_margin_still_spares_enclosed_holes():
    known = np.ones((40, 40), dtype=bool)
    known[18:22, 18:22] = False
    wall = map_boundary_obstacles(known, 3)
    assert not wall[16:24, 16:24].any()


def test_classification_walls_the_map_edge():
    elevation = np.zeros((30, 30), dtype=np.float32)
    roughness = np.zeros((30, 30), dtype=np.float32)
    layers = {"elevation_m": elevation, "roughness_m": roughness}

    occupancy, details = classify_traversability(layers)

    # The floor reaches the array border here, so the border carries the wall.
    assert (occupancy[0] == 100).all()
    assert (occupancy[10:20, 10:20] == 0).all()
    assert details["boundary_obstacle_cells"] > 0


def test_extra_margin_gives_up_mapped_floor_and_is_reported():
    elevation = np.zeros((30, 30), dtype=np.float32)
    roughness = np.zeros((30, 30), dtype=np.float32)
    layers = {"elevation_m": elevation, "roughness_m": roughness}

    _, plain = classify_traversability(layers)
    _, padded = classify_traversability(layers, boundary_margin_cells=3)

    assert padded["free_cells"] < plain["free_cells"]
    assert (
        padded["boundary_mapped_cells_consumed"]
        > plain["boundary_mapped_cells_consumed"]
    )
    assert padded["boundary_margin_cells"] == 3
