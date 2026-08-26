import json

import numpy as np

from slam_experiment_gui.elevation_map import (
    aggregate_grid,
    build_2p5d_map,
    build_nav2_map,
    classify_traversability,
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
