from pathlib import Path

import pytest

from slam_experiment_gui.session_manager import (
    create_session_paths,
    load_existing_session_paths,
    validate_map_name,
)


@pytest.mark.parametrize("name", ["yaw_test_01", "실험-2", "map.v1"])
def test_validate_map_name_accepts_safe_names(name):
    assert validate_map_name(name) == name


@pytest.mark.parametrize(
    "name", ["", "..", "../map", "map/name", "name space"]
)
def test_validate_map_name_rejects_unsafe_names(name):
    with pytest.raises(ValueError):
        validate_map_name(name)


def test_create_session_keeps_database_in_named_directory(tmp_path: Path):
    paths = create_session_paths(tmp_path, "rotation_01")

    assert paths.database == tmp_path / "rotation_01" / "rtabmap.db"
    assert paths.directory.is_dir()
    assert paths.log.name.startswith("ros_")


def test_load_existing_session_requires_database_and_does_not_create_files(
    tmp_path: Path,
):
    directory = tmp_path / "ground_test_01"
    directory.mkdir()
    database = directory / "rtabmap.db"
    database.write_bytes(b"existing database")

    paths = load_existing_session_paths(tmp_path, directory)

    assert paths.name == "ground_test_01"
    assert paths.database == database
    assert list(directory.iterdir()) == [database]


def test_load_existing_session_rejects_folder_without_database(tmp_path: Path):
    directory = tmp_path / "empty_map"
    directory.mkdir()

    with pytest.raises(FileNotFoundError, match="rtabmap.db"):
        load_existing_session_paths(tmp_path, directory)


def test_load_existing_session_rejects_directory_outside_maps_root(tmp_path: Path):
    maps_root = tmp_path / "maps"
    maps_root.mkdir()
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "rtabmap.db").touch()

    with pytest.raises(ValueError, match="아래의 맵 폴더"):
        load_existing_session_paths(maps_root, outside)
