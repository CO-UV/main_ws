from pathlib import Path

from slam_experiment_gui.map_cloud_viewer import (
    Nav2SessionLease,
    RVIZ_CLOUD_TOPIC,
    RVIZ_MARKER_TOPIC,
    cloud_path,
    export_command,
    marker_topic,
    nav2_launch_command,
    parse_arguments,
    rviz_command,
    viewer_topic,
)


def test_export_command_uses_all_session_odometry_settings(tmp_path):
    database = tmp_path / "rtabmap.db"
    output_dir = tmp_path / "all_maps_export"

    command = export_command(
        database=database,
        output_dir=output_dir,
        output_name="all_maps_opt3",
        optimization=3,
        decimation=4,
        voxel=0.03,
        max_range=5.0,
    )

    assert command[0:4] == ["rtabmap-export", "--cloud", "--opt", "3"]
    assert command[-1] == str(database)
    assert "--decimation" in command
    assert "--voxel" in command
    assert "--max_range" in command


def test_cloud_path_matches_rtabmap_export_suffix(tmp_path):
    assert cloud_path(tmp_path, "all_maps") == Path(
        tmp_path / "all_maps_cloud.ply"
    )


def test_viewer_topic_is_private_to_database_and_process(tmp_path):
    first = tmp_path / "test20" / "rtabmap.db"
    second = tmp_path / "test21" / "rtabmap.db"

    first_topic = viewer_topic(first, process_id=100)

    assert first_topic.startswith("/rtabmap_db/session_test20_")
    assert first_topic.endswith("_100/cloud_all")
    assert first_topic != viewer_topic(first, process_id=101)
    assert first_topic != viewer_topic(second, process_id=100)


def test_rviz_command_remaps_shared_config_topic(tmp_path):
    config = tmp_path / "all_maps.rviz"
    topic = "/rtabmap_db/session_test21_123/cloud_all"

    command = rviz_command(config, topic)

    assert command[:3] == ["rviz2", "-d", str(config)]
    assert "-r" in command
    assert f"{RVIZ_CLOUD_TOPIC}:={topic}" in command
    # The marker overlay must follow the same viewer, or one window's markers
    # would appear on another database's map.
    assert (
        f"{RVIZ_MARKER_TOPIC}:=/rtabmap_db/session_test21_123/markers" in command
    )


def test_horizontal_alignment_flag_is_available(tmp_path):
    database = tmp_path / "rtabmap.db"

    arguments = parse_arguments([str(database), "--horizontal-align"])

    assert arguments.horizontal_align is True
    assert arguments.optimization == 3


def test_2p5d_arguments_enable_horizontal_surface_defaults(tmp_path):
    database = tmp_path / "rtabmap.db"

    arguments = parse_arguments([str(database), "--map-2p5d"])

    assert arguments.map_2p5d is True
    assert arguments.grid_resolution == 0.05
    assert arguments.grid_min_points == 2


def test_nav2_arguments_and_launch_command(tmp_path):
    database = tmp_path / "rtabmap.db"
    map_yaml = tmp_path / "nav2_map.yaml"

    arguments = parse_arguments([str(database), "--nav2-plan"])
    command = nav2_launch_command(
        map_yaml, "/private/reference_cloud", launch_rviz=False
    )

    assert arguments.nav2_plan is True
    assert arguments.max_step_height == 0.30
    assert arguments.max_roughness == 0.50
    assert command[:4] == [
        "ros2",
        "launch",
        "ugv_bringup",
        "ugv_nav2_planning.launch.py",
    ]
    assert f"map:={map_yaml}" in command
    assert "cloud_topic:=/private/reference_cloud" in command
    assert "launch_rviz:=false" in command


def test_nav2_session_lease_records_source_and_excludes_second_owner(
    tmp_path,
):
    lock_path = tmp_path / "nav2.lock"
    database = tmp_path / "test23" / "rtabmap.db"
    lease = Nav2SessionLease(
        database, lock_path=lock_path, preempt_previous=False
    )
    try:
        record = lock_path.read_text(encoding="utf-8")
        assert str(database) in record
        try:
            Nav2SessionLease(
                database,
                lock_path=lock_path,
                preempt_previous=False,
                timeout=0.01,
            )
        except RuntimeError as error:
            assert "still active" in str(error)
        else:
            raise AssertionError("A second Nav2 session acquired the same lock")
    finally:
        lease.close()


def test_marker_topic_pairs_with_its_viewer_cloud_topic():
    topic = "/rtabmap_db/session_test21_123/cloud_all"
    assert marker_topic(topic) == "/rtabmap_db/session_test21_123/markers"


def test_each_viewer_gets_its_own_marker_topic(tmp_path):
    first = viewer_topic(tmp_path / "a" / "rtabmap.db", process_id=1)
    second = viewer_topic(tmp_path / "b" / "rtabmap.db", process_id=2)
    assert marker_topic(first) != marker_topic(second)


def test_nav2_command_leaves_the_planner_radius_alone_by_default(tmp_path):
    command = nav2_launch_command(tmp_path / "nav2_map.yaml", "/topic")
    assert not any(item.startswith("robot_radius:=") for item in command)


def test_nav2_command_forwards_an_explicit_planner_radius(tmp_path):
    command = nav2_launch_command(
        tmp_path / "nav2_map.yaml", "/topic", robot_radius=0.16
    )
    assert "robot_radius:=0.160" in command
