import math
import sqlite3
import struct

import numpy as np
import pytest

from slam_experiment_gui.marker_map import (
    align_markers,
    node_stamps,
    submap_corrections,
    place_markers_on_direct_export,
    resolve_submap,
    submap_transforms,
)


def pose_blob(x, y, z):
    """A 3x4 row-major RTAB-Map pose blob with the given translation."""
    values = [1.0, 0.0, 0.0, x, 0.0, 1.0, 0.0, y, 0.0, 0.0, 1.0, z]
    return struct.pack("<12f", *values)


def make_database(path, nodes):
    """nodes: iterable of (node_id, map_id, stamp)."""
    connection = sqlite3.connect(path)
    connection.execute(
        "CREATE TABLE Node (id INTEGER, map_id INTEGER, stamp FLOAT, pose BLOB)"
    )
    connection.executemany(
        "INSERT INTO Node (id, map_id, stamp, pose) VALUES (?, ?, ?, ?)",
        [(a, b, c, pose_blob(0.0, 0.0, 0.0)) for a, b, c in nodes],
    )
    connection.commit()
    connection.close()
    return path


def rotation_about_x(degrees):
    angle = math.radians(degrees)
    cos, sin = math.cos(angle), math.sin(angle)
    return [[1.0, 0.0, 0.0], [0.0, cos, -sin], [0.0, sin, cos]]


def metadata_with(maps, excluded=()):
    return {
        "maps": [
            {
                "map_id": map_id,
                "transform": {"rotation": rotation, "translation_m": translation},
            }
            for map_id, rotation, translation in maps
        ],
        "excluded_maps": [
            {"map_id": map_id, "node_count": count} for map_id, count in excluded
        ],
    }


def marker_record(marker_id=1, role="survivor", first=10.0, last=13.0,
                  position=(1.0, 0.0, 0.0)):
    return {
        "marker_id": marker_id,
        "role": role,
        "detector": "opencv-aruco/DICT_4X4_50",
        "marker_length_m": 0.181,
        "first_stamp": first,
        "last_stamp": last,
        "held_seconds": last - first,
        "sample_count": 45,
        "position_spread_m": 0.01,
        "reference_frame": "odom",
        "reference_pose": {
            "position_m": list(position),
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        },
    }


@pytest.fixture
def database(tmp_path):
    return make_database(
        str(tmp_path / "rtabmap.db"),
        [(1, 0, 5.0), (2, 0, 6.0), (3, 1, 11.5), (4, 1, 12.5), (5, 2, 30.0)],
    )


def test_node_stamps_are_ordered_and_typed(database):
    rows = node_stamps(database)
    assert [row[2] for row in rows] == [0, 0, 1, 1, 2]
    assert rows == sorted(rows)
    assert all(isinstance(row[0], float) for row in rows)


def test_resolve_submap_picks_the_nearest_node_in_time(database):
    resolved = resolve_submap(11.6, node_stamps(database))
    assert resolved["map_id"] == 1
    assert resolved["nearest_node_id"] == 3
    assert resolved["within_tolerance"] is True


def test_resolve_submap_flags_a_marker_far_from_every_node(database):
    resolved = resolve_submap(20.0, node_stamps(database))
    assert resolved["within_tolerance"] is False
    assert resolved["stamp_delta_s"] == pytest.approx(7.5)


def test_resolve_submap_on_an_empty_database_returns_none():
    assert resolve_submap(1.0, []) is None


def test_submap_transforms_are_indexed_by_map_id():
    transforms = submap_transforms(
        metadata_with([(0, np.eye(3).tolist(), [0.0, 0.0, 0.0]),
                       (1, rotation_about_x(90.0), [1.0, 2.0, 3.0])])
    )
    assert set(transforms) == {0, 1}
    assert transforms[1]["rotation"].shape == (3, 3)
    assert np.allclose(transforms[1]["translation_m"], [1.0, 2.0, 3.0])


def test_marker_receives_its_own_submap_transform(database):
    # The marker's stamps straddle map_id 1, so it must get map 1's rotation,
    # not map 0's identity.
    metadata = metadata_with(
        [
            (0, np.eye(3).tolist(), [0.0, 0.0, 0.0]),
            (1, rotation_about_x(90.0), [0.0, 0.0, 5.0]),
        ]
    )
    result = align_markers([marker_record(position=(1.0, 2.0, 0.0))], database, metadata)

    assert result["unaligned"] == []
    marker = result["markers"][0]
    assert marker["submap"]["map_id"] == 1
    # 90 deg about x maps (1, 2, 0) to (1, 0, 2), then +5 in z.
    assert marker["aligned_position_m"] == pytest.approx([1.0, 0.0, 7.0], abs=1e-9)


def test_alignment_matches_how_the_cloud_points_were_moved(database):
    """The marker must move exactly like a point at the same coordinates."""
    rotation = np.array(rotation_about_x(37.0))
    translation = np.array([0.4, -1.2, 2.0])
    metadata = metadata_with([(1, rotation.tolist(), translation.tolist())])
    position = np.array([1.3, -0.7, 0.2])

    result = align_markers([marker_record(position=position)], database, metadata)
    expected = rotation @ position + translation
    assert result["markers"][0]["aligned_position_m"] == pytest.approx(expected)


def test_orientation_is_rotated_by_the_same_rotation(database):
    metadata = metadata_with([(1, rotation_about_x(90.0), [0.0, 0.0, 0.0])])
    result = align_markers([marker_record()], database, metadata)
    quaternion = result["markers"][0]["aligned_orientation_xyzw"]
    # Rotating identity by 90 deg about x gives (sin45, 0, 0, cos45).
    assert quaternion == pytest.approx(
        [math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4)], abs=1e-9
    )


def test_marker_in_an_excluded_submap_is_reported_not_guessed(database):
    # map_id 1 was dropped by select_submaps, so no transform exists for it.
    metadata = metadata_with(
        [(0, np.eye(3).tolist(), [0.0, 0.0, 0.0])], excluded=[(1, 1)]
    )
    result = align_markers([marker_record()], database, metadata)

    assert result["markers"] == []
    assert len(result["unaligned"]) == 1
    unaligned = result["unaligned"][0]
    assert unaligned["marker_id"] == 1
    assert "excluded from horizontal alignment" in unaligned["reason"]
    # The unusable record must not carry an aligned position at all.
    assert "aligned_position_m" not in unaligned


def test_marker_without_a_reference_pose_is_reported(database):
    record = marker_record()
    del record["reference_pose"]
    result = align_markers([record], database, metadata_with([(1, np.eye(3).tolist(), [0, 0, 0])]))
    assert result["markers"] == []
    assert "no reference_pose" in result["unaligned"][0]["reason"]


def test_markers_are_matched_to_different_submaps(database):
    metadata = metadata_with(
        [
            (0, np.eye(3).tolist(), [0.0, 0.0, 0.0]),
            (1, np.eye(3).tolist(), [10.0, 0.0, 0.0]),
        ]
    )
    records = [
        marker_record(marker_id=1, role="ugv", first=5.0, last=6.0),
        marker_record(marker_id=2, role="survivor", first=11.0, last=13.0),
    ]
    result = align_markers(records, database, metadata)

    by_id = {item["marker_id"]: item for item in result["markers"]}
    assert by_id[1]["submap"]["map_id"] == 0
    assert by_id[2]["submap"]["map_id"] == 1
    # Only the marker in map 1 picks up map 1's 10 m offset.
    assert by_id[1]["aligned_position_m"][0] == pytest.approx(1.0)
    assert by_id[2]["aligned_position_m"][0] == pytest.approx(11.0)


def test_roles_and_provenance_survive_alignment(database):
    metadata = metadata_with([(1, np.eye(3).tolist(), [0.0, 0.0, 0.0])])
    result = align_markers([marker_record(role="survivor")], database, metadata)
    marker = result["markers"][0]
    assert marker["role"] == "survivor"
    assert marker["detector"] == "opencv-aruco/DICT_4X4_50"
    assert marker["source_frame"] == "odom"
    assert marker["source_position_m"] == [1.0, 0.0, 0.0]
    assert result["transform_formula"].startswith("aligned_xyz =")


# -- placement without horizontal alignment --------------------------------


def marker_record_with_map_frame(**kwargs):
    record = marker_record(**kwargs)
    record["map_frame"] = {
        "frame_id": "map",
        "note": "graph-optimized pose, for live display only",
        "position_m": [7.0, 8.0, 9.0],
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
    }
    return record


def test_raw_odometry_export_places_the_marker_untransformed():
    # --opt 3 replays raw odometry poses, the space the marker was stored in.
    result = place_markers_on_direct_export(
        [marker_record_with_map_frame(position=(1.5, -2.0, 0.5))], optimization=3
    )
    marker = result["markers"][0]
    assert marker["aligned_position_m"] == pytest.approx([1.5, -2.0, 0.5])
    assert marker["source_frame"] == "odom"
    assert marker["accuracy"].startswith("exact")


@pytest.mark.parametrize("optimization", [0, 1, 2])
def test_optimized_export_uses_the_map_frame_snapshot(optimization):
    result = place_markers_on_direct_export(
        [marker_record_with_map_frame()], optimization=optimization
    )
    marker = result["markers"][0]
    assert marker["aligned_position_m"] == pytest.approx([7.0, 8.0, 9.0])
    assert marker["source_frame"] == "map"
    assert marker["accuracy"].startswith("approximate")


def test_optimized_export_cannot_place_a_marker_without_a_map_pose():
    # RTAB-Map had not published map -> odom when this marker was confirmed.
    result = place_markers_on_direct_export([marker_record()], optimization=0)
    assert result["markers"] == []
    assert "--optimization 3" in result["unaligned"][0]["reason"]


def test_raw_odometry_export_still_needs_a_reference_pose():
    record = marker_record()
    del record["reference_pose"]
    result = place_markers_on_direct_export([record], optimization=3)
    assert result["markers"] == []
    assert result["unaligned"][0]["reason"] == "record has no reference_pose"


def test_direct_placement_keeps_the_fields_the_rviz_overlay_needs():
    result = place_markers_on_direct_export(
        [marker_record_with_map_frame(role="ugv")], optimization=3
    )
    marker = result["markers"][0]
    for key in (
        "marker_id",
        "role",
        "marker_length_m",
        "aligned_position_m",
        "aligned_orientation_xyzw",
    ):
        assert key in marker
    assert result["transform_formula"].endswith("(no submap transform)")


def correction_metadata(tmp_path, map_id, stamps, corrections, rotation=None):
    """Alignment metadata whose map carries a saved pose-correction file."""
    name = f"map{map_id}_poses.npz"
    np.savez_compressed(
        tmp_path / name,
        stamps=np.asarray(stamps, dtype=np.float64),
        correction=np.asarray(corrections, dtype=np.float64),
    )
    metadata = metadata_with(
        [(map_id, rotation or np.eye(3).tolist(), [0.0, 0.0, 0.0])]
    )
    metadata["maps"][0]["pose_correction"] = {"file": name}
    return metadata


def test_marker_rides_the_pose_correction_of_its_own_node(tmp_path):
    database = make_database(tmp_path / "rtabmap.db", [(1, 0, 10.0), (2, 0, 60.0)])
    early = np.eye(4)
    late = np.eye(4)
    late[:3, 3] = [0.0, 0.0, 1.5]
    metadata = correction_metadata(tmp_path, 0, [10.0, 60.0], [early, late])

    # Confirmed at the late node, where odometry had drifted 1.5 m upward.
    record = marker_record(first=59.0, last=61.0, position=(1.0, 2.0, 0.0))
    result = align_markers([record], database, metadata, metadata_dir=tmp_path)

    marker = result["markers"][0]
    assert marker["pose_correction_applied"] is True
    assert np.allclose(marker["aligned_position_m"], [1.0, 2.0, 1.5])


def test_marker_without_a_correction_is_left_in_the_odometry_frame(tmp_path):
    database = make_database(tmp_path / "rtabmap.db", [(1, 0, 10.0)])
    metadata = metadata_with([(0, np.eye(3).tolist(), [0.0, 0.0, 0.0])])

    result = align_markers(
        [marker_record(position=(1.0, 2.0, 3.0))],
        database,
        metadata,
        metadata_dir=tmp_path,
    )

    marker = result["markers"][0]
    assert marker["pose_correction_applied"] is False
    assert np.allclose(marker["aligned_position_m"], [1.0, 2.0, 3.0])


def test_correction_is_applied_before_the_levelling_rotation(tmp_path):
    database = make_database(tmp_path / "rtabmap.db", [(1, 0, 10.0)])
    correction = np.eye(4)
    correction[:3, 3] = [0.0, 1.0, 0.0]
    metadata = correction_metadata(
        tmp_path, 0, [10.0], [correction], rotation=rotation_about_x(90.0)
    )

    result = align_markers(
        [marker_record(position=(0.0, 0.0, 0.0))],
        database,
        metadata,
        metadata_dir=tmp_path,
    )

    # Correct first (0,1,0), then rotate 90 deg about x -> (0,0,1). Rotating
    # first and correcting afterwards would give (0,1,0).
    assert np.allclose(result["markers"][0]["aligned_position_m"], [0.0, 0.0, 1.0])


def test_a_missing_correction_file_is_reported_not_ignored(tmp_path):
    metadata = metadata_with([(0, np.eye(3).tolist(), [0.0, 0.0, 0.0])])
    metadata["maps"][0]["pose_correction"] = {"file": "gone.npz"}

    with pytest.raises(FileNotFoundError):
        submap_corrections(metadata, tmp_path)
