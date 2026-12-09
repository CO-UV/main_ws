import numpy as np
import pytest

from uav_aruco.confirmation import Confirmation
from uav_aruco.marker_log import (
    append_record,
    confirmation_record,
    first_per_marker,
    latest_per_marker,
    read_records,
)
from uav_aruco.detection import parse_allowed_ids, parse_marker_roles


def make_confirmation(marker_id=1, first=10.0, last=13.2):
    return Confirmation(
        marker_id=marker_id,
        first_stamp=first,
        last_stamp=last,
        sample_count=48,
        position_m=np.array([1.0, 2.0, 3.0]),
        orientation_xyzw=np.array([0.0, 0.0, 0.0, 1.0]),
        position_spread_m=0.012,
        orientation_spread_deg=1.5,
        pnp_range_m=2.4,
        depth_range_m=2.45,
    )


def make_record(**kwargs):
    defaults = dict(
        role="survivor",
        reference_frame="odom",
        detector="opencv-aruco/DICT_4X4_50",
        marker_length_m=0.181,
    )
    defaults.update(kwargs)
    confirmation = defaults.pop("confirmation", make_confirmation())
    return confirmation_record(confirmation, **defaults)


def test_record_stores_the_reference_pose_as_plain_numbers():
    record = make_record()
    assert record["reference_frame"] == "odom"
    assert record["reference_pose"]["position_m"] == [1.0, 2.0, 3.0]
    assert all(isinstance(v, float) for v in record["reference_pose"]["position_m"])
    assert record["held_seconds"] == pytest.approx(3.2)


def test_map_frame_pose_is_optional_and_labelled_reference_only():
    assert make_record()["map_frame"] is None
    record = make_record(
        map_frame="map",
        map_position=np.array([4.0, 5.0, 6.0]),
        map_orientation=np.array([0.0, 0.0, 0.0, 1.0]),
    )
    assert record["map_frame"]["position_m"] == [4.0, 5.0, 6.0]
    assert "live display only" in record["map_frame"]["note"]


def test_records_round_trip_through_the_log(tmp_path):
    path = tmp_path / "aruco_markers.jsonl"
    append_record(path, make_record())
    append_record(path, make_record(confirmation=make_confirmation(marker_id=2)))
    records = read_records(path)
    assert [item["marker_id"] for item in records] == [1, 2]


def test_reading_a_missing_log_returns_nothing(tmp_path):
    assert read_records(tmp_path / "absent.jsonl") == []


def test_a_truncated_final_line_does_not_lose_earlier_records(tmp_path):
    path = tmp_path / "aruco_markers.jsonl"
    append_record(path, make_record())
    # Simulate the process being killed mid-write.
    with path.open("a", encoding="utf-8") as stream:
        stream.write('{"marker_id": 2, "role": "ug')
    records = read_records(path)
    assert len(records) == 1
    assert records[0]["marker_id"] == 1


def test_latest_per_marker_keeps_the_most_recent_sighting():
    early = make_record(confirmation=make_confirmation(marker_id=1, first=1.0, last=4.0))
    late = make_record(confirmation=make_confirmation(marker_id=1, first=90.0, last=94.0))
    other = make_record(confirmation=make_confirmation(marker_id=2))
    latest = latest_per_marker([early, late, other])
    assert [item["marker_id"] for item in latest] == [1, 2]
    assert latest[0]["last_stamp"] == pytest.approx(94.0)


def test_first_per_marker_keeps_the_original_stable_anchor():
    early = make_record(confirmation=make_confirmation(marker_id=1, first=1.0, last=4.0))
    late = make_record(confirmation=make_confirmation(marker_id=1, first=90.0, last=94.0))
    other = make_record(confirmation=make_confirmation(marker_id=2))
    first = first_per_marker([early, late, other])
    assert [item["marker_id"] for item in first] == [1, 2]
    assert first[0]["last_stamp"] == pytest.approx(4.0)


def test_parse_marker_roles_reads_the_mission_pairs():
    assert parse_marker_roles("1:ugv,2:survivor") == {1: "ugv", 2: "survivor"}
    assert parse_marker_roles(" 3 : survivor ") == {3: "survivor"}
    assert parse_marker_roles("") == {}


@pytest.mark.parametrize("raw", ["1", "1:", "x:ugv"])
def test_malformed_marker_roles_are_rejected(raw):
    with pytest.raises(ValueError):
        parse_marker_roles(raw)


def test_parse_allowed_ids_defaults_to_keeping_everything():
    assert parse_allowed_ids("-1") == {-1}
    assert parse_allowed_ids("") == {-1}
    assert parse_allowed_ids("1,2") == {1, 2}


def test_a_map_pose_taken_at_the_sighting_stamp_says_so():
    record = confirmation_record(
        make_confirmation(), role="ugv", reference_frame="odom", detector="opencv",
        marker_length_m=0.13, map_frame="map",
        map_position=[1.0, 2.0, 3.0], map_orientation=[0.0, 0.0, 0.0, 1.0],
    )

    assert record["map_frame"]["at_sighting_stamp"] is True
    assert "latest correction" not in record["map_frame"]["note"]


def test_a_map_pose_from_the_latest_correction_is_labelled():
    # Replaying a bag has no correction at the sighting's own stamp: the
    # images carry the original capture time. The pose is still worth having
    # for the live display, but the record has to say which one it is.
    record = confirmation_record(
        make_confirmation(), role="ugv", reference_frame="odom", detector="opencv",
        marker_length_m=0.13, map_frame="map",
        map_position=[1.0, 2.0, 3.0], map_orientation=[0.0, 0.0, 0.0, 1.0],
        map_pose_at_stamp=False,
    )

    assert record["map_frame"]["at_sighting_stamp"] is False
    assert "latest correction" in record["map_frame"]["note"]


def test_a_record_with_no_map_pose_still_carries_the_reference_pose():
    record = confirmation_record(
        make_confirmation(), role="ugv", reference_frame="odom", detector="opencv",
        marker_length_m=0.13,
    )

    assert record["map_frame"] is None
    assert record["reference_pose"]["position_m"] == [1.0, 2.0, 3.0]
