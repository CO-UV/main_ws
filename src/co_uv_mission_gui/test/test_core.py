import json
from pathlib import Path

import numpy as np
import pytest

from co_uv_mission_gui.managers.rviz_layout import free_side, screen_split
from co_uv_mission_gui.mission.mission_context import MissionContext
from co_uv_mission_gui.mission.recording import RECORD_PATTERN, record_command
from co_uv_mission_gui.mission.state_machine import InvalidTransition, MissionState, MissionStateMachine
from co_uv_mission_gui.ros.marker_adapter import (
    FirstDetectionFilter, MarkerEvent, aligned_positions_by_role, marker_events,
)
from co_uv_mission_gui.ros.topic_rate_monitor import TopicRate
from co_uv_mission_gui.widgets.map_view_2d import (
    INSCRIBED_COST, LETHAL_COST, costmap_rgb, static_map_costs,
)
from co_uv_mission_gui.widgets.map_view_3d import (
    MappedSurface, _median_elevation, path_points,
)


def test_topic_rate_and_stale():
    rate = TopicRate(window_seconds=3, stale_seconds=2)
    for stamp in (0.0, 0.1, 0.2, 0.3):
        rate.mark(stamp)
    assert rate.hz(0.3) == pytest.approx(10.0)
    assert rate.hz(2.31) == 0.0


def test_state_machine_rejects_fake_processing_success():
    machine = MissionStateMachine()
    with pytest.raises(InvalidTransition):
        machine.transition(MissionState.MAPPING)


def test_slam_starting_can_be_manually_finished():
    machine = MissionStateMachine()
    for state in (
        MissionState.DISTRESS_RECEIVED,
        MissionState.POLYGON_SETTING,
        MissionState.OFFBOARD_COMMAND,
        MissionState.UAV_SEARCHING,
        MissionState.MARKER_NETWORK_START,
        MissionState.SLAM_STARTING,
        MissionState.MAP_SAVING,
    ):
        machine.transition(state)
    assert machine.state is MissionState.MAP_SAVING


def test_marker_filter_is_one_shot():
    event = MarkerEvent("vehicle", 1, (1, 2, 3), 0)
    filter_ = FirstDetectionFilter()
    assert filter_.accept(event)
    assert not filter_.accept(event)


def test_context_layout(tmp_path: Path):
    context = MissionContext.create(tmp_path)
    assert context.database == context.root / "slam" / "rtabmap.db"
    assert (context.root / "map").is_dir()
    assert (context.root / "navigation").is_dir()
    assert (context.root / "mission.json").is_file()


def flat_surface(z=-0.915):
    return MappedSurface(z)


def raster_surface(heights, resolution=1.0, lower_left=(0.0, 0.0), fallback=-9.0):
    return MappedSurface(fallback, np.asarray(heights, dtype=float),
                         np.asarray(lower_left, dtype=float), resolution)


def test_planar_path_is_laid_on_the_mapped_surface():
    lifted = path_points([(0.0, 0.0, 0.0), (1.0, 0.5, 0.0)], flat_surface(), lift=0.0)
    assert [point[2] for point in lifted] == [-0.915, -0.915]


def test_a_path_with_real_heights_is_left_alone():
    kept = path_points([(0.0, 0.0, -1.4), (1.0, 0.5, -1.2)], flat_surface())
    assert [point[2] for point in kept] == [-1.4, -1.2]


def test_each_pose_takes_the_height_of_the_ground_under_it():
    # One height for the whole path buried a third of it on the real site.
    surface = raster_surface([[-2.0, -1.5], [-1.0, -0.5]])

    lifted = path_points(
        [(0.5, 0.5, 0.0), (1.5, 0.5, 0.0), (1.5, 1.5, 0.0)], surface, lift=0.0)

    assert [point[2] for point in lifted] == [-2.0, -1.5, -0.5]


def test_the_line_is_lifted_clear_of_the_surface_it_rides():
    surface = raster_surface([[-2.0]])

    lifted = path_points([(0.5, 0.5, 0.0)], surface, lift=0.05)

    assert lifted[0][2] == pytest.approx(-1.95)


def test_a_pose_over_unmapped_ground_ramps_between_the_mapped_ends():
    # The route is allowed to cross unknown space. Holding one height across
    # the gap leaves a step where the map resumes -- 0.69 m on the real site,
    # a cliff in the middle of a flat lot.
    surface = raster_surface([[-2.0, np.nan, np.nan, -1.4]])

    lifted = path_points(
        [(0.5, 0.5, 0.0), (1.5, 0.5, 0.0), (2.5, 0.5, 0.0), (3.5, 0.5, 0.0)],
        surface, lift=0.0)

    assert [point[2] for point in lifted] == pytest.approx(
        [-2.0, -1.8, -1.6, -1.4])


def test_a_gap_wider_than_the_search_is_not_bridged_by_borrowing():
    # Two poses either side of a coverage boundary must not each borrow from
    # opposite sides of it; that is what drew the cliff.
    surface = raster_surface(
        [[-2.0] + [np.nan] * 8 + [-1.0]], resolution=0.05)

    lifted = path_points(
        [(x * 0.05 + 0.025, 0.025, 0.0) for x in range(10)], surface, lift=0.0)

    steps = [abs(b[2] - a[2]) for a, b in zip(lifted, lifted[1:])]
    # The 1.0 m rise is spread across the gap rather than taken in one step.
    # The search still reaches two cells in from each mapped end, so the ramp
    # covers the five poses between.
    assert max(steps) == pytest.approx(1.0 / 5)


def test_a_pose_beside_a_missing_cell_still_uses_its_neighbour():
    surface = raster_surface([[-2.0, np.nan, -2.0]], resolution=0.05)

    lifted = path_points([(0.075, 0.025, 0.0)], surface, lift=0.0)

    assert lifted[0][2] == pytest.approx(-2.0)


def test_a_path_entirely_over_unmapped_ground_uses_the_fallback():
    surface = raster_surface([[np.nan]], fallback=-3.0)

    lifted = path_points([(0.5, 0.5, 0.0), (0.5, 0.5, 0.0)], surface, lift=0.0)

    assert [point[2] for point in lifted] == [-3.0, -3.0]


def test_a_mission_without_a_raster_still_lays_the_path_flat(tmp_path: Path):
    surface = MappedSurface.from_manifest(
        {"map_metadata": {"elevation_m_percentiles": {"p50": -0.9},
                          "rviz_surface": str(tmp_path / "surface_2p5d.ply")}})

    assert surface.heights is None
    assert path_points([(0.0, 0.0, 0.0)], surface, lift=0.0)[0][2] == -0.9


def test_ground_height_falls_back_when_the_manifest_has_no_elevation():
    assert _median_elevation(
        {"map_metadata": {"elevation_m_percentiles": {"p50": -0.9}}}) == -0.9
    assert _median_elevation({"map_metadata": {}}) == 0.0
    assert _median_elevation({}) == 0.0


def test_path_endpoints_come_from_the_aligned_frame():
    markers = [
        {"marker_id": 2, "role": "ugv",
         "source_position_m": [-1.97, -3.03, -7.83],
         "aligned_position_m": [-3.40, -2.53, -7.51]},
        {"marker_id": 1, "role": "survivor",
         "aligned_position_m": [1.0, 2.0, -1.5]},
    ]
    assert aligned_positions_by_role(markers) == {
        "vehicle": (-3.40, -2.53, -7.51),
        "victim": (1.0, 2.0, -1.5),
    }


def test_the_known_vehicle_id_names_its_role_when_alignment_could_not():
    """ID 2 is the vehicle and ID 1 the survivor. Any other id stays
    unassigned rather than being guessed into a path endpoint."""
    vehicle = [{"marker_id": 2, "role": "unknown",
                "aligned_position_m": [0.5, 0.5, -1.0]}]
    assert aligned_positions_by_role(vehicle) == {"vehicle": (0.5, 0.5, -1.0)}
    survivor = [{"marker_id": 1, "role": "unknown",
                 "aligned_position_m": [2.0, 0.0, -1.0]}]
    assert aligned_positions_by_role(survivor) == {"victim": (2.0, 0.0, -1.0)}
    stranger = [{"marker_id": 17, "role": "unknown",
                 "aligned_position_m": [0.5, 0.5, -1.0]}]
    assert aligned_positions_by_role(stranger) == {}


def test_a_marker_alignment_dropped_is_not_offered_as_an_endpoint():
    markers = [{"marker_id": 1, "role": "survivor",
                "source_position_m": [1.0, 1.0, -1.0]}]
    assert aligned_positions_by_role(markers) == {}
    assert aligned_positions_by_role(None) == {}


def test_missing_endpoints_can_fail_the_confirmed_path_step():
    machine = MissionStateMachine()
    for state in (
        MissionState.DISTRESS_RECEIVED,
        MissionState.POLYGON_SETTING,
        MissionState.OFFBOARD_COMMAND,
        MissionState.UAV_SEARCHING,
        MissionState.MARKER_NETWORK_START,
        MissionState.SLAM_STARTING,
        MissionState.MAP_SAVING,
        MissionState.MAP_PROCESSING,
        MissionState.FINAL_MAP,
        MissionState.PATH_CONFIRM,
    ):
        machine.transition(state)
    machine.transition(MissionState.ERROR, "정합된 차량/조난자 좌표가 없습니다")
    assert machine.state is MissionState.ERROR


class _Position:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


class _Marker:
    """The fields of visualization_msgs/Marker this code reads."""

    def __init__(self, marker_id, position=(0.0, 0.0, 0.0), text=""):
        self.id = marker_id
        self.text = text

        class _Pose:
            pass

        self.pose = _Pose()
        self.pose.position = _Position(*position)


def test_live_roles_come_from_the_label_not_the_display_index():
    """Marker.id counts bodies and labels (2k, 2k+1); only the label text
    names the ArUco marker and its role."""
    markers = [
        _Marker(0, (1.0, 2.0, 3.0)),
        _Marker(1, (1.0, 2.0, 3.25), "ugv #2"),
        _Marker(2, (4.0, 5.0, 6.0)),
        _Marker(3, (4.0, 5.0, 6.25), "survivor #1"),
    ]
    events = marker_events(markers, 12.0)
    assert [(e.marker_type, e.marker_id, e.position_map) for e in events] == [
        ("vehicle", 2, (1.0, 2.0, 3.0)),
        ("victim", 1, (4.0, 5.0, 6.0)),
    ]


def test_a_marker_the_detector_could_not_role_is_ignored():
    markers = [_Marker(0, (1.0, 1.0, 1.0)), _Marker(1, (1.0, 1.0, 1.25), "unknown #17")]
    assert marker_events(markers, 0.0) == []


def test_a_label_without_its_body_is_not_reported():
    assert marker_events([_Marker(1, (0.0, 0.0, 0.0), "ugv #2")], 0.0) == []


def test_costmap_colours_separate_the_states_nav2_plans_by():
    import numpy as np

    costs = np.array([[-1, 0, 60, 200, INSCRIBED_COST, LETHAL_COST]], dtype=np.int16)
    unknown, free, soft_low, soft_high, inscribed, lethal = costmap_rgb(costs)[0]
    assert tuple(free) == (255, 255, 255)
    assert tuple(unknown) != tuple(free)
    # One hue deepening with cost: the inflation ramp has to be monotonic.
    assert soft_high[0] < soft_low[0]
    # The inscribed band and lethal cells must read as obstacles, not inflation.
    assert inscribed[0] < soft_high[0]
    assert lethal[0] < inscribed[0]


def test_a_saved_map_becomes_the_same_cost_scale_as_a_live_costmap():
    import numpy as np

    # map_server PGM: white is free, black is occupied, mid grey unknown.
    pgm = np.array([[255, 0, 128]], dtype=np.uint8)
    costs = static_map_costs(pgm, free_thresh=0.196, occupied_thresh=0.65,
                             negate=False)
    assert list(costs[0]) == [0, LETHAL_COST, -1]


class _Rect:
    """The QRect surface free_side and screen_split read."""

    def __init__(self, x, y, width, height):
        self._x, self._y, self._w, self._h = x, y, width, height

    def x(self): return self._x
    def y(self): return self._y
    def width(self): return self._w
    def height(self): return self._h
    def left(self): return self._x
    def right(self): return self._x + self._w - 1


def test_rviz_opens_on_the_side_the_dashboard_is_not_on():
    screen = _Rect(0, 54, 2880, 1746)
    on_the_right = _Rect(1671, 54, 1209, 1746)
    assert free_side(screen, on_the_right) == (0, 54, 1671, 1746)
    on_the_left = _Rect(0, 54, 1209, 1746)
    beside = free_side(screen, on_the_left)
    assert beside is not None and beside[0] == 1209


def test_a_dashboard_filling_the_screen_leaves_no_side():
    screen = _Rect(0, 54, 2880, 1746)
    assert free_side(screen, _Rect(0, 54, 2880, 1746)) is None


def test_the_planned_split_keeps_the_dashboard_on_the_right():
    rviz, dashboard = screen_split(_Rect(0, 54, 2880, 1746), 680)
    assert rviz[0] == 0
    assert dashboard[0] == rviz[2]
    assert rviz[2] + dashboard[2] == 2880


def test_the_recording_covers_the_uav_stream_and_the_aruco_debug_view():
    import re

    pattern = re.compile(RECORD_PATTERN)
    for topic in ("/uav/camera/color/image_raw/compressed",
                  "/uav/camera/depth/image_rect_raw/compressed",
                  "/uav/camera/color/camera_info",
                  "/main/uav/camera/color/image_raw",
                  "/main/uav/camera/depth_registered/image_rect",
                  "/main/aruco/debug_image"):
        assert pattern.search(topic), topic
    # What SLAM derives locally stays out; the bag is the UAV's own stream.
    for topic in ("/vo/odom", "/rtabmap/mapData", "/main/aruco/markers", "/tf"):
        assert not pattern.search(topic), topic


def test_the_bag_is_named_after_the_run(tmp_path):
    context = MissionContext.create(tmp_path)
    assert context.bag.name == context.mission_id
    assert context.bag.parent.is_dir()
    # ros2 bag record refuses an existing output directory.
    assert not context.bag.exists()
    assert record_command(context.bag)[:3] == ["bag", "record", "-o"]


def test_the_stages_before_slam_are_paced_for_narration():
    """Every scripted stage holds long enough to say its line, and the chain
    still ends at SLAM rather than looping."""
    from co_uv_mission_gui.mission.state_machine import (
        MINIMUM_STAGE_HOLD_MS, PRE_SLAM_NEXT, STAGE_HOLD_MS,
    )
    from co_uv_mission_gui.voice.phrases import spoken_state

    # Every stage that has a successor also has a hold before it, and no hold
    # may fall back under twice the pacing this ran at before it was narrated.
    assert set(PRE_SLAM_NEXT) == set(MINIMUM_STAGE_HOLD_MS)
    assert all(STAGE_HOLD_MS[state] >= floor
               for state, floor in MINIMUM_STAGE_HOLD_MS.items())
    state = MissionState.DISTRESS_RECEIVED
    visited = [state]
    while state in PRE_SLAM_NEXT:
        assert spoken_state(state), f"{state.name} is silent"
        state = PRE_SLAM_NEXT[state]
        assert state not in visited
        visited.append(state)
    assert state is MissionState.SLAM_STARTING


def test_every_mission_state_but_idle_has_a_line_to_say():
    from co_uv_mission_gui.voice.phrases import SPOKEN_STATE

    missing = [state.name for state in MissionState
               if state is not MissionState.IDLE and state not in SPOKEN_STATE]
    assert missing == []


def test_the_path_is_handed_over_only_after_the_conversion_stage():
    machine = MissionStateMachine()
    machine.state = MissionState.PATH_VIEW
    with pytest.raises(InvalidTransition):
        machine.transition(MissionState.GPS_CONFIRM)
    machine.transition(MissionState.GPS_CONVERTING)
    machine.transition(MissionState.GPS_CONFIRM)
    machine.transition(MissionState.COMPLETE)
    assert machine.state is MissionState.COMPLETE


def test_waypoints_carry_gps_only_when_a_datum_is_known():
    from co_uv_mission_gui.mission.gps_path import waypoint_document

    poses = [[0.0, 0.0, 0.0], [3.0, 4.0, 0.0]]
    blind = waypoint_document("m1", "map", poses)
    assert blind["converted"] is False
    assert blind["coordinate_system"] == "map"
    assert "latitude" not in blind["waypoints"][0]

    located = waypoint_document("m1", "map", poses, datum=(37.5665, 126.9780))
    assert located["converted"] is True
    assert located["datum"] == {"latitude": 37.5665, "longitude": 126.9780}
    assert located["waypoints"][0]["latitude"] == pytest.approx(37.5665, abs=1e-9)
    # 4 m north of the datum, and east of it.
    assert located["waypoints"][1]["latitude"] > located["waypoints"][0]["latitude"]
    assert located["waypoints"][1]["longitude"] > located["waypoints"][0]["longitude"]


def test_a_metre_north_moves_the_expected_distance():
    from co_uv_mission_gui.mission.gps_path import enu_to_wgs84

    lat, lon = enu_to_wgs84(37.5665, 126.9780, 0.0, 100.0)
    # 100 m along the meridian is close to 0.0009 degrees at this latitude.
    assert (lat - 37.5665) == pytest.approx(0.000899, abs=2e-6)
    assert lon == pytest.approx(126.9780, abs=1e-12)


def test_thinning_keeps_the_rover_start_and_the_survivor():
    from co_uv_mission_gui.mission.gps_path import simplify

    dense = [[index * 0.05, 0.0, 0.0] for index in range(201)]  # 10 m, 5 cm apart
    kept = simplify(dense, spacing=1.0)
    assert kept[0] == dense[0] and kept[-1] == dense[-1]
    assert 10 <= len(kept) <= 12


def test_the_datum_is_read_only_when_it_is_a_usable_pair():
    from co_uv_mission_gui.mission.gps_path import parse_datum

    assert parse_datum("37.5665, 126.9780") == (37.5665, 126.978)
    assert parse_datum("37.5665,126.9780,31.4") == (37.5665, 126.978, 31.4)
    assert parse_datum("") is None
    assert parse_datum("north,east") is None
    assert parse_datum("37.5665") is None
    assert parse_datum("91.0,126.0") is None


def test_the_voice_worker_runs_out_of_its_own_piper_install():
    """The GUI process must keep the numpy its VTK and rclpy modules were built
    against, so piper's numpy 2 may only be prepended for the worker."""
    from co_uv_mission_gui.voice.speech import piper_environment

    home = Path("/does/not/exist")
    assert "PYTHONPATH" not in piper_environment(home, base={})

    home = Path(__file__).parent  # any directory with no lib/ child
    assert "PYTHONPATH" not in piper_environment(home, base={})


# -- route via points ------------------------------------------------------


def test_a_mission_without_via_points_plans_straight_to_the_survivor(tmp_path: Path):
    context = MissionContext.create(tmp_path)
    assert context.via_points == []
    saved = json.loads((context.root / "mission.json").read_text())
    assert saved["via_points"] == []


def test_via_points_are_recorded_with_the_mission(tmp_path: Path):
    context = MissionContext.create(tmp_path, [(-1.55, 1.18), (0.4, 2.2)])

    saved = json.loads((context.root / "mission.json").read_text())

    assert saved["via_points"] == [[-1.55, 1.18], [0.4, 2.2]]


def test_via_points_are_read_from_the_site_layout(tmp_path: Path):
    layout = tmp_path / "via_points.json"
    layout.write_text(json.dumps({"via_points": [[1.0, 2.0], [3.0, 4.0]]}))

    assert MissionContext.load_via_points(layout) == [(1.0, 2.0), (3.0, 4.0)]


def test_a_bare_list_of_points_is_accepted(tmp_path: Path):
    layout = tmp_path / "via_points.json"
    layout.write_text(json.dumps([[1.0, 2.0]]))

    assert MissionContext.load_via_points(layout) == [(1.0, 2.0)]


def test_a_missing_layout_plans_straight_rather_than_failing(tmp_path: Path):
    assert MissionContext.load_via_points(tmp_path / "absent.json") == []


def test_an_unreadable_layout_plans_straight_rather_than_failing(tmp_path: Path):
    layout = tmp_path / "via_points.json"
    layout.write_text("{ not json")

    assert MissionContext.load_via_points(layout) == []


def test_a_layout_with_a_malformed_point_is_refused_whole(tmp_path: Path):
    # Half a route is worse than none: it would quietly plan through a
    # different gap than the one laid out.
    layout = tmp_path / "via_points.json"
    layout.write_text(json.dumps([[1.0, 2.0], ["north", 4.0]]))

    assert MissionContext.load_via_points(layout) == []
