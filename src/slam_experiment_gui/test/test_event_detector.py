from slam_experiment_gui.event_detector import EventDetector


def test_reset_increments_map_id_and_emits_event():
    detector = EventDetector()

    events = detector.parse(
        "Odometry is reset (identity pose detected). Increment map id!"
    )

    assert detector.current_map_id == 1
    assert events[0].kind == "odom_reset"


def test_explicit_map_id_is_used():
    detector = EventDetector()

    detector.parse("Odometry is reset. Increment map id to 4!")

    assert detector.current_map_id == 4


def test_bad_stamp_report_emits_sync_warning():
    detector = EventDetector()
    line = (
        "RGB-D stamps 30s: color=15.00Hz depth=14.50Hz paired=8.20Hz "
        "success=56.0% | signed_ms mean=2 p50=1 | "
        "abs_ms p50=12.0 p95=61.4 max=90.0"
    )

    events = detector.parse(line)

    assert [event.kind for event in events] == ["sync_degraded"]
    assert "61.40ms" in events[0].detail


def test_info_loop_event_contains_known_map_ids():
    detector = EventDetector()
    detector.node_maps[73] = 1
    detector.current_map_id = 3

    event = detector.loop_event(165, 73)

    assert event.confidence == "confirmed"
    assert "Map 3 ↔ Map 1" in event.detail


def test_actual_rtabmap_rejection_log_is_detected():
    detector = EventDetector()

    events = detector.parse("Loop closure 25->3 rejected!")

    assert [event.kind for event in events] == ["loop_rejected"]


def test_info_map_id_is_authoritative_without_false_initial_reset():
    detector = EventDetector()

    initial = detector.update_map_from_info(3, 41)
    changed = detector.update_map_from_info(4, 42)

    assert initial is None
    assert changed is not None
    assert changed.kind == "odom_reset"
    assert detector.node_maps == {41: 3, 42: 4}


def test_confirmed_aruco_marker_becomes_an_event():
    detector = EventDetector()
    line = (
        "[INFO] [aruco_detector_node]: CONFIRMED marker 2 [survivor] after "
        "3.1s / 46 frames: odom xyz (+1.20, -0.30, +0.90) m, spread 0.012 m"
    )
    events = detector.parse(line)
    assert len(events) == 1
    assert events[0].kind == "aruco_confirmed_2"
    assert events[0].severity == "success"
    assert "survivor #2" in events[0].title
    assert "46프레임" in events[0].detail


def test_a_marker_still_being_held_is_not_an_event():
    detector = EventDetector()
    assert detector.parse("hold 1.8/3.0s (27 frames)") == []


def test_each_marker_confirms_independently():
    detector = EventDetector()
    first = detector.parse(
        "CONFIRMED marker 1 [ugv] after 3.0s / 45 frames: odom xyz (0,0,0) m"
    )
    second = detector.parse(
        "CONFIRMED marker 2 [survivor] after 3.0s / 45 frames: odom xyz (0,0,0) m"
    )
    assert len(first) == 1 and len(second) == 1
    assert first[0].kind != second[0].kind
