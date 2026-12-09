from collections import deque

from rclpy.qos import HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from uav_camera_receiver.image_decompressor_node import (
    ACCEPT,
    DEFAULT_STREAM_RESTART_GAP_S,
    DROP,
    RESTART,
    _camera_info_at_image_stamp,
    _frame_decision,
    _camera_info_qos,
    _compressed_image_qos,
    _raw_image_qos,
)
from uav_camera_receiver.rgbd_stamp_monitor_node import (
    _percentile,
    _rate,
    _stamp_ns,
)


def test_stamp_ns_uses_integer_seconds_and_nanoseconds():
    msg = Image()
    msg.header.stamp.sec = 12
    msg.header.stamp.nanosec = 345

    assert _stamp_ns(msg) == 12_000_000_345


def test_percentile_interpolates_sorted_values():
    values = [40.0, 10.0, 30.0, 20.0]

    assert _percentile(values, 50) == 25.0
    assert _percentile(values, 95) == 38.5
    assert _percentile([], 95) == 0.0


def test_rate_uses_elapsed_monotonic_time():
    timestamps_ns = deque([1_000_000_000, 1_500_000_000, 2_000_000_000])

    assert _rate(timestamps_ns) == 2.0
    assert _rate(deque([1_000_000_000])) == 0.0


def test_camera_info_uses_image_stamp_without_changing_calibration():
    info = CameraInfo()
    info.header.frame_id = "depth_optical_frame"
    info.header.stamp.sec = 1
    info.k[0] = 390.0
    image = Image()
    image.header.stamp.sec = 12
    image.header.stamp.nanosec = 345

    stamped = _camera_info_at_image_stamp(info, image.header)

    assert stamped.header.stamp.sec == 12
    assert stamped.header.stamp.nanosec == 345
    assert stamped.header.frame_id == "depth_optical_frame"
    assert stamped.k[0] == 390.0
    assert info.header.stamp.sec == 1


def test_compressed_image_input_matches_uav_best_effort_profile():
    qos = _compressed_image_qos()

    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.depth == 2
    assert qos.reliability == ReliabilityPolicy.BEST_EFFORT


def test_raw_image_output_remains_reliable_for_slam():
    qos = _raw_image_qos(2)

    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.depth == 2
    assert qos.reliability == ReliabilityPolicy.RELIABLE


def test_camera_info_input_and_output_remain_reliable():
    qos = _camera_info_qos(2)

    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.depth == 2
    assert qos.reliability == ReliabilityPolicy.RELIABLE


GAP_NS = int(DEFAULT_STREAM_RESTART_GAP_S * 1e9)


def test_a_newer_frame_is_always_accepted():
    assert _frame_decision(None, 100_000_000_000, GAP_NS) == ACCEPT
    assert _frame_decision(100_000_000_000, 100_033_000_000, GAP_NS) == ACCEPT


def test_a_frame_reordered_by_the_link_is_dropped():
    # One 30 Hz frame late, and an exact duplicate.
    assert _frame_decision(100_000_000_000, 99_967_000_000, GAP_NS) == DROP
    assert _frame_decision(100_000_000_000, 100_000_000_000, GAP_NS) == DROP


def test_a_restarted_source_clock_is_followed_not_muted():
    """The decompressor now outlives one SLAM run, so a stamp that jumps back
    must reset the filter instead of silencing every later frame."""
    assert _frame_decision(100_000_000_000, 95_000_000_000, GAP_NS) == RESTART
    assert _frame_decision(100_000_000_000, 99_000_000_000, GAP_NS) == RESTART
