from collections import deque

from sensor_msgs.msg import CameraInfo, Image

from uav_camera_receiver.image_decompressor_node import (
    _camera_info_at_image_stamp,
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
