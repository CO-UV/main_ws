"""Report RGB-depth capture timestamp alignment without changing stamps."""

from collections import deque
import statistics
import time

import message_filters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def _stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def _percentile(values, percentile):
    if not values:
        return 0.0
    ordered = sorted(values)
    position = (len(ordered) - 1) * percentile / 100.0
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] + (ordered[upper] - ordered[lower]) * fraction


def _rate(timestamps_ns):
    if len(timestamps_ns) < 2:
        return 0.0
    elapsed = (timestamps_ns[-1] - timestamps_ns[0]) / 1e9
    return (len(timestamps_ns) - 1) / elapsed if elapsed > 0.0 else 0.0


class RgbdStampMonitor(Node):
    """Measure nearest RGB-depth header stamp differences over a rolling window."""

    def __init__(self):
        super().__init__("rgbd_stamp_monitor")

        self.declare_parameter(
            "color_topic", "/main/uav/camera/color/image_raw"
        )
        self.declare_parameter(
            "depth_topic", "/main/uav/camera/depth/image_rect_raw"
        )
        self.declare_parameter("pair_max_interval", 0.1)
        self.declare_parameter("sync_queue_size", 30)
        self.declare_parameter("window_seconds", 30.0)
        self.declare_parameter("report_period", 1.0)

        color_topic = self.get_parameter("color_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        pair_interval = float(
            self.get_parameter("pair_max_interval").value
        )
        queue_size = max(
            2, int(self.get_parameter("sync_queue_size").value)
        )
        self._window_ns = int(
            max(1.0, float(self.get_parameter("window_seconds").value))
            * 1e9
        )
        report_period = max(
            0.2, float(self.get_parameter("report_period").value)
        )

        self._arrivals = {"color": deque(), "depth": deque()}
        self._last_stamp = {"color": None, "depth": None}
        self._reverse_count = {"color": 0, "depth": 0}
        self._zero_stamp_count = {"color": 0, "depth": 0}
        self._pairs = deque()
        self._empty_reports = 0

        qos = QoSProfile(
            depth=queue_size,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self._color_sub = message_filters.Subscriber(
            self, Image, color_topic, qos_profile=qos
        )
        self._depth_sub = message_filters.Subscriber(
            self, Image, depth_topic, qos_profile=qos
        )
        self._color_sub.registerCallback(self._on_input, "color")
        self._depth_sub.registerCallback(self._on_input, "depth")

        self._synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self._color_sub, self._depth_sub],
            queue_size,
            pair_interval,
            allow_headerless=False,
        )
        self._synchronizer.registerCallback(self._on_pair)
        self._timer = self.create_timer(report_period, self._report)

        self.get_logger().info(
            "Monitoring RGB-depth stamps: color=%s depth=%s "
            "pair_max_interval=%.3fs window=%.1fs"
            % (
                color_topic,
                depth_topic,
                pair_interval,
                self._window_ns / 1e9,
            )
        )

    def _on_input(self, msg, stream):
        now_ns = time.monotonic_ns()
        stamp = _stamp_ns(msg)
        self._arrivals[stream].append(now_ns)

        if stamp <= 0:
            self._zero_stamp_count[stream] += 1
            return

        previous = self._last_stamp[stream]
        if previous is not None and stamp <= previous:
            self._reverse_count[stream] += 1
        self._last_stamp[stream] = stamp
        self._trim(now_ns)

    def _on_pair(self, color_msg, depth_msg):
        now_ns = time.monotonic_ns()
        signed_dt_ms = (_stamp_ns(color_msg) - _stamp_ns(depth_msg)) / 1e6
        self._pairs.append((now_ns, signed_dt_ms))
        self._trim(now_ns)

    def _trim(self, now_ns):
        cutoff = now_ns - self._window_ns
        for arrivals in self._arrivals.values():
            while arrivals and arrivals[0] < cutoff:
                arrivals.popleft()
        while self._pairs and self._pairs[0][0] < cutoff:
            self._pairs.popleft()

    def _report(self):
        now_ns = time.monotonic_ns()
        self._trim(now_ns)
        signed = [sample[1] for sample in self._pairs]
        if not signed:
            self._empty_reports += 1
            if self._empty_reports % 5 == 1:
                self.get_logger().warning(
                    "Waiting for a synchronized RGB-depth pair..."
                )
            return

        self._empty_reports = 0
        absolute = [abs(value) for value in signed]
        color_count = len(self._arrivals["color"])
        depth_count = len(self._arrivals["depth"])
        pair_count = len(signed)
        available = min(color_count, depth_count)
        success = (
            min(100.0, 100.0 * pair_count / available)
            if available
            else 0.0
        )
        unpaired = max(0, available - pair_count)

        self.get_logger().info(
            "RGB-D stamps %.0fs: color=%.2fHz depth=%.2fHz "
            "paired=%.2fHz success=%.1f%% unpaired~=%d | "
            "signed_ms mean=%.2f p50=%.2f min=%.2f max=%.2f | "
            "abs_ms p50=%.2f p95=%.2f max=%.2f | "
            "reverse=%d/%d zero=%d/%d"
            % (
                self._window_ns / 1e9,
                _rate(self._arrivals["color"]),
                _rate(self._arrivals["depth"]),
                _rate(deque(sample[0] for sample in self._pairs)),
                success,
                unpaired,
                statistics.fmean(signed),
                _percentile(signed, 50),
                min(signed),
                max(signed),
                _percentile(absolute, 50),
                _percentile(absolute, 95),
                max(absolute),
                self._reverse_count["color"],
                self._reverse_count["depth"],
                self._zero_stamp_count["color"],
                self._zero_stamp_count["depth"],
            )
        )


def main(args=None):
    """Run the RGB-depth timestamp monitor."""
    rclpy.init(args=args)
    node = RgbdStampMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
