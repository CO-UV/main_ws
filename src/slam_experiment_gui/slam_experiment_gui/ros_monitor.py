"""Background ROS subscriptions used by the Qt dashboard."""

import queue
import threading
import time
from typing import Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import CompressedImage, Image, Imu

from .models import RosSignal
from .topic_rates import STAGES, TopicRate


def _camera_qos() -> QoSProfile:
    """Accept either camera QoS without a silent DDS mismatch.

    The UAV publishes BEST_EFFORT and the local decompressor publishes
    RELIABLE. A BEST_EFFORT subscriber matches both; a RELIABLE one matches
    only the second and then reports the UAV's own stream as dead. Same
    policy rgbd_stamp_monitor settled on.
    """
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=30,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )


class _MonitorNode(Node):
    def __init__(self, owner: "RosMonitor") -> None:
        super().__init__("slam_experiment_gui_monitor")
        self.owner = owner
        self.create_subscription(Odometry, "/vo/odom", self._on_odom, 10)
        self.create_subscription(Info, "/rtabmap/info", self._on_info, 10)
        # Image stages are counted only; nothing here decodes a frame, so the
        # callback must stay cheap enough to run at camera rate.
        camera_qos = _camera_qos()
        for stage in STAGES:
            if stage.message == "CompressedImage":
                message_type = CompressedImage
            elif stage.message == "Image":
                message_type = Image
            elif stage.message == "Imu":
                # The FC publishes BEST_EFFORT, same as the cameras, so the
                # shared camera profile matches it too.
                message_type = Imu
            else:
                # /vo/odom and /rtabmap/info are already subscribed above for
                # their contents; their rate is marked from those callbacks.
                continue
            self.create_subscription(
                message_type,
                stage.topic,
                self._rate_marker(stage.key),
                camera_qos,
            )

    def _rate_marker(self, key: str):
        rate = self.owner.rates[key]
        return lambda _message: rate.mark()

    def _on_odom(self, _message: Odometry) -> None:
        self.owner.mark_odom()
        self.owner.rates["odom"].mark()

    def _on_info(self, message: Info) -> None:
        self.owner.rates["rtabmap"].mark()
        stats = dict(zip(message.stats_keys, message.stats_values))
        map_id = int(round(stats.get("Loop/Map_id/", -1.0)))
        self.owner.signals.put(
            RosSignal(kind="ref", ref_id=message.ref_id, map_id=map_id)
        )
        if message.loop_closure_id > 0:
            self.owner.add_closure(
                "loop", message.ref_id, message.loop_closure_id
            )
        if message.proximity_detection_id > 0:
            self.owner.add_closure(
                "proximity", message.ref_id, message.proximity_detection_id
            )
        rejected = stats.get("Loop/RejectedHypothesis/", 0.0)
        candidate = int(
            round(stats.get("Loop/Highest_hypothesis_id/", 0.0))
        )
        if rejected > 0.0 and candidate > 0:
            value = stats.get("Loop/Highest_hypothesis_value/", 0.0)
            inliers = int(round(stats.get("Loop/Visual_inliers/", 0.0)))
            self.owner.add_rejection(
                message.ref_id,
                candidate,
                f"score={value:.3f}, visual inliers={inliers}",
            )


class RosMonitor:
    def __init__(self, signals: "queue.Queue[RosSignal]") -> None:
        self.signals = signals
        self.rates: Dict[str, TopicRate] = {
            stage.key: TopicRate() for stage in STAGES
        }
        self._lock = threading.Lock()
        self._last_odom: Optional[float] = None
        self._seen_closures = set()
        self._seen_rejections = set()
        self._stop = threading.Event()
        # Only tear down a context this monitor started. The post-processing
        # entry points in this package run rclpy in their own processes, but
        # co_uv_mission_gui imports from here in-process and owns a node of
        # its own; an unconditional shutdown would take that node with it.
        self._owns_context = False
        if not rclpy.ok():
            rclpy.init(args=[])
            self._owns_context = True
        self.node = _MonitorNode(self)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self) -> None:
        while rclpy.ok() and not self._stop.is_set():
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def mark_odom(self) -> None:
        with self._lock:
            self._last_odom = time.monotonic()

    def odom_snapshot(self) -> Tuple[bool, Optional[float]]:
        with self._lock:
            return self._last_odom is not None, self._last_odom

    def rate_snapshot(self) -> Dict[str, Tuple[float, bool]]:
        """Per-stage (hz, ever-seen), read from the Qt thread."""
        now = time.monotonic()
        return {
            key: (rate.hz(now), rate.seen())
            for key, rate in self.rates.items()
        }

    def reset_session(self) -> None:
        with self._lock:
            self._last_odom = None
            self._seen_closures.clear()
            self._seen_rejections.clear()
        for rate in self.rates.values():
            rate.reset()

    def add_closure(self, kind: str, ref_id: int, related_id: int) -> None:
        key = (kind, ref_id, related_id)
        reverse = (kind, related_id, ref_id)
        with self._lock:
            if key in self._seen_closures or reverse in self._seen_closures:
                return
            self._seen_closures.add(key)
        self.signals.put(
            RosSignal(kind=kind, ref_id=ref_id, related_id=related_id)
        )

    def add_rejection(
        self, ref_id: int, candidate_id: int, detail: str
    ) -> None:
        key = (ref_id, candidate_id)
        with self._lock:
            if key in self._seen_rejections:
                return
            self._seen_rejections.add(key)
        self.signals.put(
            RosSignal(
                kind="loop_rejected",
                ref_id=ref_id,
                related_id=candidate_id,
                detail=detail,
            )
        )

    def shutdown(self) -> None:
        self._stop.set()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        if self._owns_context and rclpy.ok():
            rclpy.shutdown()
            self._owns_context = False
