"""Background ROS subscriptions used by the Qt dashboard."""

import queue
import threading
import time
from typing import Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rtabmap_msgs.msg import Info

from .models import RosSignal


class _MonitorNode(Node):
    def __init__(self, owner: "RosMonitor") -> None:
        super().__init__("slam_experiment_gui_monitor")
        self.owner = owner
        self.create_subscription(Odometry, "/vo/odom", self._on_odom, 10)
        self.create_subscription(Info, "/rtabmap/info", self._on_info, 10)

    def _on_odom(self, _message: Odometry) -> None:
        self.owner.mark_odom()

    def _on_info(self, message: Info) -> None:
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
        self._lock = threading.Lock()
        self._last_odom: Optional[float] = None
        self._seen_closures = set()
        self._seen_rejections = set()
        self._stop = threading.Event()
        if not rclpy.ok():
            rclpy.init(args=[])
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

    def reset_session(self) -> None:
        with self._lock:
            self._last_odom = None
        self._seen_closures.clear()
        self._seen_rejections.clear()

    def add_closure(self, kind: str, ref_id: int, related_id: int) -> None:
        key = (kind, ref_id, related_id)
        reverse = (kind, related_id, ref_id)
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
        if rclpy.ok():
            rclpy.shutdown()
