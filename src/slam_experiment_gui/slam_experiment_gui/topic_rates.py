"""Arrival rates for the camera-only SLAM pipeline, stage by stage.

A single "is SLAM alive" light cannot say where a run went wrong, and in
camera-only SLAM the answer is almost always a specific link in a six-stage
chain. So every stage is measured on its own topic, in order, and each stage
carries the diagnosis for its own silence: the first card reading zero names
the node to look at.

The rate itself is a sliding window over arrival times -- wall arrivals, not
header stamps. A replayed bag carries capture stamps from the original flight,
and the question these cards answer is whether data is reaching this machine
now.
"""

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Tuple


class TopicRate:
    """Sliding-window arrival rate, marked and read from different threads.

    `mark` runs on the rclpy spin thread and `hz` on the Qt thread, so the
    deque is held under a lock: without one a read can iterate the window
    while a stale arrival is being dropped from its left end.
    """

    def __init__(
        self,
        window_seconds: float = 3.0,
        stale_seconds: float = 2.0,
        clock=time.monotonic,
    ) -> None:
        self.window_seconds = window_seconds
        self.stale_seconds = stale_seconds
        self.clock = clock
        self.arrivals: deque = deque()
        self._lock = threading.Lock()

    def mark(self, stamp=None) -> None:
        now = self.clock() if stamp is None else stamp
        with self._lock:
            self.arrivals.append(now)
            while self.arrivals and now - self.arrivals[0] > self.window_seconds:
                self.arrivals.popleft()

    def hz(self, now=None) -> float:
        """Rate over the window, or 0.0 when nothing arrived recently.

        Two arrivals are the minimum that define an interval, so a single
        message reads as 0.0 rather than as an invented rate.
        """
        now = self.clock() if now is None else now
        with self._lock:
            if not self.arrivals or now - self.arrivals[-1] > self.stale_seconds:
                return 0.0
            if len(self.arrivals) < 2:
                return 0.0
            elapsed = self.arrivals[-1] - self.arrivals[0]
            count = len(self.arrivals)
        return (count - 1) / elapsed if elapsed > 0 else 0.0

    def seen(self) -> bool:
        """Whether anything ever arrived, regardless of how long ago."""
        with self._lock:
            return bool(self.arrivals)

    def reset(self) -> None:
        with self._lock:
            self.arrivals.clear()


@dataclass(frozen=True)
class PipelineStage:
    """One measured topic, with what its silence means."""

    key: str
    title: str
    topic: str
    message: str
    hint: str


#: The pipeline slam_bringup.launch.py assembles, in order. Topic names are
#: the launch files' defaults; overriding them on the command line leaves
#: these cards measuring the default, which is why each card shows its topic.
STAGES: Tuple[PipelineStage, ...] = (
    PipelineStage(
        key="link",
        title="UAV LINK",
        topic="/uav/camera/color/image_raw/compressed",
        message="CompressedImage",
        hint=(
            "UAV가 보내는 압축 컬러 스트림. 0이면 Wi-Fi/discovery 또는 "
            "라즈베리파이 카메라 노드 문제입니다 (SLAM 이전 단계)."
        ),
    ),
    PipelineStage(
        key="color",
        title="COLOR",
        topic="/main/uav/camera/color/image_raw",
        message="Image",
        hint=(
            "압축 해제된 컬러. LINK는 오는데 여기가 0이면 "
            "image_decompressor_node를 보세요 ('압축 해제' 옵션)."
        ),
    ),
    PipelineStage(
        key="depth",
        title="DEPTH",
        topic="/main/uav/camera/depth/image_rect_raw",
        message="Image",
        hint=(
            "압축 해제된 depth. 컬러만 오고 여기가 0이면 depth 쪽 "
            "decompressor 또는 UAV의 depth 발행이 끊긴 것입니다."
        ),
    ),
    PipelineStage(
        key="registered",
        title="REGISTERED",
        topic="/main/uav/camera/depth_registered/image_rect",
        message="Image",
        hint=(
            "컬러 프레임에 정합된 depth. VO와 RTAB-Map이 실제로 먹는 입력입니다. "
            "COLOR/DEPTH는 오는데 0이면 depth registration 또는 camera_info가 "
            "문제입니다."
        ),
    ),
    PipelineStage(
        key="imu",
        title="IMU",
        topic="/uav/imu",
        message="Imu",
        hint=(
            "FC 자세·각속도. SLAM 입력은 아니고 중력 기준으로만 쓰입니다. "
            "IMU 옵션을 켠 채로 여기가 0이면 VO 가 초기화를 기다리며 "
            "멈춰 섭니다."
        ),
    ),
    PipelineStage(
        key="odom",
        title="VO ODOM",
        topic="/vo/odom",
        message="Odometry",
        hint=(
            "Visual odometry 출력. REGISTERED는 오는데 0이면 VO가 아직 초기화 "
            "중이거나 특징점을 잡지 못한 상태입니다."
        ),
    ),
    PipelineStage(
        key="rtabmap",
        title="RTAB-MAP",
        topic="/rtabmap/info",
        message="rtabmap_msgs/Info",
        hint=(
            "RTAB-Map이 노드를 추가할 때마다 발행합니다. Rtabmap/DetectionRate "
            "설정값이 상한이라 카메라보다 훨씬 낮은 것이 정상입니다."
        ),
    ),
)

STAGES_BY_KEY = {stage.key: stage for stage in STAGES}


def reading(hz: float, seen: bool) -> Tuple[str, str, str]:
    """Headline, state text and tone for one stage's rate.

    Never-arrived and went-quiet are different faults -- a topic nobody
    publishes versus one that stopped -- so they get different words. Only
    the second is an error; before a run starts, every card is simply idle.
    """
    if hz > 0.0:
        return f"{hz:.1f}", "수신 중", "live"
    if seen:
        return "0.0", "끊김", "error"
    return "—", "대기", "off"
