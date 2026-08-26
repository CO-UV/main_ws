"""Translate RTAB-Map/VO console output into deduplicated Korean events."""

import re
import time
from typing import Dict, List, Optional

from .models import SlamEvent


ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
# Emitted by uav_aruco once a marker survives its continuous-detection window.
_MARKER_CONFIRMED_RE = re.compile(
    r"CONFIRMED marker (\d+) \[([^\]]+)\] after ([\d.]+)s / (\d+) frames"
)


class EventDetector:
    def __init__(self) -> None:
        self.current_map_id = 0
        self.node_maps: Dict[int, int] = {}
        self._last_emitted: Dict[str, float] = {}
        self._map_initialized = False

    @staticmethod
    def clean_line(line: str) -> str:
        return ANSI_RE.sub("", line).rstrip()

    def _event(
        self,
        key: str,
        severity: str,
        title: str,
        detail: str,
        raw: str,
        cooldown: float = 2.0,
    ) -> Optional[SlamEvent]:
        now = time.monotonic()
        if now - self._last_emitted.get(key, -1e9) < cooldown:
            return None
        self._last_emitted[key] = now
        return SlamEvent(
            kind=key,
            severity=severity,
            title=title,
            detail=detail,
            raw=raw,
        )

    def parse(self, raw_line: str) -> List[SlamEvent]:
        line = self.clean_line(raw_line)
        lower = line.lower()
        events: List[SlamEvent] = []

        if "odometry is reset" in lower or "increment map id" in lower:
            match = re.search(r"map id(?: to)?\s*(\d+)", line, re.IGNORECASE)
            previous = self.current_map_id
            self.current_map_id = (
                int(match.group(1)) if match else previous + 1
            )
            self._map_initialized = True
            event = self._event(
                "odom_reset",
                "critical",
                "Odometry reset / 새 Map ID",
                f"Map {previous}에서 Map {self.current_map_id}로 전환되었습니다.",
                line,
                cooldown=0.2,
            )
            if event:
                events.append(event)

        if "too low inliers" in lower or "registration failed" in lower:
            event = self._event(
                "registration_failed",
                "warning",
                "Visual odometry registration 실패",
                "특징점 inlier 부족 또는 RGB-D 정합 실패가 감지됐습니다.",
                line,
            )
            if event:
                events.append(event)

        if "odometry lost" in lower:
            event = self._event(
                "odom_lost_log",
                "critical",
                "Odometry Lost",
                "VO 로그가 odometry 추적 실패를 보고했습니다.",
                line,
                cooldown=1.0,
            )
            if event:
                events.append(event)

        bad_stamps = (
            "messages arrived out of order" in lower
            or "not valid consecutive stamps" in lower
        )
        if bad_stamps:
            event = self._event(
                "stamp_order",
                "warning",
                "Timestamp 순서 이상",
                "중복 publisher, 네트워크 지연 또는 역순 프레임을 확인하세요.",
                line,
                cooldown=5.0,
            )
            if event:
                events.append(event)

        if "extrapolation into the past" in lower:
            event = self._event(
                "tf_extrapolation",
                "warning",
                "TF 과거 extrapolation",
                "이미지 stamp보다 필요한 TF가 늦게 생성됐습니다.",
                line,
                cooldown=5.0,
            )
            if event:
                events.append(event)

        rejected = (
            "rejected loop closure" in lower
            or "loop closure rejected" in lower
            or re.search(r"loop closure.*rejected", lower) is not None
            or "rejected hypothesis" in lower
            or "cannot add local loop closure" in lower
            or ("rejecting" in lower and "closure" in lower)
        )
        if rejected:
            event = self._event(
                "loop_rejected",
                "warning",
                "Loop closure 후보 거절",
                "후보가 검출됐지만 기하 검증 또는 inlier 조건을 통과하지 못했습니다.",
                line,
                cooldown=0.5,
            )
            if event:
                events.append(event)

        accepted = (
            "global loop closure detected" in lower
            or "loop closure accepted" in lower
        )
        if accepted:
            event = self._event(
                "loop_accepted_log",
                "success",
                "Global loop closure 성공",
                "RTAB-Map 로그에서 loop closure 승인을 확인했습니다.",
                line,
                cooldown=0.5,
            )
            if event:
                events.append(event)

        marker_event = self._parse_marker_confirmation(line)
        if marker_event:
            events.append(marker_event)

        sync_event = self._parse_sync_report(line)
        if sync_event:
            events.append(sync_event)
        return events

    def _parse_marker_confirmation(self, line: str) -> Optional[SlamEvent]:
        """Surface a marker the ArUco node accepted after its hold time."""
        match = _MARKER_CONFIRMED_RE.search(line)
        if not match:
            return None
        marker_id, role, held, frames = match.groups()
        return self._event(
            f"aruco_confirmed_{marker_id}",
            "success",
            f"ArUco 마커 확정: {role} #{marker_id}",
            f"{float(held):.1f}초 / {frames}프레임 연속 검출로 확정되었습니다. "
            f"Map {self.current_map_id} 구간에 기록됩니다.",
            line,
            cooldown=0.5,
        )

    def _parse_sync_report(self, line: str) -> Optional[SlamEvent]:
        if (
            "RGB-D stamps" not in line
            or "paired=" not in line
            or "abs_ms" not in line
        ):
            return None
        pair = re.search(r"paired=([0-9.]+)Hz", line)
        p95 = re.search(r"abs_ms[^|]*p95=([-0-9.]+)", line)
        if not pair or not p95:
            return None
        pair_hz = float(pair.group(1))
        p95_ms = float(p95.group(1))
        if pair_hz >= 13.5 and p95_ms <= 20.0:
            return None
        return self._event(
            "sync_degraded",
            "warning",
            "RGB-D 동기화 불안정",
            f"paired={pair_hz:.2f}Hz, abs p95={p95_ms:.2f}ms "
            "(권장: 13.5Hz 이상, 20ms 이하)",
            line,
            cooldown=10.0,
        )

    def register_ref_node(self, node_id: int) -> None:
        if node_id > 0:
            self.node_maps[node_id] = self.current_map_id

    def update_map_from_info(
        self, map_id: int, ref_id: int
    ) -> Optional[SlamEvent]:
        """Apply the authoritative map ID reported by RTAB-Map statistics."""
        if map_id < 0:
            self.register_ref_node(ref_id)
            return None
        if not self._map_initialized:
            self.current_map_id = map_id
            self._map_initialized = True
            self.register_ref_node(ref_id)
            return None
        previous = self.current_map_id
        self.current_map_id = map_id
        self.register_ref_node(ref_id)
        if previous == map_id:
            return None
        return self._event(
            "odom_reset",
            "critical",
            "Odometry reset / 새 Map ID",
            f"Map {previous}에서 Map {map_id}로 전환되었습니다.",
            f"/rtabmap/info ref_id={ref_id} map_id={map_id}",
            cooldown=0.2,
        )

    def rejected_loop_event(
        self, ref_id: int, candidate_id: int, detail: str
    ) -> SlamEvent:
        return SlamEvent(
            kind="loop_rejected",
            severity="warning",
            title="Loop closure 후보 거절",
            detail=(
                f"노드 {ref_id} ↔ 후보 {candidate_id}; {detail}"
            ),
            source="/rtabmap/info",
            confidence="confirmed",
        )

    def loop_event(
        self, ref_id: int, loop_id: int, proximity: bool = False
    ) -> SlamEvent:
        self.register_ref_node(ref_id)
        left_map = self.node_maps.get(ref_id)
        right_map = self.node_maps.get(loop_id)
        relation = f"노드 {ref_id} ↔ {loop_id}"
        if left_map is not None and right_map is not None:
            relation += f" (Map {left_map} ↔ Map {right_map})"
        kind = "Proximity closure" if proximity else "Global loop closure"
        return SlamEvent(
            kind="loop_accepted",
            severity="success",
            title=f"{kind} 성공",
            detail=relation,
            source="/rtabmap/info",
            confidence="confirmed",
        )
