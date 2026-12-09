from enum import Enum, auto


class MissionState(Enum):
    IDLE = auto()
    DISTRESS_RECEIVED = auto()
    POLYGON_SETTING = auto()
    OFFBOARD_COMMAND = auto()
    UAV_SEARCHING = auto()
    MARKER_NETWORK_START = auto()
    SLAM_STARTING = auto()
    MAPPING = auto()
    RETURNING = auto()
    MAP_SAVING = auto()
    MAP_PROCESSING = auto()
    FINAL_MAP = auto()
    PATH_CONFIRM = auto()
    PATH_GENERATING = auto()
    PATH_VIEW = auto()
    GPS_CONVERTING = auto()
    GPS_CONFIRM = auto()
    COMPLETE = auto()
    ERROR = auto()


DISPLAY_TEXT = {
    MissionState.IDLE: "CO-UV 로고를 눌러 임무를 시작하십시오",
    MissionState.DISTRESS_RECEIVED: "조난자 위치 수신",
    MissionState.POLYGON_SETTING: "드론 자동 탐색 폴리곤 영역 지정 중...",
    MissionState.OFFBOARD_COMMAND: "드론 비행 Offboard 명령 송신",
    MissionState.UAV_SEARCHING: "드론 자율 비행 중...",
    MissionState.MARKER_NETWORK_START: "조난자 ArUco 마커 탐색 네트워크 가동 중...",
    MissionState.SLAM_STARTING: "Visual SLAM 초기화 중...",
    MissionState.MAPPING: "자율 탐색 및 3D 환경지도 생성 중...",
    MissionState.RETURNING: "조난자 위치 특정 완료 / 나머지 비행 후 복귀합니다",
    MissionState.MAP_SAVING: "맵 저장 중...",
    MissionState.MAP_PROCESSING: "맵 평탄화 및 후처리 중...",
    MissionState.FINAL_MAP: "환경지도 생성 완료",
    MissionState.PATH_CONFIRM: "Global Path를 생성하시겠습니까?",
    MissionState.PATH_GENERATING: "Global Path 생성 중...",
    MissionState.PATH_VIEW: "Global Path 생성 완료",
    MissionState.GPS_CONVERTING: "해당 경로를 GPS 좌표계 값으로 변환 중...",
    MissionState.GPS_CONFIRM: "변환된 좌표값 파일을 UGV에 전달하시겠습니까?",
    MissionState.COMPLETE: "임무 경로 생성 완료",
    MissionState.ERROR: "MISSION ERROR",
}


# The stages before SLAM are scripted rather than driven by a real UAV, so
# their screen time is set here, in order. Every hold is at least twice the
# pacing this ran at before it was narrated (2000, 1800, 1500, 1500, 1500), and
# each was then widened to clear the measured length of its own spoken line
# with room for the synthesis - a stage must not change while it is still being
# read out. SLAM_STARTING closes the sequence and holds for nothing: the real
# launch takes over from there.
MINIMUM_STAGE_HOLD_MS = {
    MissionState.DISTRESS_RECEIVED: 4000,
    MissionState.POLYGON_SETTING: 3600,
    MissionState.OFFBOARD_COMMAND: 3000,
    MissionState.UAV_SEARCHING: 3000,
    MissionState.MARKER_NETWORK_START: 3000,
}

PRE_SLAM_SEQUENCE = (
    (MissionState.DISTRESS_RECEIVED, 4000),   # 2.1 s of speech
    (MissionState.POLYGON_SETTING, 4000),     # 2.9 s
    (MissionState.OFFBOARD_COMMAND, 4200),    # 3.3 s
    (MissionState.UAV_SEARCHING, 3400),       # 2.5 s
    (MissionState.MARKER_NETWORK_START, 4500),  # 3.6 s
    (MissionState.SLAM_STARTING, 0),
)

STAGE_HOLD_MS = dict(PRE_SLAM_SEQUENCE)
PRE_SLAM_NEXT = {
    state: PRE_SLAM_SEQUENCE[index + 1][0]
    for index, (state, _hold) in enumerate(PRE_SLAM_SEQUENCE[:-1])
}


class InvalidTransition(RuntimeError):
    pass


class MissionStateMachine:
    """Small explicit FSM; external work must report completion to advance."""

    _allowed = {
        MissionState.IDLE: {MissionState.DISTRESS_RECEIVED},
        MissionState.DISTRESS_RECEIVED: {MissionState.POLYGON_SETTING},
        MissionState.POLYGON_SETTING: {MissionState.OFFBOARD_COMMAND},
        MissionState.OFFBOARD_COMMAND: {MissionState.UAV_SEARCHING},
        MissionState.UAV_SEARCHING: {MissionState.MARKER_NETWORK_START},
        MissionState.MARKER_NETWORK_START: {MissionState.SLAM_STARTING},
        MissionState.SLAM_STARTING: {
            MissionState.MAPPING, MissionState.MAP_SAVING, MissionState.ERROR,
        },
        MissionState.MAPPING: {MissionState.RETURNING, MissionState.MAP_SAVING, MissionState.ERROR},
        MissionState.RETURNING: {MissionState.MAP_SAVING, MissionState.ERROR},
        MissionState.MAP_SAVING: {MissionState.MAP_PROCESSING, MissionState.ERROR},
        MissionState.MAP_PROCESSING: {MissionState.FINAL_MAP, MissionState.ERROR},
        MissionState.FINAL_MAP: {MissionState.PATH_CONFIRM},
        MissionState.PATH_CONFIRM: {MissionState.PATH_GENERATING, MissionState.ERROR},
        MissionState.PATH_GENERATING: {MissionState.PATH_VIEW, MissionState.ERROR},
        MissionState.PATH_VIEW: {MissionState.GPS_CONVERTING},
        MissionState.GPS_CONVERTING: {MissionState.GPS_CONFIRM, MissionState.ERROR},
        MissionState.GPS_CONFIRM: {MissionState.COMPLETE},
        MissionState.ERROR: {MissionState.MAP_PROCESSING, MissionState.PATH_GENERATING},
    }

    def __init__(self, on_change=None):
        self.state = MissionState.IDLE
        self.on_change = on_change

    def transition(self, target, detail=""):
        if target not in self._allowed.get(self.state, set()):
            raise InvalidTransition(f"{self.state.name} -> {target.name}")
        previous = self.state
        self.state = target
        if self.on_change:
            self.on_change(previous, target, detail)
