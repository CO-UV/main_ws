"""What the mission says out loud.

Deliberately a separate table from DISPLAY_TEXT rather than a reuse of it: the
Korean voice reads text as written, so the acronyms the operator reads on
screen - SLAM, UGV, GPS, ArUco, 3D - have to be spelled the way they are
spoken, and a screen line that ends in a question mark reads better aloud
without one.
"""
from ..mission.state_machine import MissionState

SPOKEN_STATE = {
    MissionState.DISTRESS_RECEIVED: "조난 신호를 수신했습니다",
    MissionState.POLYGON_SETTING: "드론 자동 탐색 영역을 지정합니다",
    MissionState.OFFBOARD_COMMAND: "드론 비행 오프보드 명령을 송신합니다",
    MissionState.UAV_SEARCHING: "드론이 자율 비행을 시작합니다",
    MissionState.MARKER_NETWORK_START: "아르코 마커 탐색 네트워크를 가동합니다",
    MissionState.SLAM_STARTING: "비주얼 슬램을 초기화합니다",
    MissionState.MAPPING: "자율 탐색과 삼차원 환경지도 생성을 시작합니다",
    MissionState.RETURNING: "조난자 위치 특정을 완료했습니다. 나머지 비행 후 복귀합니다",
    MissionState.MAP_SAVING: "맵을 저장합니다",
    MissionState.MAP_PROCESSING: "맵 평탄화 및 후처리를 시작합니다",
    MissionState.FINAL_MAP: "환경지도 생성을 완료했습니다",
    MissionState.PATH_CONFIRM: "글로벌 패스를 생성하시겠습니까",
    MissionState.PATH_GENERATING: "글로벌 패스를 생성합니다",
    MissionState.PATH_VIEW: "글로벌 패스 생성을 완료했습니다",
    MissionState.GPS_CONVERTING: "해당 경로를 지 피 에스 좌표계 값으로 변환합니다",
    MissionState.GPS_CONFIRM: "변환된 좌표값 파일을 유 지 브이에 전달하시겠습니까",
    MissionState.COMPLETE: "임무 경로 생성을 완료했습니다",
    MissionState.ERROR: "임무 오류가 발생했습니다",
}

# Background processes that carry no mission state of their own. `slam`,
# `postprocess` and `path` are left out on purpose: their stage is announced
# the moment the state changes, and saying both would talk over itself.
PROCESS_SPEECH = {
    "decompressor": "영상 압축 해제 노드를 시작합니다",
    "bag": "임무 데이터 녹화를 시작합니다",
    "live_rviz": "실시간 지도 뷰어를 시작합니다",
}


def spoken_state(state):
    """The line for a state, or None when the state says nothing aloud."""
    return SPOKEN_STATE.get(state)
