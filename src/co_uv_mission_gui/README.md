# CO-UV Mission Control

PyQt5 데스크톱 Mission Orchestrator입니다. 기존 camera-only SLAM, 기존
`slam_experiment_gui` 후처리, `ugv_bringup` Nav2 planner를 실행하고 상태를
감시합니다. IMU/EKF는 사용하지 않습니다.

```bash
colcon build --symlink-install --packages-select co_uv_mission_gui
source install/setup.bash
ros2 run co_uv_mission_gui mission_control
```

GUI를 띄우면 `uav_camera_receiver` 압축 해제 노드가 먼저 자동으로 실행됩니다.
COLOR/DEPTH 수신율 카드가 창을 연 순간부터 이 토픽을 읽고, 임무 중간에 이
노드를 다시 띄우면 SLAM 입력이 끊기기 때문에 SLAM에서는 `decompress:=false`로
실행합니다. 압축 해제 노드는 GUI와 수명을 함께합니다.

로고 클릭으로 임무 연출과 실제 SLAM 시작이 이어집니다. 실제 비행 완료
토픽이 연결되기 전에는 `MissionWindow.flight_complete()`가 통합 지점입니다.
SLAM 준비는 RGB, Depth, VO 세 토픽이 모두 수신된 경우에만 승인됩니다.
SLAM 실행 중 CO-UV 로고를 다시 누르면 같은 완료 인터페이스를 호출하여
SLAM을 정상 종료하고 맵 저장 및 후처리 단계로 계속 진행합니다. GUI를
종료하는 동작이 아닙니다.

SLAM이 시작되면 UAV가 보내는 모든 토픽(`/uav/**`, `/main/uav/**`)과 ArUco
디버그 이미지(`/main/aruco/debug_image`)를 `ros2 bag record`로 녹화합니다.
bag 디렉터리 이름은 SLAM 세션과 같은 미션 ID이며 `missions/<id>/bag/<id>`에
저장됩니다. 비행 완료 시점(`flight_complete()`)에 녹화를 정상 종료합니다.

## 음성 안내

임무의 각 단계와 백그라운드 프로세스 시작을 [piper](https://github.com/OHF-Voice/piper1-gpl)로
합성해 읽어줍니다. 설치는 한 번만 하면 됩니다.

```bash
src/co_uv_mission_gui/scripts/install_voice.sh
```

`~/.local/share/co-uv-voice/`에 piper와 한국어 모델(`ko_KR-kss-medium`)을 넣고,
`voice/worker.py`가 그 디렉터리만 `PYTHONPATH`에 얹어 별도 프로세스로 실행합니다.
**`pip install --user`로 설치하면 안 됩니다**: piper가 numpy 2를 끌고 오는데,
이 PC의 rclpy·VTK·cv_bridge 확장 모듈은 numpy 1로 빌드되어 있어 `_ARRAY_API not
found`로 임포트가 깨집니다. 합성이 GUI 스레드를 막지 않는 것도 별도 프로세스를
쓰는 이유입니다.

음성은 임무의 부속입니다. piper가 없거나 모델·사운드 장치가 없으면 이유를
이벤트 로그에 한 번 남기고 조용히 넘어가며, 임무 진행은 그대로입니다.
환경변수 `CO_UV_VOICE_HOME`, `CO_UV_VOICE_MODEL`로 위치를 바꿀 수 있습니다.

SLAM 이전의 연출 단계는 각 단계의 대사가 끝난 뒤에 다음 단계로 넘어가도록
이전보다 2배 이상 길게 유지합니다 (`mission/state_machine.py`의
`PRE_SLAM_SEQUENCE`).

## Global Path → GNSS waypoint → UGV

Global Path 생성이 끝나면 경로를 GNSS 좌표계 waypoint로 변환하는 단계를 거쳐,
"변환된 좌표값 파일을 UGV에 전달하시겠습니까?"를 30초 카운트다운과 함께 왼쪽
패널에서 묻습니다. 경로 생성 확인과 같은 방식이며, 미선택 시 자동으로
전달 단계로 넘어갑니다.

변환 결과는 `missions/<id>/navigation/ugv_waypoints.json`에 저장됩니다. NavFn
경로는 수 cm 간격이라 그대로는 rover waypoint가 될 수 없으므로 1 m 간격으로
솎되, 시작점(UGV)과 끝점(조난자)은 항상 남깁니다.

변환에는 맵 원점의 WGS84 기준점이 필요한데 아직 이를 측정하는 단계가 없습니다.
`CO_UV_MAP_DATUM="위도,경도"`가 설정되어 있으면 실제 위경도로 변환하고, 없으면
위경도를 지어내는 대신 맵 좌표 그대로 `"converted": false`로 저장합니다.
맵의 +x가 동쪽, +y가 북쪽이라고 가정합니다.

**전송은 아직 구현되어 있지 않습니다.** 실제 경로는 Main PC가 FrodoBots SDK의
로컬 HTTP REST 인터페이스로 waypoint 문서를 rover에 전달하고, UGV가 자체 GNSS와
주행 상태로 그 경로를 따라가는 구성입니다. 그 자리는
`managers/ugv_sender.py`(`UGVPathSender.enabled`)이며, 현재는 화면 연출만 하고
아무것도 송신하지 않습니다.

맵 후처리는 기존 `slam_experiment_gui`의 수평 정합, 2.5D map 및 Nav2 map
함수를 그대로 호출하는 유한 프로세스이며, 종료 코드와 manifest가 모두 있어야
성공으로 처리됩니다.
후처리 성공 뒤에는 manifest의 전체 수평 정합 3D Point Cloud와 정렬된 Marker를
GUI 안에서 직접 그립니다 (`widgets/map_view_3d.py`). VTK가 Qt 위젯이 이미 갖고
있는 자식 X 윈도우에 렌더링하므로, X top-level을 root로 되돌리는 컴포지터
(GNOME/XWayland)에서도 임베딩이 유지됩니다. Global Path는 같은 뷰에 겹쳐 그리며,
평면 Nav2 경로는 2.5D metadata의 중앙값 높이에 얹어 지면 위에 놓습니다.
최종 맵과 경로 단계에서 실행되는 RViz 프로세스는 없습니다.

`mission_final_map_viewer`는 `/mission/final_cloud` publish와 전용 RViz를 위한
독립 CLI로 남아 있습니다. GUI는 더 이상 이를 실행하지 않습니다.

실시간 SLAM 단계만 RViz 프로세스를 사용합니다. RTAB-Map 노드는
`namespace="rtabmap"`으로 실행되어 `/rtabmap/mapData`, `/rtabmap/cloud_map`,
`/rtabmap/info`를 발행하며, RViz는 `rtabmap_rviz_plugins/MapCloud`로 누적 맵을
표시합니다.
