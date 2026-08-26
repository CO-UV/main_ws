# UAV Main PC Workspace

메인 PC에서 UAV(라즈베리파이)가 발행하는 카메라/상태 토픽을 수신하기 위한
ROS2 워크스페이스. Fast DDS Discovery Server + Super Client 구성을 사용한다
(핫스팟 등 멀티캐스트가 막힌 네트워크에서도 discovery가 되도록).

이 문서는 **다른 컴퓨터에 이 워크스페이스를 처음부터 그대로 재현**하기 위한
설치 가이드다. 배경 설계는 [MAIN_PC_SETUP.md](MAIN_PC_SETUP.md), 겪었던
문제와 원인 분석은 [TROUBLESHOOTING.md](TROUBLESHOOTING.md)에 따로 정리돼 있다.

## 0. 전제 조건

- Ubuntu 22.04 + ROS 2 Humble
- UAV와 **동일한 `ROS_DOMAIN_ID`**, 같은 L2 네트워크(같은 AP/핫스팟)

## 1. 패키지 설치

```bash
sudo apt update
sudo apt install -y \
  ros-humble-ros-base \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-compressed-image-transport \
  ros-humble-rqt-image-view \
  ros-humble-depth-image-proc \
  ros-humble-realsense2-description \
  ros-humble-robot-state-publisher \
  ros-humble-rtabmap-ros \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-xacro \
  python3-opencv \
  python3-numpy \
  python3-colcon-common-extensions
```

## 2. 저장소 클론 & 빌드

```bash
git clone https://github.com/CO-UV/main_ws.git ~/main_ws
cd ~/main_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

`scripts/start_discovery_server.sh`는 실행 권한이 있는 채로 커밋돼 있어서
클론하면 바로 실행 가능한 상태다 (혹시 안 되면 `chmod +x scripts/*.sh`).

## 3. `~/.bashrc` 설정 (ROS_DOMAIN_ID / Discovery Server / Super Client / SHM)

`config/bashrc.ros2.snippet`을 `~/.bashrc` 끝에 추가한다:

```bash
cat ~/main_ws/config/bashrc.ros2.snippet >> ~/.bashrc
source ~/.bashrc
```

> **주의**: `~/.bashrc`에 이미 `source /opt/ros/humble/setup.bash`가 있다면
> snippet에도 같은 줄이 있어서 중복 실행된다 (동작에는 문제없지만 신경 쓰이면
> snippet에서 그 한 줄만 지우고 병합할 것).

이 snippet이 하는 일 (자세한 배경은 TROUBLESHOOTING.md 참고):

| 설정 | 이유 |
|---|---|
| `ROS_DOMAIN_ID=23` | UAV와 반드시 동일해야 discovery 됨 |
| `ROS_DISCOVERY_SERVER` 자동 감지 (`ip route get`) | 핫스팟이라 IP가 고정이 아니라서, 터미널 열 때마다 현재 LAN IP로 자동 설정 |
| `ROS_SUPER_CLIENT=TRUE` | 이 PC의 `ros2 topic list`/`rqt` 등이 그래프 전체를 보게 함 |
| `FASTRTPS_DEFAULT_PROFILES_FILE` (`scripts/fastdds_shm_profile.xml`) | Discovery Server 모드에서도 로컬 토픽이 SHM을 쓰도록 강제 + SHM 세그먼트를 8MB로 확장 (기본 512KB는 raw 카메라 이미지보다 작아서 SHM이 조용히 UDP로 fallback됨 — 실측으로 확인된 문제, 상세는 TROUBLESHOOTING.md 3번) |

새 터미널을 열면 아래처럼 현재 설정이 바로 보인다:
```
ROS_DISCOVERY_SERVER: <이 PC의 IP>:11811  (ROS_DOMAIN_ID=23, SUPER_CLIENT=TRUE, SHM=on)
```

## 4. Fast DDS Discovery Server 상시 구동 (systemd --user)

```bash
mkdir -p ~/.config/systemd/user
cp ~/main_ws/config/fastdds-discovery-server.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now fastdds-discovery-server.service
systemctl --user status fastdds-discovery-server.service   # active (running) 인지 확인
```

로그인 세션이 없어도(재부팅 직후 등) 서비스가 자동 기동되게 하려면 linger를
켠다 (sudo 필요):
```bash
sudo loginctl enable-linger "$USER"
```

서버가 제대로 뜨면 `ss -ulnp | grep 11811`로 UDP 11811 포트가 리스닝 중인
것을 확인할 수 있다.

## 5. 동작 확인

```bash
ros2 daemon stop
ros2 daemon start
ros2 topic list        # /uav/... 와 /main/uav/... 가 보이면 정상
```

`ros2 daemon`은 최초 실행 시점의 환경을 캐싱하므로, `.bashrc`를 새로 적용한
직후나 IP가 바뀐 직후에는 위 두 줄로 재시작해줘야 한다.

## 6. UAV(라즈베리파이) 쪽 맞추기

이 메인 PC의 IP는 핫스팟 환경이라 유동적이다. UAV의 `ROS_DISCOVERY_SERVER`도
**이 PC가 현재 감지한 IP:11811**과 동일해야 한다. 아무 터미널에서나:
```bash
echo $ROS_DISCOVERY_SERVER
```
로 확인한 값을 UAV 쪽 환경변수에 반영한다. (UAV는 SUPER_CLIENT일 필요는
없고 일반 CLIENT로 충분.)

## 7. 카메라 수신 노드 실행

```bash
cd ~/main_ws
source install/setup.bash
ros2 launch uav_camera_receiver uav_camera_receiver.launch.py
```

압축된 컬러/뎁스 영상을 각각 `/main/uav/camera/color/image_raw`,
`/main/uav/camera/depth/image_rect_raw`로 압축 해제해서 재발행한다.

## 8. 수신 확인 체크리스트

```bash
ros2 topic hz /main/uav/camera/color/image_raw       # ~15Hz 나와야 정상
ros2 topic hz /main/uav/camera/depth/image_rect_raw
rqt_image_view /main/uav/camera/color/image_raw       # 색상 정상인지 육안 확인
```

`ros2 topic hz`가 몇 초씩 끊기거나 색상이 초록/자홍으로 깨져 보이면
[TROUBLESHOOTING.md](TROUBLESHOOTING.md)에 동일 증상과 원인 분석이 정리돼
있으니 먼저 확인할 것.

## 9. RGB-D SLAM 실행

이 워크스페이스의 SLAM은 **카메라 전용 RGB-D 파이프라인 하나만 사용한다.**
Visual odometry가 `/vo/odom`과 `odom -> base_link` TF를 직접 발행하고,
RTAB-Map은 `/vo/odom`을 사용해 `map -> odom` TF를 발행한다. IMU, EKF,
`/odometry/filtered`는 사용하지 않는다.

```bash
ros2 launch uav_slam slam_bringup.launch.py
```

압축 해제 노드가 이미 실행 중이면 중복 publisher와 timestamp 역전을 피하도록
`decompress:=false`를 지정한다.

```bash
ros2 launch uav_slam slam_bringup.launch.py decompress:=false
```

기존 `slam_camera_only.launch.py` 명령도 호환 별칭으로 계속 동작하지만, 새 실행
명령과 스크립트에서는 `slam_bringup.launch.py`를 사용할 것.

기본 동기화 허용치는 50 ms이고 큐 크기는 10이다. 런치에 포함된
`rgbd_stamp_monitor`가 압축 해제된 원본 RGB/Depth 헤더를 읽어 30초 이동 구간의
수신 Hz, pair Hz, signed 시간차, absolute p95, 역순 timestamp 수를 출력한다. 이
노드는 영상을 재발행하거나 timestamp를 변경하지 않는다.

```bash
ros2 launch uav_slam slam_bringup.launch.py \
  approx_sync_max_interval:=0.05 sync_queue_size:=10
```

30초 이상 측정한 `abs_ms p95`가 20 ms 이하이고 paired rate가 13.5 Hz 이상이면
`approx_sync_max_interval:=0.02`로 줄여 시험한다. pair rate가 떨어지면 0.05로
되돌린다. 모니터를 끄려면 `stamp_monitor:=false`를 지정한다.

Wi-Fi/DDS에서 늦게 도착한 중복 프레임은 압축 해제 노드가 제거하고, 그 과정에서도
송신 `header.stamp`는 그대로 보존한다. camera-only 구성은 프레임을 timestamp
순서대로 처리한다. 관련 진단 기록은
[0708_camera_only_tf_stamp_issue.md](0708_camera_only_tf_stamp_issue.md)를 참고한다.

### ArUco 마커

`slam_bringup.launch.py`는 ArUco 검출 노드를 함께 띄운다. 3초 연속으로 검출된
마커만 최종 검출로 인정해 `maps/<맵이름>/aruco_markers.jsonl`에 odom 프레임으로
기록하고, 맵 후처리 때 점군과 동일한 수평 정합 변환을 받아 RViz에 표시된다.

```bash
ros2 launch uav_slam slam_bringup.launch.py marker_roles:="3:ugv,7:survivor"
ros2 launch uav_slam slam_bringup.launch.py aruco:=false
```

마커 ID와 역할, `marker_length` 실측값 반영, 후처리 정합 방식은
[ARUCO_MARKER_MAPPING.md](ARUCO_MARKER_MAPPING.md)에 정리돼 있다.

### Camera-only 맵의 수평 기준

Camera-only 구성에는 IMU 중력 방향이 없으므로 RTAB-Map은 바닥을 자동으로
수평면으로 정렬하지 않는다. 시작 시점의 `base_link` 자세가 `map`의 기준이 되고,
visual odometry의 roll/pitch 오차가 누적되면 실제로 평평한 바닥도 진행 방향을 따라
휘어질 수 있다. odometry가 reset되어 새 map ID가 생성되면 맵 조각마다 수평 기준이
달라질 수도 있다.

현재 `camera_only.urdf.xacro`는 카메라 장착 자세를 roll 0도, pitch 90도, yaw
0도로 가정한다. 실제 장착각이 이 값과 다르거나 시작할 때 기체가 기울어져 있으면
맵 전체에 일정한 기울기가 생기므로, 실제 장착 roll/pitch를 측정해 URDF에 반영하고
기체를 수평으로 둔 상태에서 SLAM을 시작해야 한다.

증상은 다음과 같이 구분한다.

| 증상 | 우선 확인할 원인 |
|---|---|
| 단일 Depth 점군부터 일정하게 기울어짐 | 카메라 장착 TF 또는 시작 자세 |
| 단일 Depth 점군의 평면 자체가 휘어짐 | Depth intrinsics, depth scale 또는 왜곡 |
| 시작은 평평하지만 이동할수록 휘어짐 | VO roll/pitch 누적 오차와 RGB-D 처리 공백 |
| 구간마다 각도가 갑자기 달라짐 | odometry reset과 분리된 map ID |

고도가 변하는 UAV에 `Reg/Force3DoF=true`를 적용하면 `z`까지 고정되므로 적합하지
않다. 기체가 항상 수평이라는 제한된 시험에서는 VO 위치의 `x, y, z`와 yaw만
남기는 4DoF 출력 필터를 사용할 수 있다. 실제 비행체는 이동할 때 roll/pitch가
변하므로 이를 무조건 0으로 만들면 점군이 왜곡될 수 있다. IMU 없이 실제 비행을
지원하려면 아래처럼 등록된 Depth의 바닥 평면 normal로 roll/pitch를 추정하는
별도 보정 단계가 필요하다.

```text
RGB-D -> rgbd_odometry (/vo/odom_raw)
                     + registered Depth 바닥 평면 추정
                     -> x/y/z/yaw 유지, roll/pitch 보정
                     -> /vo/odom + odom->base_link TF
                     -> RTAB-Map
```

수평 보정은 VO 추적 실패를 복구하지 않는다. registered Depth의 처리율 저하나 긴
프레임 공백으로 odometry reset이 반복되는 경우에는 입력 파이프라인을 먼저
안정화해야 한다.

## 10. ArUco 마커 검출

등록된 depth와 color camera info를 사용해 ArUco pose와 거리 표시 영상을 발행한다.
`marker_length`는 인쇄된 마커의 바깥쪽 검은 테두리 한 변을 미터 단위로 지정한다.

```bash
ros2 launch uav_aruco aruco_detector.launch.py marker_length:=0.181
ros2 run rqt_image_view rqt_image_view /main/aruco/debug_image
```

특정 ID만 검출하려면 쉼표로 구분한다.

```bash
ros2 launch uav_aruco aruco_detector.launch.py allowed_ids:="1,2"
```

주요 출력은 `/main/aruco/debug_image`와 `/main/aruco/poses`다.

## 11. SLAM 실험 GUI

맵 이름별 DB 저장, camera-only SLAM 시작/정상 종료, 실시간 로그와 odometry/loop
closure 알림, 종료 후 map ID 분석을 한 화면에서 수행한다. `/vo/odom` 수신 상태와
`/rtabmap/info` 통계를 같이 사용하므로 loop closure 성공·거절과 현재 map ID를
단순 로그 문자열보다 확실하게 판별한다.

```bash
source ~/main_ws/install/setup.bash
ros2 run slam_experiment_gui slam_experiment_gui
```

DB와 로그는 `~/main_ws/maps/<맵이름>/`에 저장된다. `rtabmap.db` 외에도 원본 ROS
로그, 해석 이벤트 JSONL, 실행 옵션 JSON, 종료 후 DB 요약 JSON이 남는다. 같은 이름의
DB는 기본적으로 덮어쓰지 않으며, 이어서 매핑할 때만 GUI의 기존 DB 옵션을 선택한다.
종료 버튼은 전체 launch process group에 SIGINT를 보내므로 RTAB-Map이 DB를 정상
저장할 때까지 기다릴 것.
같은 이름의 DB는 자동으로 삭제하지 않으며, GUI에서 명시적으로 이어하기를 선택해야
다시 사용할 수 있다.

## 문서 구성

- **README.md** (이 문서) — 새 머신에 처음부터 재현하는 설치 가이드
- **[MAIN_PC_SETUP.md](MAIN_PC_SETUP.md)** — 워크스페이스/노드 구조 설계 배경
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** — 색상 깨짐, 프레임 드롭 등
  실제로 겪은 문제의 원인 분석과 해결 기록 (같은 증상 재발 시 먼저 확인)
- **[0708_camera_only_tf_stamp_issue.md](0708_camera_only_tf_stamp_issue.md)** —
  camera-only SLAM의 TF timestamp 및 중복 publisher 진단 기록
- **[V4L2_RGBD_SYNC_PLAN.md](V4L2_RGBD_SYNC_PLAN.md)** — V4L2 송신 구조를
  유지하면서 capture timestamp와 RGB-D 동기화를 개선하는 단계별 계획

## 저장소 구조

```
main_ws/
├── config/
│   ├── bashrc.ros2.snippet              # ~/.bashrc에 추가할 환경변수 블록
│   └── fastdds-discovery-server.service # systemd --user 유닛 템플릿
├── scripts/
│   ├── start_discovery_server.sh        # Discovery Server 실행 스크립트
│   └── fastdds_shm_profile.xml          # SHM 전송 강제 + 세그먼트 8MB 프로파일
└── src/
    ├── uav_camera_receiver/             # 압축 해제 노드 (color/depth)
    ├── uav_slam/                        # Camera-only RGB-D VO, RTAB-Map bringup
    ├── slam_experiment_gui/              # 실험 실행, 로그 해석, DB 요약 GUI
    └── uav_aruco/                       # ArUco 검출, pose/거리 발행
```
