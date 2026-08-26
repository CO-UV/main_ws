# 메인 PC Camera-Only RGB-D SLAM 구성 가이드

이 문서는 UAV가 발행하는 RGB-D 카메라 데이터만 사용해 메인 PC에서
Visual Odometry와 RTAB-Map을 실행하는 현재 표준 구성을 설명한다.

이 프로젝트에서는 IMU 융합과 EKF를 사용하지 않는다. `/uav/imu`,
`robot_localization`, `/odometry/filtered`는 SLAM 입력이나 TF 생성에 참여하지 않는다.

## 1. 전체 파이프라인

```text
UAV Raspberry Pi
  ├─ /uav/camera/color/image_raw/compressed
  ├─ /uav/camera/depth/image_rect_raw/compressed
  ├─ /uav/camera/color/camera_info
  └─ /uav/camera/depth/camera_info
                    │ Wi-Fi / ROS 2 DDS
                    ▼
Main PC
  image_decompressor
    ├─ /main/uav/camera/color/image_raw
    ├─ /main/uav/camera/depth/image_rect_raw
    └─ image stamp에 맞춘 local CameraInfo
                    │
  robot_state_publisher ── base_link ↔ camera optical frames
                    │
  depth_image_proc/RegisterNode
    └─ /main/uav/camera/depth_registered/image_rect
                    │
  rgbd_odometry
    ├─ /vo/odom
    └─ odom → base_link TF
                    │
  RTAB-Map
    ├─ /map, /rtabmap/cloud_map
    └─ map → odom TF
                    │
  aruco_detector (TF를 발행하지 않는 독립 소비자)
    ├─ /main/aruco/debug_image, /main/aruco/poses
    ├─ /main/aruco/markers
    └─ aruco_markers.jsonl (odom 프레임, 3초 연속 검출 확정)
```

TF 소유권은 다음과 같이 하나씩만 갖는다.

| TF | 발행 노드 |
|---|---|
| `base_link ↔ camera frames` | `robot_state_publisher` |
| `odom → base_link` | `rgbd_odometry` |
| `map → odom` | RTAB-Map |

## 2. 필요한 패키지

```bash
sudo apt update
sudo apt install -y \
  ros-humble-rtabmap-ros \
  ros-humble-depth-image-proc \
  ros-humble-realsense2-description \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-tf2-ros ros-humble-tf2-tools \
  ros-humble-rviz2
```

## 3. 입력 데이터와 시간

카메라의 `header.stamp`는 UAV 캡처 시각이어야 하며 메인 PC에서 임의로
현재 시각으로 덮어쓰면 안 된다. RGB와 Depth가 서로 다른 장치 시계에서 찍히는
구조라면 먼저 송신부 시계를 맞춰야 한다.

메인 PC의 압축 해제 노드는 다음 정책을 적용한다.

- 송신 이미지 stamp 보존
- 중복 또는 역순 stamp 프레임 제거
- 최신 CameraInfo calibration을 각 이미지 stamp로 복제해 로컬 재발행
- RGB-D stamp monitor를 통한 수신률, pair rate, p95 시간차 측정

기본 동기화 허용치는 50ms다. 30초 측정에서 `abs_ms p95 <= 20ms`, paired rate가
13.5Hz 이상이면 20ms로 줄여 시험할 수 있다.

## 4. Depth registration

UAV가 보내는 원본 Depth는 depth optical frame의 intrinsics를 사용하므로 컬러
영상과 픽셀 정합되어 있지 않을 수 있다. 기본 bringup은 `depth_image_proc`로
Depth를 color frame에 재투영한다.

주요 토픽은 다음과 같다.

| 역할 | 토픽 |
|---|---|
| RGB 입력 | `/main/uav/camera/color/image_raw` |
| 원본 Depth | `/main/uav/camera/depth/image_rect_raw` |
| Color CameraInfo | `/main/uav/camera/color/camera_info` |
| Depth CameraInfo | `/main/uav/camera/depth/camera_info` |
| 등록된 Depth | `/main/uav/camera/depth_registered/image_rect` |

등록 정확도는 `camera_only.urdf.xacro`의 color/depth extrinsic에 의존한다.
Depth 경계가 컬러 경계와 어긋나면 실제 장착각과 카메라 보정을 확인해야 한다.

## 5. 실행

전체 camera-only 파이프라인의 정식 진입점은 하나다.

```bash
cd ~/main_ws
source install/setup.bash
ros2 launch uav_slam slam_bringup.launch.py
```

압축 해제 노드를 별도로 실행 중이면 중복 publisher를 막기 위해 다음과 같이 실행한다.

```bash
ros2 launch uav_slam slam_bringup.launch.py decompress:=false
```

주요 런치 인자:

| 인자 | 기본값 | 의미 |
|---|---:|---|
| `decompress` | `true` | 압축 해제 노드 함께 실행 |
| `register_depth` | `true` | Depth-to-color registration 실행 |
| `rviz` | `true` | camera-only RViz 실행 |
| `stamp_monitor` | `true` | RGB-D timestamp 통계 출력 |
| `approx_sync_max_interval` | `0.05` | RGB-D 최대 stamp 차이(초) |
| `slam_depth_topic` | registered depth | VO/RTAB-Map이 구독할 Depth 토픽 |
| `sync_queue_size` | `10` | VO/RTAB-Map 동기화 큐 크기 |
| `odom_reset_countdown` | `10` | 연속 VO 실패 후 reset 기준 |
| `database_path` | `~/.ros/rtabmap.db` | 저장할 RTAB-Map DB 경로 |
| `delete_db_on_start` | `true` | 시작할 때 선택한 DB 초기화 |
| `aruco` | `true` | ArUco 마커 검출 함께 실행 |
| `marker_roles` | `1:ugv,2:survivor` | 마커 ID와 역할. 실제 인쇄 ID로 바꿀 것 |
| `marker_length` | `0.181` | 마커 바깥 검은 테두리 한 변 길이(m) |
| `marker_hold_seconds` | `3.0` | 마커 확정에 필요한 연속 검출 시간 |
| `model` | camera-only xacro | 정적 카메라 TF 모델 |

기존 `slam_camera_only.launch.py`는 호환 별칭으로만 남아 있다. 새 명령과 자동화에는
`slam_bringup.launch.py`를 사용한다.

UAV가 이미 color frame에 정합된 Depth를 발행해 registration을 끄는 경우에는
`register_depth:=false`와 함께 `slam_depth_topic`을 실제 정합 Depth 토픽으로 지정한다.

반복 실험에서는 이름과 DB 경로를 직접 관리하는 대신 GUI를 사용한다.

```bash
source ~/main_ws/install/setup.bash
ros2 run slam_experiment_gui slam_experiment_gui
```

GUI는 `~/main_ws/maps/<맵이름>/rtabmap.db`를 만들고 원본 로그, 해석 이벤트,
실행 옵션과 종료 후 map ID/closure 요약도 같은 폴더에 저장한다. 정상 종료 버튼은
Ctrl+C와 같은 SIGINT를 launch 전체에 전송한다. 기존 DB는 명시적으로 이어서 사용을
선택하지 않는 한 보호된다.

## 6. 검증

```bash
ros2 topic hz /main/uav/camera/color/image_raw
ros2 topic hz /main/uav/camera/depth/image_rect_raw
ros2 topic hz /main/uav/camera/depth_registered/image_rect
ros2 topic echo /vo/odom --once
ros2 run tf2_tools view_frames
```

정상 TF 체인은 다음과 같다.

```text
map → odom → base_link → camera_mount_link
                       ├─ uav_realsense_color_optical_frame
                       └─ uav_realsense_depth_optical_frame
```

## 7. Camera-only 지도 수평 기준

IMU 중력 방향이 없으므로 RTAB-Map은 바닥을 자동으로 수평 정렬하지 않는다.
시작 시점의 `base_link` 자세가 map 기준이 된다.

visual odometry의 roll/pitch 오차가 누적되면 실제로 평평한 바닥도 진행 방향을
따라 휘어질 수 있고, odometry가 reset되어 새 map ID가 생기면 맵 조각마다 수평
기준이 달라진다.

증상은 다음과 같이 구분한다.

| 증상 | 우선 확인할 원인 |
|---|---|
| 단일 Depth 점군부터 일정하게 기울어짐 | 카메라 장착 TF 또는 시작 자세 |
| 단일 Depth 점군의 평면 자체가 휘어짐 | Depth intrinsics, depth scale 또는 왜곡 |
| 시작은 평평하지만 이동할수록 휘어짐 | VO roll/pitch 누적 오차와 RGB-D 처리 공백 |
| 구간마다 각도가 갑자기 달라짐 | odometry reset과 분리된 map ID |

현재 xacro의 기본 장착 자세는 roll 0°, pitch 90°, yaw 0°다. 실제 장착각을 측정해
`camera_mount_roll`, `camera_mount_pitch`, `camera_mount_yaw`에 반영하고, 기체를
수평으로 둔 상태에서 SLAM을 시작해야 한다.

### 수평을 강제하려면

`Reg/Force3DoF=true`는 z 이동까지 고정하므로 고도가 변하는 UAV에는 적합하지 않다.

기체가 항상 수평이라는 제한된 시험에서는 VO 위치의 `x, y, z`와 yaw만 남기는 4DoF
출력 필터를 쓸 수 있다. 다만 실제 비행체는 이동할 때 roll/pitch가 변하므로 이를
무조건 0으로 만들면 점군이 왜곡된다. IMU 없이 실제 비행을 지원하려면 등록된
Depth의 바닥 평면 normal로 roll/pitch를 추정하는 별도 보정 단계가 필요하다.

```text
RGB-D -> rgbd_odometry (/vo/odom_raw)
                     + registered Depth 바닥 평면 추정
                     -> x/y/z/yaw 유지, roll/pitch 보정
                     -> /vo/odom + odom->base_link TF
                     -> RTAB-Map
```

현재 파이프라인에는 이 보정 노드가 포함되어 있지 않다. 대신 매핑이 끝난 뒤
map_id별로 바닥을 수평화하는 후처리가 있다 —
[HORIZONTAL_ALIGNMENT_METHOD.md](HORIZONTAL_ALIGNMENT_METHOD.md) 참고.

수평 보정은 VO 추적 실패를 복구하지 않는다. registered Depth의 처리율 저하나 긴
프레임 공백으로 odometry reset이 반복되면 입력 파이프라인부터 안정화해야 한다.

## 8. 트러블슈팅

| 증상 | 우선 확인할 항목 |
|---|---|
| `/vo/odom`이 나오지 않음 | RGB/Depth pair rate, registration, 텍스처와 조명 |
| `Messages arrived out of order` | raw image publisher 중복, 송신 timestamp 역순 |
| TF 과거 extrapolation | 중복 publisher, VO 처리 공백, 이미지/TF stamp 차이 |
| 등록 Depth가 컬러와 어긋남 | CameraInfo와 color-depth extrinsic |
| 지도가 기울거나 휘어짐 | 장착 TF, 시작 자세, VO roll/pitch drift |
| 처리 지연이 계속 증가 | Wi-Fi/DDS backlog, 큐 크기, Depth 처리율 |

ArUco 마커를 맵에 기록하는 방식과 후처리 정합은
[`ARUCO_MARKER_MAPPING.md`](ARUCO_MARKER_MAPPING.md)에 따로 정리돼 있다.

중복 publisher와 TF timestamp 문제의 실제 진단 기록은
[`0708_camera_only_tf_stamp_issue.md`](0708_camera_only_tf_stamp_issue.md)를 참고한다.
