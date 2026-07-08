# 메인 PC SLAM 파이프라인 구성 가이드 (Part 2)

이 문서는 [`MAIN_PC_SETUP.md`](MAIN_PC_SETUP.md)(UAV 영상 수신·압축 해제)의 **후속편**이다.
라즈베리파이(UAV)가 발행하는 **RGB-D 영상 + FC IMU(`/uav/imu`)** 를 받아,
메인 PC에서 **Visual Odometry → EKF 융합 → RTAB-Map SLAM** 을 돌리는 방법을 정리한다.

> 설계 배경/결정은 프로젝트 설계 문서 참고. 핵심만 요약하면:
> - **단일 IMU 아키텍처** — 카메라(D435IF) IMU는 보류(V4L2 파이프라인·udev 권한 문제), FC IMU(`/uav/imu`)를
>   EKF 주 IMU 겸 RTAB-Map 중력정렬 IMU로 **동시 사용**한다.
> - **VO** 는 RGB-D 이미지만으로 생성(카메라 IMU 없음).
> - **EKF**(robot_localization)가 VO + FC IMU 를 융합해 끊김 없는 `odom` 을 만든다.

---

## 0. 전체 파이프라인

```
                          [ 라즈베리파이 (UAV) ]
  /uav/camera/color/image_raw/compressed   (jpeg ~15fps)
  /uav/camera/depth/image_rect_raw/compressed (png ~5~9fps)
  /uav/camera/color/camera_info  /uav/camera/depth/camera_info
  /uav/imu   (sensor_msgs/Imu, ENU/FLU, ~45Hz, frame_id=imu_link)
                          │  Wi-Fi / ROS 2 DDS (같은 AP, ROS_DOMAIN_ID=23)
                          ▼
                          [ 메인 PC (main_ws) ]
  (Part 1) 압축 해제  → /main/uav/camera/color/image_raw
                       → /main/uav/camera/depth/image_rect_raw
                          │
  robot_state_publisher (URDF) ── 정적 TF (base_link↔camera↔optical, base_link↔imu_link)
                          │
  rgbd_odometry (VO) ─────────────▶ /vo/odom
                          │                 │
                          └── /uav/imu ──────┤
                                             ▼
  robot_localization ekf_node ───▶ /odometry/filtered   (odom→base_link TF)
                          │
  rtabmap ───────────────▶ /map, /rtabmap/cloud_map     (map→odom TF)
```

**TF 소유권 (중요 — 겹치면 안 됨):**
| TF | 누가 발행 |
|---|---|
| 정적(base_link↔센서) | `robot_state_publisher` (URDF) |
| `odom → base_link` | **EKF** (`ekf_node`) |
| `map → odom` | **RTAB-Map** |
| `/vo/odom` | rgbd_odometry — **TF는 발행하지 않음**(`publish_tf:=false`) |

---

## 1. 사전 조건 (패키지 설치)

Part 1 패키지에 더해:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-rtabmap-ros \
  ros-humble-robot-localization \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-tf2-ros ros-humble-tf2-tools \
  ros-humble-rviz2
```

환경변수는 Part 1과 동일(`ROS_DOMAIN_ID=23`, 동일 RMW, 같은 AP).

---

## 2. 시계 동기 (chrony) — 필수, 건너뛰지 말 것

카메라 타임스탬프(Pi 시계)와 IMU 타임스탬프(Pi 시계)가 메인 PC로 넘어온다.
Pi와 메인 PC의 시계가 어긋나면 RTAB-Map/EKF의 시간 동기가 깨져 **odom 이 안 나오거나 튄다.**

메인 PC를 NTP 서버로, Pi를 클라이언트로 두는 게 간단하다.

**메인 PC (`/etc/chrony/chrony.conf` 에 추가):**
```conf
# UAV(라즈베리파이)가 이 PC를 시간서버로 쓰도록 허용 (서브넷은 실제 대역으로)
allow 192.168.0.0/16
local stratum 10
```

**라즈베리파이 (`/etc/chrony/chrony.conf`):**
```conf
server <메인PC_IP> iburst prefer
```

양쪽 재시작 후 확인:
```bash
sudo systemctl restart chrony
chronyc tracking          # Pi 에서: 메인 PC 를 소스로, offset 이 ms 이하인지
chronyc sources -v
```

> 오프셋이 수십 ms 이상이면 SLAM 이 불안정하다. 목표는 1ms 내외.

---

## 3. TF / URDF (robot_state_publisher)

정적 TF(센서 장착 위치·자세, optical 프레임 회전)는 **URDF + robot_state_publisher** 로 발행한다.
(동료가 만든 URDF 사용 예정.)

### 3-1. 프레임 이름 대조 — 제일 중요

URDF 의 링크 이름이 **UAV 노드가 찍는 frame_id 와 정확히 일치**해야 TF 조회가 된다.

| UAV 노드가 쓰는 frame_id | 확인 |
|---|---|
| `base_link` | URDF 루트 |
| `imu_link` | FC IMU (`imu_bridge_node`) |
| `uav_realsense_color_optical_frame` | V4L2 컬러 이미지 |
| `uav_realsense_depth_optical_frame` | V4L2 뎁스 이미지 |

- 이름이 다르면: **UAV 쪽 노드는 frame_id 가 전부 파라미터**이므로 URDF 에 맞춰 launch 에서 바꾸면 된다
  (UAV 측 `uav_camera_system.launch.py` / `imu_bridge.launch.py`). URDF(진실의 원천)는 건드리지 않는 게 깔끔.
- **URDF 에 `imu_link`(FC)가 포함돼 있는지 반드시 확인.** 카메라 전용 URDF 라면 `base_link → imu_link`
  정적 TF 를 따로 발행해야 한다.

### 3-2. robot_state_publisher 실행

```bash
# xacro 면
xacro my_robot.urdf.xacro > /tmp/robot.urdf
ros2 run robot_state_publisher robot_state_publisher /tmp/robot.urdf
# 또는 launch 에서 robot_description 파라미터로 전달
```

### 3-3. TF 트리 검증

```bash
ros2 run tf2_tools view_frames        # frames.pdf 로 트리 확인
ros2 run tf2_ros tf2_echo base_link uav_realsense_color_optical_frame
```
`map → odom → base_link → {camera/optical, imu_link}` 가 하나로 이어져야 한다.

---

## 4. 이미지 준비 + 뎁스 정합 주의

- Part 1 의 압축 해제 노드로 `/main/uav/camera/color/image_raw`,
  `/main/uav/camera/depth/image_rect_raw` 를 만든다.
- `camera_info` 는 압축되지 않으므로 `/uav/camera/color/camera_info` 를 그대로 구독.

> **⚠️ 뎁스-컬러 정합(registration) 확인 필요.**
> RTAB-Map 의 `rgbd_odometry` 는 **뎁스가 컬러에 픽셀 정합(align)** 되어 있고, 뎁스가 컬러의
> `camera_info` 로 투영된다고 가정한다. V4L2 원시 캡처는 하드웨어 align 이 적용되지 않았을 수 있다.
> - 뎁스와 컬러 해상도/시야가 다르거나 정합이 안 돼 있으면 VO 가 엉킨다.
> - 확인: `rqt_image_view` 로 컬러/뎁스를 겹쳐 보거나, 뎁스가 컬러 프레임 기준인지 점검.
> - 정합이 안 돼 있으면: (a) Pi 측에서 정렬된 뎁스를 내보내거나, (b) 메인 PC 에서 `depth_image_proc`
>   의 `register` 노드로 뎁스를 컬러 프레임에 재투영. 이 부분은 실제 데이터로 검증 필요.

---

## 5. Visual Odometry — `rgbd_odometry`

```bash
ros2 run rtabmap_odom rgbd_odometry --ros-args \
  -r rgb/image:=/main/uav/camera/color/image_raw \
  -r depth/image:=/main/uav/camera/depth/image_rect_raw \
  -r rgb/camera_info:=/uav/camera/color/camera_info \
  -r imu:=/uav/imu \
  -r odom:=/vo/odom \
  -p frame_id:=base_link \
  -p approx_sync:=true \
  -p approx_sync_max_interval:=0.02 \
  -p wait_imu_to_init:=true \
  -p publish_tf:=false \
  -p Odom/Strategy:=0 \
  -p Vis/MaxFeatures:=1000
```

- `approx_sync:=true` — 컬러/뎁스 fps 가 낮고 다르므로 근사 동기 필수.
- `publish_tf:=false` — **odom→base_link TF 는 EKF 가 발행**하므로 여기선 끔.
- `wait_imu_to_init:=true`, `imu:=/uav/imu` — FC IMU 로 중력 초기화(자세 기준).
- VO 가 자꾸 끊기면(`lost`) 텍스처 부족·저조도·저 fps 문제. 조명/장면/fps 를 먼저 점검.

---

## 6. EKF 융합 — `robot_localization`

`~/main_ws/src/uav_slam/config/ekf.yaml`:

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 50.0
    sensor_timeout: 0.1
    two_d_mode: false            # 드론이므로 3D
    publish_tf: true             # odom→base_link 를 EKF 가 소유
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    # --- Visual Odometry (위치+자세) ---
    odom0: /vo/odom
    #            x     y     z    roll  pitch yaw   vx    vy    vz   vr    vp    vyw   ax    ay    az
    odom0_config: [true, true, true, true, true, true, false,false,false,false,false,false,false,false,false]
    odom0_relative: true         # 절대 점프 대신 상대 변화로 융합
    odom0_queue_size: 10

    # --- FC IMU (자세 + 각속도 + 가속도) ---
    imu0: /uav/imu
    #           x     y     z    roll  pitch yaw   vx    vy    vz   vr    vp    vyw   ax    ay    az
    imu0_config: [false,false,false,true, true, false,false,false,false,true, true, true, true, true, true]
    imu0_differential: false
    imu0_relative: false
    imu0_remove_gravitational_acceleration: true
    imu0_queue_size: 50
```

> - IMU 의 **yaw(절대 방위)는 융합에서 제외**했다(실내 지자기 신뢰 낮음). yaw 는 VO 가 담당.
>   야외에서 지자기가 믿을 만하면 `imu0_config` 의 yaw 자리를 `true` 로.
> - 공분산 튜닝은 실측 후. VO 가 튀면 `odom0` 신뢰를, IMU 가 드리프트하면 `imu0` 신뢰를 조정.

실행:
```bash
ros2 run robot_localization ekf_node --ros-args --params-file ekf.yaml
```

---

## 7. RTAB-Map SLAM

```bash
ros2 run rtabmap_slam rtabmap --ros-args \
  -r rgb/image:=/main/uav/camera/color/image_raw \
  -r depth/image:=/main/uav/camera/depth/image_rect_raw \
  -r rgb/camera_info:=/uav/camera/color/camera_info \
  -r odom:=/odometry/filtered \
  -r imu:=/uav/imu \
  -p frame_id:=base_link \
  -p subscribe_depth:=true \
  -p subscribe_rgbd:=false \
  -p approx_sync:=true \
  -p wait_for_transform:=0.3 \
  -p Rtabmap/DetectionRate:=1.0 \
  -p RGBD/NeighborLinkRefining:=true \
  --ros-args -p Mem/IncrementalMemory:=true
# 최초 실행 시 이전 DB 지우려면: -p Rtabmap/DatabasePath:=~/.ros/rtabmap.db 와 함께
#   ros2 run 인자에 --delete_db_on_start (또는 파라미터 Db/... ) 사용
```

- `odom:=/odometry/filtered` — **EKF 결과를 odom 으로 사용**(RTAB-Map 은 map→odom 만 발행).
- `imu:=/uav/imu` — 중력 정렬로 지도 수평 유지.
- 시각화: `ros2 run rtabmap_viz rtabmap_viz` 또는 RViz2 에서 `/rtabmap/cloud_map`, TF, `/odometry/filtered` 확인.

---

## 8. 통합 실행 순서 & 검증

권장 기동 순서(각 단계 확인 후 다음):

```text
1) (Pi) ros2 launch uav_camera_bringup uav_camera_system.launch.py   # 영상 + /uav/imu
2) (메인) Part 1 압축 해제 launch                                    # /main/uav/camera/*
3) (메인) robot_state_publisher (URDF)                               # 정적 TF
4) (메인) rgbd_odometry                                              # /vo/odom
5) (메인) ekf_node (ekf.yaml)                                        # /odometry/filtered, odom→base_link
6) (메인) rtabmap                                                    # /map, map→odom
7) (메인) rviz2 / rtabmap_viz
```

검증 체크리스트:
```bash
ros2 topic hz /uav/imu                     # ~45Hz (없으면 Pi/네트워크)
ros2 topic hz /main/uav/camera/color/image_raw
ros2 run tf2_tools view_frames             # map→odom→base_link→센서 연결 확인
ros2 topic echo /vo/odom --once            # VO 나오나
ros2 topic echo /odometry/filtered --once  # EKF 나오나
# RViz: Fixed Frame=map, PointCloud2=/rtabmap/cloud_map, TF, Odometry
```

> 참고: 이 라즈베리파이에서는 `ros2 topic hz/echo` 등 CLI 가 자주 멈추는 이슈가 있었다. 메인 PC(x86)에서는
> 정상일 가능성이 높지만, 검증이 막히면 간단한 rclpy 구독 스크립트로 대체하면 된다.

---

## 9. 트러블슈팅

| 증상 | 원인 / 조치 |
|---|---|
| `/vo/odom` 안 나옴 | 뎁스-컬러 정합(4절), `approx_sync`, 텍스처 부족. `rgbd_odometry` 로그 확인 |
| TF `lookup would require extrapolation` | 시계 동기(2절) 실패. `chronyc tracking` 확인 |
| `Could not find transform base_link→..._optical_frame` | URDF 링크 이름 불일치(3-1절). frame_id 대조 |
| EKF odom 이 튐/발산 | `two_d_mode:=false` 확인, IMU 좌표계(ENU/FLU)·공분산. odom0_relative 여부 |
| 지도가 90° 기울어짐 | optical 프레임 회전 TF 누락/오류(URDF 의 camera_link→optical) |
| TF 충돌(odom→base_link 두 번) | rgbd_odometry `publish_tf:=false` 인지 확인(EKF 만 발행) |
| yaw 가 계속 도는 느낌 | IMU yaw 융합 중이면 제외(6절). 실내 지자기 문제 |

---

## 부록: UAV(Pi)측 인터페이스 요약

| 토픽 | 타입 | 비고 |
|---|---|---|
| `/uav/camera/color/image_raw/compressed` | CompressedImage(jpeg) | frame `uav_realsense_color_optical_frame` |
| `/uav/camera/depth/image_rect_raw/compressed` | CompressedImage(png) | frame `uav_realsense_depth_optical_frame` |
| `/uav/camera/color/camera_info` | CameraInfo | 비압축 |
| `/uav/camera/depth/camera_info` | CameraInfo | 비압축 |
| `/uav/imu` | sensor_msgs/Imu | ENU/FLU, ~45Hz, frame `imu_link` |

> 미확정/검증 필요 항목: (a) URDF 프레임 이름 일치, (b) 뎁스-컬러 정합, (c) EKF·VO 파라미터 실측 튜닝,
> (d) 카메라-FC extrinsic 정확도(URDF 장착 회전).
