# 0708 Camera-Only TF Stamp Issue

## Context

IMU/EKF 없이 카메라만으로 1차 SLAM 검증 중이다.

실행 의도:

```text
robot_state_publisher -> static TF
rgbd_odometry         -> /vo/odom, odom -> base_link TF
rtabmap               -> map -> odom TF
```

기대 TF 체인:

```text
map -> odom -> base_link -> uav_realsense_color_optical_frame
```

## Observed Problem

`/tf`에는 `odom -> base_link`가 올라오지만, RTAB-Map이 특정 timestamp에서
lookup할 때 실패한다.

실제 재현된 RTAB-Map 경고:

```text
Lookup would require extrapolation into the past.
Requested time 1783504230.322783
earliest data is at time 1783504230.347307
```

즉 TF 자체가 없는 문제가 아니라, RTAB-Map이 요청한 data stamp보다
VO가 발행한 `odom -> base_link` TF의 earliest stamp가 약 24.5ms 늦어서
과거 extrapolation이 발생한 상황이다.

## Verified Facts

- 현재 `slam_bringup.launch.py` 기준으로 `rgbd_odometry`가 `odom -> base_link`를 직접 발행한다.
- 런치 로그에서 확인된 값:

```text
publish_tf = true
wait_imu_to_init = false
odom_frame_id = odom
frame_id = base_link
```

- `tf2_echo odom base_link`는 latest 기준으로는 동작했다.
- 따라서 전체 TF 트리가 완전히 끊긴 것은 아니고, timestamp lookup 문제다.
- `/main/uav/camera/color/image_raw`, `/main/uav/camera/depth/image_rect_raw`,
  `/main/uav/camera/depth_registered/image_rect`의 stamp는 샘플링 시 단조 증가했다.

## Important Finding

처음 camera-only bringup을 기본값으로 띄웠을 때, 이미 Part1 압축해제 노드가
실행 중인 상태에서 launch가 또 압축해제 노드를 띄웠다.

결과:

```text
/main/uav/camera/color/image_raw       publisher count: 2
/main/uav/camera/depth/image_rect_raw  publisher count: 2
```

이 상태에서 `rgbd_odometry` 로그에 다음 경고가 반복됐다.

```text
Odometry: Detected not valid consecutive stamps
Messages arrived out of order
Dropping image/scan data
```

따라서 Part1이 이미 떠 있으면 camera-only SLAM은 다음처럼 실행해야 한다.

```bash
ros2 launch uav_slam slam_bringup.launch.py decompress:=false
```

`decompress:=false`로 재실행한 뒤에는 color/depth raw image publisher count가
각각 1개로 정상화됐다.

## Remaining Issue After Removing Duplicate Publishers

중복 publisher를 제거해도 RTAB-Map의 과거 extrapolation은 재현됐다.

관측된 직접 원인:

```text
RTAB-Map requested data stamp: 1783504230.322783
earliest odom->base_link TF:  1783504230.347307
gap:                          about 24.5 ms
```

즉 남은 문제는 VO TF stamp가 RTAB-Map이 동기화한 이미지/data stamp보다
조금 늦게 형성되는 케이스다.

## Related Runtime Parameters

확인된 주요 파라미터:

```text
/rtabmap wait_for_transform = 0.3
/rtabmap tf_tolerance       = 0.1
/rtabmap tf_delay           = 0.05
/rgbd_odometry always_process_most_recent_frame = true
```

VO 로그에서는 처리 지연과 드롭도 반복됐다.

```text
Dropping image/scan data with stamp ...
Detected not valid consecutive stamps ...
Registration failed: Too low inliers after bundle adjustment
RGB-D SLAM mode is enabled, memory is incremental but no odometry is provided.
```

따라서 TF timestamp 문제와 VO 안정성 문제가 같이 얽혀 있을 가능성이 높다.

## Current Hypothesis

1. 기본 실행 시에는 압축해제 노드 중복 실행이 stamp 중복/역전 문제를 만든다.
2. 중복을 제거해도, VO 처리 지연/드롭 때문에 `odom -> base_link` TF가
   RTAB-Map이 요청하는 data stamp보다 늦게 시작하거나 드문드문 발행된다.
3. 그 결과 RTAB-Map에서 `Lookup would require extrapolation into the past`가 발생한다.

## Follow-up Applied To The Main Bringup

- 항상 Part1이 이미 실행 중이면:

```bash
ros2 launch uav_slam slam_bringup.launch.py decompress:=false
```

- `approx_sync_max_interval`을 VO와 RTAB-Map에 함께 전달한다.
- `rgbd_odometry`는 `always_process_most_recent_frame=false`로 고정해 timestamp 순서대로 처리한다.
- 압축 해제 노드는 중복/역순 프레임을 제거하고 송신 stamp를 보존한다.
- `rgbd_stamp_monitor`가 pair rate, RGB-Depth stamp 차이와 역순 수를 보고한다.
- VO 품질 개선:
  - 텍스처 많은 장면
  - 조명 개선
  - 카메라 흔들림 줄이기
  - color/depth sync 및 frame rate 확인
- RTAB-Map이 `/vo/odom` 메시지와 이미지 stamp를 어떻게 매칭하는지 추가 샘플링.
