# V4L2 RGB-D 동기화 개선 계획

## 1. 목표

RealSense SDK로 전환하지 않고 현재 V4L2 기반 RGB/depth 송신 구조를 발전시킨다.

주요 목표는 다음과 같다.

- RGB와 depth를 각각 약 15 Hz로 유지한다.
- 실제 캡처 시각에 가까운 timestamp를 사용한다.
- RGB-depth 시간차를 측정하고 메인 PC에서 가장 가까운 프레임을 조합한다.
- JPEG/PNG 인코딩과 Wi-Fi 전송이 캡처 주기를 방해하지 않게 한다.
- 메인 PC의 RGB-D odometry가 순간적인 프레임 지연 때문에 유실되지 않게 한다.

## 2. 현재 문제

현재 RGB와 depth는 별도 V4L2 노드와 별도 ROS 타이머에서 처리된다.

```text
Color node: timer -> capture.read() -> JPEG encode -> now() -> publish
Depth node: timer -> dequeue frame -> now() -> PNG encode -> publish
```

두 토픽이 모두 15 Hz여도 다음 이유로 같은 시각의 프레임이 되지는 않는다.

- 두 타이머의 시작 위상이 다르다.
- 실제 장치 주기가 정확히 같지 않을 수 있다.
- Color와 depth가 서로 다른 V4L2 버퍼에서 독립적으로 나온다.
- Color timestamp에는 JPEG 인코딩 시간이 포함된다.
- ROS executor와 CPU 부하에 따라 타이머 실행 시점이 흔들린다.
- 프레임 누락 시 메인 PC synchronizer가 인접한 다른 프레임과 조합할 수 있다.

최신 SLAM 로그에서는 90개의 odometry 입력 중 63개가 20 ms 이상의 RGB-depth 차이를 보였다. 경고 프레임의 시간차는 평균 약 26.6 ms, 최대 약 34.9 ms였다.

## 3. 중요한 원칙

### 3.1 같은 FPS는 동기화를 의미하지 않는다

두 스트림이 모두 15 Hz여도 위상이 30 ms 어긋나 있으면 매 프레임의 시간차가 계속 약 30 ms로 유지될 수 있다.

```text
RGB:     0 ms ------ 67 ms ------ 133 ms
Depth:  30 ms ------ 97 ms ------ 163 ms
Diff:   30 ms        30 ms         30 ms
```

### 3.2 timestamp를 같게 덮어쓰는 것만으로는 해결되지 않는다

서로 다른 시점에 촬영된 프레임에 같은 timestamp를 넣어도 장면 내용은 동기화되지 않는다. 먼저 실제 캡처 시각을 측정하고 가장 가까운 프레임을 선택해야 한다.

### 3.3 압축과 전송은 캡처 timestamp에 영향을 주면 안 된다

timestamp는 JPEG/PNG 인코딩 이전에 결정해야 한다. 인코딩 시간과 Wi-Fi 전송 시간은 capture timestamp가 아니라 별도 지연 지표로 관리한다.

## 4. 단계별 개선안

## 4.1 1단계: 기존 노드 최소 수정

가장 먼저 Color timestamp 생성 위치를 이동한다.

현재 구조:

```python
ok, bgr = capture.read()
ok, encoded = cv2.imencode(".jpg", bgr, encode_params)
stamp = node.get_clock().now().to_msg()
```

수정 구조:

```python
ok, bgr = capture.read()
stamp = node.get_clock().now().to_msg()
ok, encoded = cv2.imencode(".jpg", bgr, encode_params)
```

Depth는 V4L2 frame dequeue 직후 timestamp를 생성하므로 현재 위치를 유지할 수 있다.

이 수정은 Color JPEG 인코딩 시간만큼 발생하는 timestamp 편향을 제거한다. 다만 별도 타이머와 별도 캡처 경로는 그대로이므로 완전한 동기화는 아니다.

추가로 다음을 적용한다.

- RGB와 depth 설정 FPS를 모두 15로 맞춘다.
- 이미지 publisher와 내부 큐는 `KEEP_LAST` 깊이 1~2를 사용한다.
- 오래된 프레임을 전송하기보다 최신 프레임을 유지한다.
- capture FPS, publish FPS, encode 시간을 각각 측정한다.

## 4.2 2단계: ROS 타이머에서 캡처 분리

ROS 타이머 콜백에서 동기식으로 캡처와 인코딩을 모두 수행하면 인코딩 시간이 다음 캡처 시점에 영향을 준다.

두 송신 노드는 합치지 않고, 각 프로세스 내부에서 캡처와 인코딩만 분리한다.

```text
Color process: V4L2 capture thread -> bounded raw queue -> JPEG worker -> publish
Depth process: V4L2 capture thread -> bounded raw queue -> PNG worker  -> publish
```

각 캡처 스레드는 V4L2 `poll()` 또는 blocking dequeue를 사용해 프레임이 준비되는 즉시 가져온다. ROS 타이머는 캡처 주기를 만드는 용도로 사용하지 않는다.

큐 정책은 다음과 같이 제한한다.

- 큐 크기 1~2
- 큐가 가득 차면 가장 오래된 프레임 폐기
- 프레임마다 capture timestamp 보존
- 인코딩 완료 시점과 송신 시점은 별도로 기록

이 구조는 CPU 부하가 생겨도 V4L2 dequeue와 인코딩이 서로의 주기를 직접 막지 않게 한다.

## 4.3 3단계: V4L2 버퍼 timestamp 사용

`node.get_clock().now()`는 ROS 코드가 프레임을 처리한 시각일 뿐 실제 캡처 시각이 아니다. 가능하면 `VIDIOC_DQBUF`가 제공하는 V4L2 버퍼 timestamp를 사용한다.

확인할 V4L2 정보는 다음과 같다.

- `v4l2_buffer.timestamp`
- `V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC`
- timestamp source가 SOE 또는 EOF인지 여부

Color의 `cv2.VideoCapture`는 V4L2 버퍼 메타데이터를 숨길 수 있다. 정확한 timestamp가 필요하면 Color도 depth와 동일하게 `linuxpy` 또는 직접 mmap/DQBUF 방식으로 캡처하는 것이 좋다. 이 변경도 캡처 백엔드는 V4L2를 그대로 사용한다.

V4L2 timestamp가 monotonic clock 기준이면 ROS 시간으로 변환하기 위한 offset을 노드 시작 시 계산한다.

```text
ros_offset_ns = ros_now_ns - monotonic_now_ns
ros_stamp_ns  = v4l2_monotonic_stamp_ns + ros_offset_ns
```

두 스트림이 같은 host monotonic clock을 사용해야 이 차이를 직접 비교할 수 있다.

## 4.4 4단계: 메인 PC RGB-depth 측정과 페어링

송신측 두 노드는 각 프레임을 독립적으로 발행한다. 메인 PC는 보존된 capture
timestamp를 기준으로 가장 가까운 RGB와 depth를 선택한다.

```python
while color_queue and depth_queue:
    color = color_queue[0]
    depth = depth_queue[0]
    dt = color.capture_ns - depth.capture_ns

    if abs(dt) <= max_pair_delta_ns:
        process_pair(color, depth, dt)
        color_queue.popleft()
        depth_queue.popleft()
    elif dt < 0:
        drop_color_frame()
    else:
        drop_depth_frame()
```

초기 `max_pair_delta`는 실제 분포를 측정한 후 정한다. 바로 10 ms로 제한하면 현재 구조에서는 대부분의 depth 프레임이 사라질 수 있다.

권장 적용 순서는 다음과 같다.

1. 제한 없이 `dt` 분포를 기록한다.
2. p50, p90, p95, max를 확인한다.
3. 캡처 구조 개선 후 20 ms 제한을 적용한다.
4. 안정적으로 충분한 페어가 유지되면 10~15 ms를 목표로 한다.

두 프레임의 timestamp를 강제로 같게 만들지 않는다. synchronizer는 두 원본
timestamp를 그대로 사용하고 signed/absolute `dt` 분포와 페어링 성공률을 별도로
기록한다.

## 4.5 5단계: 분리된 스트림의 위상 측정

두 프로세스는 독립적으로 `VIDIOC_STREAMON`을 수행하므로 소프트웨어 시작 순서만으로
동기화를 보장할 수 없다. 시작 직후부터 DQBUF timestamp 차이를 30초 이상 측정해
고정 위상차인지 주기 차이에 의한 drift인지 구분한다.

```text
Color: open -> set format/FPS -> queue buffers -> STREAMON -> capture worker
Depth: open -> set format/FPS -> queue buffers -> STREAMON -> capture worker
```

장치 내부 센서가 독립적으로 free-run하면 두 프로세스를 거의 동시에 시작해도 일정한
위상차가 생길 수 있다.

위상차가 일정하게 유지된다면 다음 실험도 가능하다.

- 스트림 시작 순서를 바꿔서 측정
- 한 스트림의 시작을 몇 ms 지연한 뒤 측정
- 30초 이상 `dt` 분포를 기록해 고정 offset인지 drift인지 구분

단순히 timestamp에서 고정 offset을 빼는 것은 진단과 페어 선택에는 사용할 수 있지만, 실제 촬영 시각 차이를 없애지는 못한다.

## 5. CameraInfo와 depth registration

V4L2를 사용해도 카메라 보정정보는 반드시 실제 값으로 제공해야 한다.

현재처럼 `CameraInfo`에 width와 height만 넣고 `K`, `D`, `R`, `P`를 비워두면 정확한 depth registration을 보장할 수 없다.

UAV 송신측에서 다음 정보를 보정 파일로 관리한다.

- Color intrinsics: `fx`, `fy`, `cx`, `cy`, distortion
- Depth intrinsics: `fx`, `fy`, `cx`, `cy`, distortion
- Depth-to-color rotation/translation
- Depth scale
- 실제 이미지 해상도와 보정 해상도의 일치 여부

Main PC의 `depth_image_proc::RegisterNode`를 유지한다면 UAV는 원본 depth와 두 CameraInfo를 발행하고, Main PC는 보정된 depth-to-color TF를 사용해야 한다.

## 6. Wi-Fi와 DDS 큐

Wi-Fi 지연은 원래 header timestamp 차이를 직접 만들지는 않지만 프레임 누락, 재전송, burst 도착과 처리 backlog를 만든다.

이미지 전송에서는 다음 정책을 검토한다.

- compressed image 구간은 작은 `KEEP_LAST` 큐 사용
- 오래된 프레임보다 최신 프레임 우선
- 손실 네트워크에서 RELIABLE 재전송이 backlog를 만드는지 측정
- 필요하면 송신/수신 compressed 구간만 BEST_EFFORT로 맞춤
- Main PC에서 압축해제한 후 RegisterNode로 보내는 구간은 현재 호환 QoS 유지

QoS를 한쪽만 변경하면 publisher/subscriber가 연결되지 않을 수 있으므로 UAV와 Main PC를 함께 변경해야 한다.

## 7. 필수 진단 지표

각 UAV 송신 노드는 최소한 다음 지표를 1초 주기로 출력하거나 diagnostic topic으로
발행한다.

```text
capture_hz
publish_hz
encode_ms_avg/max
capture_to_publish_ms
v4l2_sequence_drop_count
timestamp_reverse_count
timestamp_clock/source_flags
timestamp_fallback_active
publish_queue_age_ms
```

메인 PC 진단 노드는 다음 값을 계산한다.

```text
color_receive_hz
depth_receive_hz
paired_hz
pair_success_rate
signed_dt_ms_mean/p50/min/max
absolute_dt_ms_p50/p95/max
timestamp_reverse_count
```

`ros2 topic hz`만으로는 두 스트림의 동기화 상태를 알 수 없다. 반드시 프레임 쌍의 capture timestamp 차이를 직접 측정해야 한다.

## 8. 성공 기준

다음 조건을 만족하면 V4L2 기반 동기화가 SLAM에 충분히 개선된 것으로 판단한다.

- RGB와 depth capture rate가 각각 14~15 Hz 이상
- paired publish rate가 목표 depth rate의 90% 이상
- RGB-depth `dt` p95가 15~20 ms 이하
- 30초 테스트 동안 timestamp 역순 없음
- Main PC odometry `quality>0` 비율 95% 이상
- 설정된 `Odom/ResetCountdown` 동안 연속 odometry 실패와 자동 reset 없음
- SLAM 처리 지연이 지속적으로 증가하지 않음

## 9. 권장 구현 순서

1. Color timestamp를 JPEG 인코딩 전으로 이동한다.
2. 양쪽 캡처/인코딩 시간과 RGB-depth `dt`를 계측한다.
3. ROS 타이머 캡처를 blocking V4L2 capture worker로 교체한다.
4. Color도 V4L2 DQBUF timestamp를 읽을 수 있는 방식으로 통일한다.
5. 메인 PC에서 원본 header를 보존해 압축 해제하고 `dt` 진단 노드를 실행한다.
6. 측정된 p95와 pair rate에 맞춰 수신 synchronizer 범위를 조정한다.
7. CameraInfo와 depth-to-color extrinsic을 실제 보정값으로 교체한다.

## 10. 피해야 할 변경

- 독립적으로 촬영한 RGB/depth에 무조건 같은 timestamp 넣기
- 원인을 확인하지 않고 Main PC timestamp를 수신 시각으로 덮어쓰기
- 처음부터 `approx_sync_max_interval=0.02`로 줄여 대부분의 프레임 버리기
- 이미지 전송 큐를 크게 만들어 오래된 프레임까지 모두 처리하기
- FPS가 같다는 이유만으로 동기화가 완료됐다고 판단하기
- 보정되지 않은 CameraInfo로 registered depth의 정확성을 가정하기

## 결론

V4L2와 두 송신 노드의 분리 구조를 유지하면서 개선하려면 각 노드가 blocking DQBUF로
캡처하고 V4L2 버퍼 timestamp를 보존해야 한다. 메인 PC는 작은 큐로 압축을 해제하고,
원본 timestamp 기준으로 가장 가까운 RGB-depth 프레임을 선택하며, 실제 CameraInfo와
depth-to-color extrinsic을 사용한다.
