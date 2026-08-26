# 메인 PC 워크스페이스(main_ws) 구성 가이드

이 문서는 `uav_ws`(라즈베리파이 UAV 측)가 발행하는 토픽을 메인 PC에서 수신하기 위해
**메인 PC 쪽 워크스페이스(`main_ws`)를 어떻게 구성해야 하는지** 정리한 가이드다.
이 저장소(`uav_ws`)와는 별개의 워크스페이스이며, 이 문서는 참고용으로 `uav_ws`
저장소에 같이 보관한다.

받아야 하는 토픽 목록과 실행 절차는
[README.md의 "카메라 수신 노드 실행"](README.md#7-카메라-수신-노드-실행)을 따른다.
이 문서는 그걸 실제로 동작시키기 위한 **환경 설정 + 워크스페이스/노드 구조**를 다룬다.

> **참고**: 이 문서 작성 이후, 실제로는 멀티캐스트 discovery가 막힌 네트워크(핫스팟)
> 환경이라 아래 2번 항목과 달리 **Fast DDS Discovery Server + Super Client 구성을
> 사용 중**이다. 새 머신에 지금 실제로 쓰는 설정 그대로 적용하려면 이 문서 대신
> [README.md](README.md)를 따라갈 것. 이 문서는 초기 설계 배경 참고용으로 남겨둔다.

## 1. 사전 조건

메인 PC와 라즈베리파이(UAV)가 아래 조건을 동일하게 맞춰야 discovery가 된다.

```text
ROS 2 Humble (동일 배포판)
동일 ROS_DOMAIN_ID
동일 RMW 구현체 (기본 rmw_fastrtps_cpp)
같은 L2 네트워크 (같은 AP) — UDP 멀티캐스트가 라우터를 못 넘는 경우가 많음
```

메인 PC 패키지 설치 (Ubuntu 22.04 + Humble 기준):

```bash
sudo apt update
sudo apt install -y \
  ros-humble-ros-base \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-compressed-image-transport \
  python3-opencv \
  python3-colcon-common-extensions
```

## 2. 환경변수를 이렇게 두는 이유

`~/.bashrc`에 두 머신 모두 동일하게:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=23   # UAV와 반드시 동일한 값
```

Discovery Server를 쓰지 않는다면 `ROS_DISCOVERY_SERVER`는 아예 설정하지 말 것 (설정해두고
서버가 안 떠 있으면 discovery 자체가 실패한다 — 실제로 겪은 문제).

**진단하며 확인된 주의점:**

- `.bashrc`를 고쳐도 **이미 열려 있던 터미널에는 반영되지 않는다.** 새 터미널을 열거나
  `source ~/.bashrc`를 다시 실행해야 한다.
- `ros2 daemon`은 **최초 실행 시점의 환경(도메인/디스커버리 서버)을 캐시한 채로 계속
  떠 있는다.** 환경변수를 바꾼 뒤에 `ros2 topic list`가 비어 보이면 대부분 이 문제다:
  ```bash
  ros2 daemon stop
  ros2 daemon start
  ```
- 그래도 안 보이면 UAV 쪽에서 실제로 노드가 떠 있는지, 같은 AP/서브넷에 있는지부터
  확인할 것 (`ros2 node list`, `ping <라즈베리파이 IP>`).

## 3. 워크스페이스 구조

메인 PC는 UAV의 압축 영상을 압축 해제해서 `/main/uav/...` 네임스페이스로 다시
발행하고, SLAM과 ArUco 노드가 그 raw 이미지를 구독한다. 이 분리 덕분에 수신
문제와 SLAM 문제를 따로 진단할 수 있다.

현재 패키지 구성은 [README.md의 "저장소 구조"](README.md#저장소-구조)에 있다.

## 4. 압축 해제 노드

컬러와 뎁스는 같은 노드 클래스를 파라미터만 바꿔 두 번 띄운다. 구현은
`src/uav_camera_receiver/uav_camera_receiver/image_decompressor_node.py`에 있고,
아래 정책들이 왜 필요한지는 각각 링크한 기록에 남아 있다.

| 정책 | 이유 |
|---|---|
| 송신 `header.stamp` 보존 | 메인 PC 시각으로 덮어쓰면 RGB-D 동기화와 TF가 어긋난다 |
| 중복·역순 stamp 프레임 제거 | Wi-Fi/DDS가 오래된 프레임을 나중에 배달하면 VO가 초기화되지 않는다 ([0708 기록](0708_camera_only_tf_stamp_issue.md)) |
| 발행 QoS를 RELIABLE로 | `depth_image_proc`와 RTAB-Map이 RELIABLE로 구독하므로 BEST_EFFORT publisher는 아예 연결되지 않는다 |
| CameraInfo 구독은 BEST_EFFORT | UAV가 BEST_EFFORT로 발행해도 받도록. RELIABLE publisher도 함께 수용된다 |
| CameraInfo를 이미지 stamp로 복제 재발행 | 정합 노드가 이미지와 같은 stamp의 calibration을 받아야 한다 |

**문서에 코드를 옮겨 적지 않는다.** 예전에는 이 절에 노드 전문이 붙어 있었는데,
실제 코드가 위 정책들을 갖추는 동안 사본은 그대로 남아 이미 고친 버그를 되살리는
안내가 되어 있었다. 동작을 확인할 때는 항상 실제 파일을 볼 것.

## 5. Launch 파일

`src/uav_camera_receiver/launch/uav_camera_receiver.launch.py`가 컬러와 뎁스
디컴프레서를 각각의 토픽·인코딩 파라미터로 함께 띄운다.

```bash
ros2 launch uav_camera_receiver uav_camera_receiver.launch.py
```

SLAM까지 한 번에 띄울 때는 이 런치가
[`slam_bringup.launch.py`](MAIN_PC_SLAM_SETUP.md)에 포함되므로 따로 실행하지
않는다. 이미 실행 중이라면 중복 publisher를 피하기 위해 `decompress:=false`를
지정한다.

## 6. 빌드 및 실행

빌드 절차는 [README.md의 "저장소 클론 & 빌드"](README.md#2-저장소-클론--빌드)에
있다.

## 7. 상태/heartbeat 토픽 구독 (필요할 때)

`std_msgs/String` JSON이라 별도 압축 해제가 필요 없다. 임무 관리 노드에서
그냥 파싱해서 쓰면 된다:

```python
import json
from std_msgs.msg import String

def on_status(msg: String):
    payload = json.loads(msg.data)
    ok = payload["ok"]
```

대상 토픽: `/uav/heartbeat`, `/uav/camera/color/status`,
`/uav/camera/depth/status`, `/uav/network/status`, `/uav/system/status`.

필드 목록은 UAV 쪽 발행 노드가 소유한다. 실제 payload는 다음으로 확인한다.

```bash
ros2 topic echo /uav/heartbeat --once
```

## 8. 수신 확인 체크리스트

[README.md의 "수신 확인 체크리스트"](README.md#8-수신-확인-체크리스트)를 사용한다.
`ros2 topic hz`가 끊기거나 색상이 깨져 보일 때의 원인 분석은
[TROUBLESHOOTING.md](TROUBLESHOOTING.md)에 있다.

## 9. 이 문서의 범위

이 가이드는 UAV 토픽을 받아 raw 이미지로 만들어주는 지점까지를 다룬다. 그
raw 이미지를 구독하는 쪽은 별도 문서가 소유한다.

- Visual SLAM: [MAIN_PC_SLAM_SETUP.md](MAIN_PC_SLAM_SETUP.md)
- ArUco 마커: [ARUCO_MARKER_MAPPING.md](ARUCO_MARKER_MAPPING.md)
- 전체 시스템 설계: [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md)
