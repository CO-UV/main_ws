# ArUco 마커를 맵에 기록하는 방식

## 1. 목적

SLAM을 돌리는 동안 컬러 영상에서 ArUco 마커를 탐지해, 완성된 맵 위에 마커
위치를 표시하는 것이 목표다. 마커는 두 개를 쓴다.

| 역할 | 의미 |
|---|---|
| `ugv` | UGV 위에 달린 마커 |
| `survivor` | 조난자가 달고 있는 마커 |

역할은 `marker_roles` 인자로 지정한다. 기본값은 `1:ugv,2:survivor`이므로
**실제 인쇄한 마커 ID로 반드시 바꿔야 한다.**

```bash
ros2 launch uav_slam slam_bringup.launch.py marker_roles:="3:ugv,7:survivor"
```

## 2. 어느 좌표계에 저장하는가 (가장 중요한 부분)

마커는 **`odom` 프레임**에 저장한다. `map` 프레임이 아니다.

RTAB-Map의 점군 내보내기는 `rtabmap-export --opt 3`, 즉 DB의 **원시 odometry
pose**를 사용한다. 반면 런타임의 `map` 프레임은 그래프 최적화를 거친 좌표다.
두 공간은 서로 다르므로, `map` 프레임에 저장한 마커를 수평 정합된 점군 위에
얹으면 어긋난다.

odometry가 reset되면 odom이 identity로 돌아가고 RTAB-Map은 map_id를 올린다.
따라서 **map_id별 odom 공간 = 그 submap의 `Node.pose` 공간**이 정확히 일치하고,
마커는 점군과 완전히 같은 변환을 받을 수 있다.

`map` 프레임 pose도 함께 기록하지만 이는 실시간 표시용 참고값이고, 후처리에는
쓰지 않는다. 레코드의 `map_frame.note`에도 같은 경고가 들어 있다.

### odom pose는 TF가 아니라 odometry 토픽에서 읽는다

RTAB-Map은 `Node.pose`를 **odometry 토픽**(`/vo/odom`)에서 받아 적는다. TF에서
읽지 않는다. 같은 pose를 TF에서 따로 읽으면 같은 값에 도달하는 **두 번째 경로**가
생기고, 두 경로는 어긋날 수 있다.

실제로 어긋났다. `base_link`에 대한 transform을 발행하는 다른 노드가 하나라도
있으면 (예: 예전 UGV 실행에서 남은 `map -> base_link` 브로드캐스터) tf2는 그
프레임의 부모를 조용히 갈아끼운다. 조회는 **예외 없이 성공**하고, 다만 결과에서
odometry 성분이 사라진다. 그러면 마커는 카메라 아래가 아니라 **odom 원점 아래**에
찍힌다. 2026-08-26 비행 두 건이 이 증상으로 마커를 1.7~2.2 m 밀린 곳에 기록했다
(`maps/cshcool_aurco_test01`, `test02`).

그래서 anchor는 두 조각으로 나눠 만든다:

| 조각 | 출처 | 이유 |
|---|---|---|
| `odom -> base_link` | odometry 토픽 | 지도가 실제로 만들어진 pose 그 자체 |
| `base_link -> 컬러 optical` | TF (`/tf_static`) | robot_state_publisher가 한 번만 발행하는 고정 장착값 |

두 값이 어긋나면 `tf_cross_check_m`(기본 0.05 m) 초과 시 오류 로그로 알린다.
마커는 토픽 값을 쓰므로 그대로 맞지만, **TF를 읽는 다른 모든 것(RViz 포함)은
틀린 상태**라는 뜻이므로 원인을 찾아야 한다.

### odometry가 끊길 때 — 딸꾹질과 재시작은 다르다

visual odometry는 `publish_null_when_lost=true`로 돌기 때문에, tracking을 잃으면
메시지가 안 오는 게 아니라 **pose가 전부 0인 메시지**가 온다. 이 둘은 같은 토픽으로
오지만 뜻이 정반대다.

| 상황 | 신호 | 처리 |
|---|---|---|
| **딸꾹질** (프레임 1~2개 실패 후 같은 공간에서 복구) | pose가 전부 0 | 그 표본만 버린다. 진행 중이던 run은 **유지**한다 |
| **재시작** (좌표계가 새로 시작됨) | covariance ≥ 9999 | 이력과 run을 모두 버린다 |

covariance 9999는 RTAB-Map이 `Increment map id!`를 찍을 때 쓰는 바로 그 신호다.
같은 기준을 쓰므로 마커 로그와 지도가 "한 odometry 공간이 어디서 끝나는지"에 대해
같은 판단을 한다.

이 구분이 없으면 실전에서 마커가 확정되지 않는다. 실측 로그(`cshcool_aurco_test05`,
23초) 기준으로 딸꾹질은 3회, 진짜 재시작은 1회였다. 딸꾹질마다 run을 버리면 3초를
채울 기회가 사라진다.

## 3. 확정 기준

기본값은 **인식 즉시 기록**이다(`hold_seconds=0`, `min_samples=1`).

원래는 3초 연속 검출을 요구했다. 그런데 실측에서 이 카메라는 마커를 1초도
연속으로 잡지 못한다 — 2026-08-26 비행 로그 기준 hold가 최대 0.8초까지밖에
가지 않았고, 하루 종일 확정된 마커가 하나도 없었다. 기준을 못 맞추는 게 아니라
기준이 비행 방식과 안 맞았다.

**대가**: 오독 한 번이 그대로 기록된다. 실제로 미션 마커가 아닌 `id 17`이
읽힌 적이 있다. GUI의 **'지정 ID만'을 켜서** `allowed_ids`를 실제 마커로
제한해두는 것을 권장한다.

연속 검출을 다시 요구하려면 `hold_seconds`와 `min_samples`를 올리면 된다.
그 경우 `hold_seconds` 동안 **연속으로** 보여야 인정한다.

- 시간 기준은 이미지 `header.stamp`(UAV 촬영 시각)다. 메인 PC 벽시계가 아니므로
  "3초 분량의 영상에서 보였다"를 보장한다.
- `max_gap_seconds`(기본 0.5초)보다 긴 공백이 생기면 연속이 끊긴 것으로 보고
  시계를 처음부터 다시 잰다. Wi-Fi 프레임 드롭 정도는 견딘다.
- `min_samples`(기본 15)보다 프레임이 적으면 거절한다. 산발적인 오탐 두 개가
  창 양끝에 걸려 확정되는 것을 막는다.
- Wi-Fi/DDS가 오래된 프레임을 나중에 배달해도 그 프레임은 무시한다. 재생된
  프레임으로 연속 시간을 공짜로 채울 수 없다.

확정된 pose는 창 안의 모든 표본에서 계산한다. 위치는 **중앙값**을 쓰므로 흐릿하거나
가려진 프레임에서 나온 잘못된 PnP 해 하나가 결과를 끌고 가지 못한다. 자세는
쿼터니언 평균(Markley)을 쓰며 `solvePnP`가 q와 -q를 오가도 안전하다. 표본의
퍼짐(`position_spread_m`, `orientation_spread_deg`)도 함께 기록한다.

한 번 확정된 뒤에는 마커가 시야에서 사라졌다 다시 나타나야 재확정된다.
UGV 마커는 움직이므로 재확정이 정상이며, 전체 이력이 파일에 남는다.

## 4. 실행

ArUco 검출은 `slam_bringup.launch.py`에 포함되어 기본으로 함께 뜬다.
컬러 영상과 TF만 구독하고 **TF를 발행하지 않으므로** odometry나 매핑에 영향을
줄 수 없다.

```bash
ros2 launch uav_slam slam_bringup.launch.py
ros2 launch uav_slam slam_bringup.launch.py aruco:=false      # 끄기
```

| 인자 | 기본값 | 의미 |
|---|---:|---|
| `aruco` | `true` | 검출 노드 함께 실행 |
| `marker_roles` | `1:ugv,2:survivor` | ID:역할 쌍 |
| `marker_length` | `0.181` | 마커 **바깥 검은 테두리** 한 변 길이(m) |
| `allowed_ids` | `-1` | ID 화이트리스트, -1은 전부 |
| `marker_hold_seconds` | `0.0` | 확정에 필요한 연속 검출 시간. 0이면 즉시 기록 |
| `marker_log_path` | (자동) | 비우면 `database_path` 옆에 `aruco_markers.jsonl` |

`aruco_detector.launch.py`를 직접 띄울 때 쓸 수 있는 anchor 관련 인자:

| 인자 | 기본값 | 의미 |
|---|---:|---|
| `odom_topic` | `/vo/odom` | 마커를 얹을 odometry. RTAB-Map이 쓰는 것과 같아야 한다 |
| `odom_source` | `topic` | `tf`로 바꾸면 예전의 TF 조회 방식. 위 경고 참고 |
| `max_odom_gap_seconds` | `0.3` | 이보다 넓은 odometry 공백은 보간하지 않고 sighting을 버린다. odometry가 ~11 Hz이므로 프레임 2개 누락(~0.27 s)까지는 넘겨야 한다 |
| `tf_cross_check_m` | `0.05` | TF와 토픽이 이만큼 어긋나면 오류 로그. 0이면 끔 |
| `cross_check_settle_seconds` | `1.0` | 재시작 직후 이 시간 동안은 TF/토픽 불일치를 보고하지 않는다 (양쪽이 따라잡는 중) |
| `max_position_spread_m` | `0.20` | 표본이 이보다 흩어진 확정은 기록하지 않는다. 0이면 끔 |

`max_position_spread_m`은 "오래 보였다"와 "잘 쟀다"를 구분한다. 3초를 채워도
43개 표본이 30 cm씩 흩어져 있으면 그건 위치를 특정한 게 아니므로, 중앙값을
확정값처럼 파일에 남기지 않고 거부한다.

`marker_length`는 인쇄한 마커의 바깥 검은 테두리를 실측해서 넣어야 한다. 값이
틀리면 PnP 거리가 정확히 그 비율만큼 틀어진다.

### GUI에서 설정하기

GUI 창의 **ArUco 마커** 칸에서 직접 지정한다. CLI 인자를 외울 필요가 없다.

| 항목 | 의미 |
|---|---|
| 검출 실행 | 끄면 SLAM만 돌린다 (`aruco:=false`) |
| UGV ID / 조난자 ID | 인쇄한 마커의 실제 ID. **기본값 1·2는 임시값이다** |
| 지정 ID만 | 체크하면 두 ID 외의 마커를 무시한다 |
| 마커 한 변 | 바깥 검은 테두리 실측 길이 |
| 확정 시간 | 연속 검출 요구 시간 |

두 ID를 같은 값으로 두면 경고가 뜨고 **SLAM 시작 버튼이 잠긴다.** 하나의 ID에
두 역할을 붙이면 나중에 조난자와 UGV를 구분할 방법이 없기 때문이다.

설정은 실행 중에는 잠기며, 세션 메타데이터 JSON의 `launch_arguments`에 그대로
기록되므로 지난 실험이 어떤 마커 설정으로 돌았는지 나중에 확인할 수 있다.

마커는 `maps/<맵이름>/aruco_markers.jsonl`에 자동으로 쌓이고, 확정 시점마다
이벤트 목록에 "ArUco 마커 확정"이 뜬다.

### 토픽

| 역할 | 토픽 | 타입 |
|---|---|---|
| 주석 달린 디버그 영상 | `/main/aruco/debug_image` | `sensor_msgs/Image` |
| 프레임별 원시 pose | `/main/aruco/poses` | `geometry_msgs/PoseArray` |
| 확정된 마커 | `/main/aruco/markers` | `visualization_msgs/MarkerArray` |

```bash
ros2 run rqt_image_view rqt_image_view /main/aruco/debug_image
```

디버그 영상에는 마커별로 PnP 거리, depth 거리, 그리고 확정 진행도
(`hold 1.8/3.0s (27 frames)`)가 표시된다. 확정된 마커는 테두리 색이 바뀌고
`CONFIRMED`가 붙는다.

## 5. 후처리: 맵과 같은 변환을 받는다

`horizontal_alignment.py`는 map_id별로 바닥면을 따로 수평화하므로 submap마다
회전과 평행이동이 다르다. 마커는 **자기가 관측된 submap의 변환**을 받아야 한다.

```text
마커 (odom 프레임, stamp)
  -> stamp에 가장 가까운 Node로 map_id 판정
  -> 정합 metadata에서 그 map_id의 rotation / translation_m 조회
  -> aligned_xyz = rotation @ reference_xyz + translation_m
```

마지막 줄은 점군의 점들을 옮긴 공식과 **완전히 동일하다**. 구현은
`slam_experiment_gui/marker_map.py`에 있고, 결과는 정합된 점군 옆
`horizontal_aligned_auto/aligned_markers.json`에 저장된다.

### 배치할 수 없는 마커는 추측하지 않는다

odometry reset으로 생긴 단일 노드 map_id는 안정적인 바닥 평면을 만들 수 없어
`select_submaps`가 정합 대상에서 제외한다. 그런 구간에서 확정된 마커는 적용할
변환이 없다.

이 경우 마커를 아무 데나 찍지 않고 `unaligned` 목록에 이유와 함께 남긴다.
**엉뚱한 곳에 찍힌 마커가 없는 마커보다 위험하기 때문이다.** 실행 로그에도
다음과 같이 출력된다.

```text
Aligned 0 marker(s) onto the levelled map; 1 could not be placed
  marker 7 [survivor] unplaced: map_id 4 was excluded from horizontal alignment (1 nodes)
```

이런 출력이 나오면 해당 구간에서 SLAM이 끊긴 것이므로, 마커 근처에서 더 천천히
비행해 그 map_id가 충분한 노드를 갖도록 하는 편이 낫다.

## 6. RViz 표시

네 화면 모두 Displays 패널에 마커 항목이 있다.

| 화면 | 토픽 | 표시되는 것 |
|---|---|---|
| SLAM 실행 중 RViz | `/main/aruco/markers` | 방금 확정된 마커 (map frame 스냅샷) |
| 전체 맵 RViz | 뷰어 전용 토픽 | 맵과 함께 배치된 마커 |
| 2.5D 맵 RViz | 뷰어 전용 토픽 | 맵과 함께 배치된 마커 |
| UGV Nav2 경로 | 뷰어 전용 토픽 | 맵과 함께 배치된 마커 |

역할별 색상으로 표시된다.

- 파랑: `ugv`
- 빨강: `survivor`
- 노랑: 역할이 지정되지 않은 ID

Nav2 경로 화면에서는 마커가 직접 보이므로, 예전처럼 RGB 점군에서 마커 위치를
눈으로 찾을 필요 없이 마커 옆 흰색 셀을 목표로 지정하면 된다.

### 자동 수평 정합을 껐을 때

전체 맵 RViz에서 자동 수평 정합을 끄면 서브맵별 변환이 없으므로 마커는 그
내보내기가 쓴 pose 공간에 그대로 놓인다.

| Pose 방식 | 쓰이는 좌표 | 정확도 |
|---|---|---|
| 원시 Odometry pose (`--opt 3`) | `reference_pose` | 정확. 점군과 같은 공간이다 |
| 그래프 최적화 (`--opt 0/1/2`) | `map_frame` 스냅샷 | 근사. 확정 시점 이후의 loop closure는 반영되지 않는다 |

최적화 pose로 내보내는데 `map_frame`이 없는 마커(확정 당시 RTAB-Map이 아직
`map -> odom`을 발행하지 않은 경우)는 배치하지 않고 이유를 남긴다. 이때는 원시
Odometry pose로 내보내면 된다.

정합을 켠 경우가 맵과 마커가 모두 수평화되어 가장 정확하므로, 특별한 이유가
없으면 켜 둔 상태로 본다.

## 7. 저장 형식

`aruco_markers.jsonl`은 한 줄에 확정 하나씩 append되고 매번 fsync한다. 실행이
중간에 죽어도 그 시점까지 확정된 마커는 모두 읽을 수 있다.

주요 필드는 다음과 같다.

| 필드 | 의미 |
|---|---|
| `marker_id`, `role` | 마커 ID와 역할 |
| `reference_frame`, `reference_pose` | **표준 좌표**. odom 프레임 |
| `map_frame` | 그래프 최적화 pose. 참고용, 후처리 금지 |
| `first_stamp`, `last_stamp`, `held_seconds`, `sample_count` | 확정 근거 |
| `position_spread_m`, `orientation_spread_deg` | 표본 퍼짐. 클수록 신뢰도 낮음 |
| `pnp_range_m`, `depth_range_m` | 서로 독립인 두 거리 추정. 크게 다르면 `marker_length`나 depth 정합을 의심 |
| `detector` | 어떤 백엔드가 만든 검출인지 |

## 8. 딥러닝 검출기로 교체할 때

검출은 `uav_aruco/detection.py`의 `MarkerDetector` 인터페이스 뒤에 있다.

```python
class MarkerDetector:
    name = "abstract"

    def detect(self, gray) -> Tuple[List[MarkerObservation], int]:
        """(관측 목록, 거절된 후보 수)를 반환한다."""
```

가림/잘림에 강한 학습 기반 검출기를 붙이려면 이 인터페이스를 구현해
`ArucoDetectorNode`가 생성하는 백엔드만 바꾸면 된다. 추적, TF 변환, 확정,
영속화, 후처리 정합은 전부 그대로 재사용된다.

`name`은 확정 레코드의 `detector` 필드에 그대로 기록되므로, 저장된 마커가 어떤
검출기에서 나왔는지 나중에 추적할 수 있다.

잘린 마커까지 검출하게 되면 네 코너가 모두 보인다는 `SOLVEPNP_IPPE_SQUARE`의
전제가 깨지므로, pose 추정도 함께 바꿔야 한다는 점만 유의한다.

## 9. 진단

### 무엇이 보이고 있는지는 로그가 말해준다

검출 노드는 `status_period_seconds`(기본 5초)마다 지금 보고 있는 것을 남긴다.
확정이 안 될 때 "마커가 안 보인 것"인지 "보이는데 3초를 못 채운 것"인지를
로그만으로 구분할 수 있어야 하기 때문이다.

```
aruco 5s: 74 frames; marker in 74 (id 1 x74); holding: 1 2.1/3.0s (31 samples)
aruco 5s: 74 frames; no marker in any frame
aruco 5s: 74 frames; marker in 74 (id 1 x74); holding: nothing; dropping sightings: ...
```

`holding: nothing`인데 마커는 매 프레임 보인다면 sighting이 tracker까지
가지 못하는 것이다. 같은 줄 뒤쪽에 이유가 붙는다.

### 합성 데이터로 전체 경로 확인

드론 없이 검출→PnP→좌표변환→확정 전체를 돌려볼 수 있다:

```bash
ros2 launch uav_slam robot_state_publisher.launch.py
ros2 run uav_aruco aruco_detector_node --ros-args \
    -p use_depth:=false -p marker_log_path:=/tmp/m.jsonl
python3 src/uav_aruco/tools/synthetic_marker_feed.py
```

기록되는 좌표는 `(+0.021, +0.033, -0.101 - RANGE_M)`이어야 한다. 이 값이
`(+0.021, +0.033, -0.101)`이면 마커 관측이 변환 사슬에서 빠진 것이다
(= 카메라 위치를 마커로 기록하고 있다).


| 증상 | 우선 확인할 항목 |
|---|---|
| 마커는 그려지는데 거리가 안 나옴 | CameraInfo 수신 여부. HUD에 `waiting camera_info` 표시 |
| PnP 거리와 depth 거리가 크게 다름 | `marker_length` 실측값, depth registration |
| 확정이 안 됨 | HUD의 `hold x/3.0s`. 공백이 `max_gap_seconds`를 넘는지 |
| `No odom pose from the ...` 경고 | visual odometry가 살아 있는지. VO가 죽으면 마커를 배치할 수 없다 |
| HUD `[odom lost -> cannot place]` | VO가 이 프레임을 못 풀었다. 그 구간의 sighting만 버려진다 |
| HUD `[odom restarts xN]` | odometry 공간이 N번 새로 시작됐다. 그 전 측정은 넘어오지 않는다 |
| HUD `[waiting odom -> cannot place]` | `odom_topic`이 실제 발행 토픽과 다른지 확인 |
| HUD `[too scattered xN]` | 확정은 됐지만 산포가 커서 거부됨. `max_position_spread_m` 참고 |
| `TF is N s behind the odometry topic` | TF 스트림이 뒤처짐. 마커는 토픽을 쓰므로 정상이나 RViz 표시는 틀림 |
| `TF holds a different value at the same instant` | `base_link` transform을 발행하는 다른 노드. `ros2 node list` 확인 |
| `Cannot place marker N: no base_link -> ... transform` | robot_state_publisher, 그리고 영상 frame_id가 URDF에 있는지 |
| `TF disagrees with the odometry topic` 오류 | `base_link` transform을 발행하는 다른 노드. `ros2 node list`로 UGV 잔여 노드 확인 |
| 마커가 RViz에서 odom 원점 근처 바닥에 찍힘 | 위와 같은 원인. 2절 참고 |
| `samples scatter ... not recorded` 경고 | `marker_length` 실측값, odometry 품질. 값 자체가 못 믿을 수준이라는 뜻 |
| HUD에 `tf pending`이 계속 쌓임 | VO 처리 지연. 큐가 밀리는 중 |
| 확정은 되는데 `map_frame`이 null | RTAB-Map이 아직 `map -> odom`을 발행하지 않음 |
| `unplaced: map_id ... excluded` | 해당 구간 노드 수 부족. 5절 참고 |
