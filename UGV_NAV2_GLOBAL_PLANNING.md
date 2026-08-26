# UGV용 2D 맵과 Nav2 글로벌 경로 계획

## 현재 구현 범위

GUI의 **UGV Nav2 경로** 버튼은 다음 파이프라인을 한 번에 실행한다.

```text
RTAB-Map DB
  -> map_id별 수평 정합 및 경계 접합
  -> 5 cm 2.5D elevation grid
  -> Nav2용 2D OccupancyGrid(PGM + YAML)
  -> map_server + global costmap + NavFn(A*) planner
  -> RViz에서 시작점/목표점 입력
  -> /planned_path 출력
```

현재는 **글로벌 경로 생성까지** 수행한다. 실제 UGV를 움직이려면 차량 위치를
계속 갱신하는 localization과 Nav2 controller 또는 기존 pure-pursuit follower를
별도로 연결해야 한다.

## GUI 사용법

1. SLAM 실험을 정상 종료해 `rtabmap.db`가 저장된 상태에서 **UGV Nav2 경로**를 누른다.
2. 생성이 끝나고 RViz가 열리면 상단의 **2D Pose Estimate**를 선택한다.
3. 흰색 주행 가능 영역에서 UGV 초기 위치를 누르고 드래그해 초기 방향을 지정한다.
4. **2D Goal Pose**를 선택해 ArUco 마커에 접근할 위치와 방향을 지정한다.
5. Nav2가 계산한 청록색 경로가 `/planned_path`로 표시된다.

RViz 표시는 다음 의미다.

- 흰색: 관측되어 주행 가능한 셀
- 검정: 높이 단차로 판정된 장애물 셀
- 회색: 관측되지 않은 미지 셀
- RGB 점군: 지형을 사람이 식별하기 위한 원본 색상 기준면
- 파랑/빨강 사각형과 라벨: SLAM 중 확정된 ArUco 마커(`ugv` / `survivor`).
  맵과 동일한 수평 정합 변환을 받은 위치다 — [ARUCO_MARKER_MAPPING.md](ARUCO_MARKER_MAPPING.md) 참고
- 반투명 costmap 색상: 검정 장애물에서 0.25 m까지 적용되는 inflation 비용

RViz Displays 패널의 **Obstacle Padding (0.25 m)** 항목으로 패딩 표시만 따로
켜고 끌 수 있다. 이 레이어는 원본 PGM을 변경한 결과가 아니라 Nav2 global
costmap이 차량 반경과 inflation 설정을 적용해 실시간 발행한 지도다.

마커 자체가 검정 장애물 셀이라면 마커 중심이 아니라 UGV가 정지해야 할 인접한
흰색 셀을 목표로 지정해야 한다.

## 2D 점유 지도 생성 기준

기본 grid 해상도는 0.05 m이다. 2.5D 셀에 유효한 포인트가 없으면 unknown,
연속적인 표면이면 free로 둔다. 다음 조건은 occupied로 분류한다.

- 인접 셀 높이 차가 0.30 m 초과
- 한 셀의 높이 p90-p10 범위가 0.50 m 초과
- 8방향 연결 장애물 성분이 2셀 미만이면 단발성 노이즈로 제거

현재 맵에는 RTAB-Map 누적 높이 휨이 있으므로 완만한 전역 높이 변화는 장애물로
분류하지 않는다. 차량 반경 0.22 m와 inflation 반경 0.25 m는 정적 맵을 만드는
단계가 아니라 Nav2 global costmap에서 적용한다.

## 맵 경계와 패딩

### 하늘색 영역이 실제 금지 구역이다

NavFn은 비용 **INSCRIBED(253) 이상인 셀을 통과 불가**로 취급한다. RViz costmap에서
하늘색으로 칠해지는 영역이 그것이고, 폭을 정하는 건 `inflation_radius`가 아니라
**`robot_radius`(0.22 m)**다. `inflation_radius`(0.25 m)는 그 바깥의 소프트 비용
기울기만 정하며 경로 가능 여부를 바꾸지 않는다.

따라서 하늘색을 줄이려면 두 가지 중 하나다.

1. `robot_radius`를 실제 차량 반경에 맞춘다 (차량이 원형이 아니면 footprint 사용)
2. **장애물 셀 수를 줄인다** — 모든 장애물이 각각 `robot_radius`만큼 하늘색을 뿜는다

### 맵 경계는 장애물이 아니라 미지 영역으로 처리한다

관측되지 않은 영역 너머로는 주행하면 안 되므로 경계 안쪽 `boundary_margin`
(기본 0.10 m)에서 planner를 멈춘다. 이 띠는 **장애물이 아니라 미지 영역으로
되돌린다.**

장애물로 표시하면 맵 둘레 전체가 각각 `robot_radius`만큼 하늘색을 뿜어, 요청한
0.10 m가 아니라 0.32 m를 잃는다. 미지 셀은 inflation을 만들지 않고
`allow_unknown: false`가 진입을 막으므로, **딱 요청한 만큼만** 잃는다.

2.0 × 3.4 m 실측 맵(`robot_radius` 0.22 m) 기준:

| 경계 처리 | 주행 가능 셀 | 하늘색 셀 |
|---|---:|---:|
| 장애물로 표시 (이전) | 477 | 1059 |
| **미지 영역 0.10 m (기본)** | **784** | **386** |
| 미지 영역 0.15 m | 643 | 379 |
| 미지 영역 0.22 m | 507 | 362 |
| 경계 처리 없음 | 1144 | 392 |

남은 하늘색은 거의 전부 **내부 장애물**에서 나온다. 더 줄이려면
`--min-obstacle-cells`를 올려 작은 노이즈 덩어리를 걸러야 하는데, 실제 장애물까지
지울 수 있으니 현장 확인 후 조정한다.

절충점은 차량 중심이 경계에서 `boundary_margin`만큼 안쪽에 멈춘다는 것이다.
차체 반경(0.22 m)보다 작으면 몸체 일부가 마지막 구간을 넘어간다. 그 지면은
"없는" 게 아니라 "관측되지 않은" 것이므로 판단의 문제이고, 몸체가 절대
미관측 지면을 밟지 않게 하려면 `--boundary-margin 0.22`로 올린다.

**격자 테두리와 연결된 미지 영역만** 맵의 끝으로 본다. 바닥 한가운데 가림으로
생긴 미지 구멍은 관측 공백이지 경계가 아니므로 막지 않는다.

출력은 각 맵 폴더 아래 다음 위치에 캐시된다.

```text
horizontal_aligned_auto/map_2p5d_r0p050_n2/
  nav2_map.pgm
  nav2_map.yaml
  nav2_map_metadata.json
  nav2_traversability.png
```

GUI에서 기존 맵 폴더를 불러온 뒤 **UGV Nav2 경로**를 누르면, 선택한 폴더의
`rtabmap.db` 부모 경로를 기준으로 위 파일을 생성하거나 캐시에서 읽는다. 실행
로그의 `Active Nav2 map source`와 `Active Nav2 YAML`에서 실제 선택 경로를 확인할
수 있다.

`/map`, `/planned_path`, Nav2 action은 UGV 시스템이 사용하는 전역 인터페이스라
GUI 소유 Nav2 세션은 한 번에 하나만 활성화한다. 다른 폴더에서 버튼을 다시 누르면
이전 GUI Nav2 세션을 정상 종료하고 새 폴더가 해당 인터페이스를 인계받는다. RViz
창을 닫아도 그 창의 map server, planner, path requester와 점군 publisher가 함께
종료되므로 이전 폴더의 지도가 다음 실행에 섞이지 않는다.

CLI에서 임계값을 바꿀 수도 있다.

```bash
ros2 run slam_experiment_gui slam_map_viewer MAP/rtabmap.db \
  --nav2-plan \
  --max-step-height 0.30 \
  --max-roughness 0.50 \
  --min-obstacle-cells 2 \
  --boundary-margin 0.10
```

장애물 inflation은 정적 맵이 아니라 Nav2 설정이므로
`src/ugv_bringup/config/global_planner.yaml`의 `inflation_radius`에서 바꾼다.

## ROS 인터페이스

| 역할 | 토픽/액션 | 타입 |
|---|---|---|
| 수동 초기 위치 입력 | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` |
| 수동 ArUco 목표 입력 | `/goal_pose` | `geometry_msgs/PoseStamped` |
| Nav2 계획 요청 | `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` |
| 생성된 글로벌 경로 | `/planned_path` | `nav_msgs/Path` |
| 정적 지도 | `/map` | `nav_msgs/OccupancyGrid` |

`global_path_requester`는 명시적으로 선택된 시작 pose를 Nav2 action의 `start`에
넣고 `use_start=true`로 호출한다. 따라서 현재 단계에서는 AMCL이 없어도 사람이
지정한 두 지점 사이의 글로벌 경로를 계산할 수 있다.

## 자동 ArUco 연동 시 필요한 작업

카메라 optical frame에서 맵 좌표로의 변환은 이미 되어 있다. `slam_bringup`이
함께 띄우는 ArUco 노드가 3초 연속 검출로 확정된 마커를 odom 프레임에 기록하고,
후처리가 맵과 같은 수평 정합 변환을 적용해
`horizontal_aligned_auto/aligned_markers.json`에 남긴다.

남은 일은 그 파일에서 `role`이 `survivor`인 마커의 `aligned_position_m`을 읽어
`PoseStamped` 목표로 넘기는 것이다. 실제 목표는 마커 중심이 아니라 UGV의 안전
정지 거리만큼 떨어진 접근 pose로 계산해야 하고, 마커 중심 셀이 검정 장애물이면
인접한 흰색 셀을 골라야 한다.

실차 localization이 준비되면 `broadcast_initial_tf`를 `false`로 바꾸고 AMCL 또는
차량 localization이 제공하는 `map -> odom -> base_link` TF를 사용한다. 이후
controller server를 추가하거나 기존 `ugv_bringup/pure_pursuit.py`가
`/planned_path`를 추종하도록 연결할 수 있다.
