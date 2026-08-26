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

### 무엇이 실제로 주행을 막는가

NavFn은 비용이 **INSCRIBED(253) 이상인 셀을 통과 불가**로 취급한다. 이 값을
만드는 건 `inflation_radius`가 아니라 **`robot_radius`(0.22 m)**다.
`inflation_radius`(0.25 m)는 그 바깥의 **소프트 비용 기울기**만 정하며 경로
가능 여부를 바꾸지 않는다.

즉 RViz에서 보이는 하늘색(INSCRIBED) 영역이 실제 금지 구역이고, 그 폭은
`robot_radius`가 결정한다. 패딩이 과하게 느껴지면 `inflation_radius`가 아니라
`robot_radius`를 실제 차량 반경으로 맞춰야 한다.

### 맵 경계 벽

관측되지 않은 영역 너머로는 주행하면 안 되므로 맵이 끝나는 경계를 장애물로
표시한다. 벽은 **바닥이 아니라 미지영역 쪽에** 그린다.

바닥 위에 벽을 그리면 그 바닥을 두 번 잃는다 — 벽 자체로 한 번, 벽이 안쪽으로
뿜는 inflation으로 또 한 번. 미지영역 쪽에 두면 잃는 것은 `robot_radius`
halo뿐이고, 그건 차량이 미지 지면 위로 몸체를 내밀지 않기 위해 **물리적으로
필요한 최소값**이다.

2.0 × 3.4 m 실측 맵(`robot_radius` 0.22 m) 기준:

| 경계 벽 위치 | 주행 가능 셀 | 소모한 바닥 |
|---|---:|---:|
| 벽 없음 (몸체가 미지영역으로 돌출 가능) | 1144 | 0 |
| **미지영역 쪽 (기본)** | **477** | **0** |
| 바닥 위 0.10 m | 273 | 366 |

`--boundary-margin`은 `robot_radius` **너머**의 추가 이격을 바닥을 깎아 만드는
옵션이고 기본값은 0이다. 경계 부근 재구성을 못 믿을 때만 쓴다. 바닥의 20%를
넘게 소모하면 실행 로그에 경고가 나온다.

**격자 테두리와 연결된 미지 영역만** 맵의 끝으로 본다. 바닥 한가운데 가림으로
생긴 미지 구멍은 관측 공백이지 경계가 아니므로 벽으로 만들지 않는다. RGB-D
비행에서는 그런 구멍이 흔해서, 전부 막으면 주행 가능한 공간이 잘려나간다.

### 맵이 작으면 무엇을 해도 빡빡하다

위 맵은 2.0 × 3.4 m밖에 안 되고, 둘레 대비 면적이 작아 `robot_radius` halo만으로
바닥의 상당 부분이 사라진다. 기본 설정에서 주행 가능 면적은 1.19 m²(31%)다.
`robot_radius`를 0.15 m로 낮추면 2.13 m²(55%)가 된다. 근본적으로는 SLAM이 자주
끊겨 맵이 작게 조각난 것이 원인이다.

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
