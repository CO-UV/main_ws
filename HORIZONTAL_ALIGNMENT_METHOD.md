# RTAB-Map 서브맵 자동 수평화 방식

## 1. 목적

이 문서는 `rtabmap.db` 안에 여러 `map_id`가 있을 때 각 서브맵을 자동으로
분리하고, 서브맵별 대표 평면을 수평으로 회전한 뒤, 연속된 서브맵의 경계
pose를 같은 위치에 접합하는 방법을 설명한다.

현재 구현의 주 목적은 다음과 같다.

- odometry reset으로 나뉜 `map_id`를 자동으로 탐색한다.
- 각 서브맵에 누적된 roll/pitch 기울기를 독립적으로 보정한다.
- 이전 서브맵의 마지막 pose와 다음 서브맵의 첫 pose가 벌어지지 않게 한다.
- 병합한 PLY를 세션 전용 ROS 토픽으로 발행해 RViz에서 확인한다.
- DB와 내보내기 설정이 같으면 이전 결과를 캐시에서 재사용한다.

구현 코드는
`src/slam_experiment_gui/slam_experiment_gui/horizontal_alignment.py`에 있다.

## 2. 전체 처리 흐름

```mermaid
flowchart TD
    A[rtabmap.db] --> B[Node 테이블에서 map_id와 경계 pose 탐색]
    B --> C[단일 노드 reset map 제외]
    C --> D[map_id별 임시 DB 생성]
    D --> E[rtabmap-export --opt 3으로 점군 생성]
    E --> F[6회 강건 평면 추정]
    F --> G[평면 법선을 +Z로 보내는 회전 계산]
    G --> H[점 위치와 normal 회전]
    H --> I[이전 마지막 pose와 현재 첫 pose 접합]
    I --> J[서브맵 PLY와 병합 PLY 저장]
    J --> K[전용 PointCloud2 토픽으로 RViz 표시]
```

## 3. 서브맵 탐색과 선택

RTAB-Map DB의 `Node` 테이블에서 다음 정보를 읽는다.

- `map_id`
- 해당 map의 노드 수
- pose가 존재하는 첫 노드 ID와 위치
- pose가 존재하는 마지막 노드 ID와 위치

pose BLOB은 3×4 변환행렬을 나타내는 12개의 `float32` 값이다. 위치는 행렬의
평행이동 성분인 인덱스 3, 7, 11에서 얻는다.

기본적으로 노드가 2개 이상인 map만 수평화 대상으로 선택한다. reset 직후
기록된 단일 노드 map은 점군과 평면을 안정적으로 만들 수 없으므로 제외한다.
DB 전체에 단일 노드 map 하나만 있는 경우에는 완전히 실패하는 대신 그 map을
시도한다.

## 4. map_id별 점군 분리

원본 DB는 수정하지 않는다. SQLite의 backup 기능으로 임시 DB를 만든 다음,
대상 `map_id`에 포함되지 않은 자료를 임시 DB에서 제거한다.

정리되는 테이블은 다음과 같다.

- `Node`
- `Data`
- `Feature`
- `GlobalDescriptor`
- `Statistics`
- `Link`

`Admin` 테이블의 `opt_*` 캐시는 비운다. 그렇지 않으면 원본 DB에 저장되어 있던
전체 map의 최적화 점군이나 pose가 분리된 DB에 다시 섞일 수 있다. 분리 후에는
`PRAGMA quick_check`로 임시 DB의 일관성을 검사한다.

각 임시 DB는 다음과 같은 조건으로 내보낸다.

```text
rtabmap-export --cloud --opt 3 \
  --decimation 4 --voxel 0.03 --max_range 5.0
```

자동 수평화에서는 `--opt 3`, 즉 DB에 기록된 원시 odometry pose를 사용한다.
그래프 최적화 좌표로 점군을 내보내면서 원시 pose를 접합 기준으로 사용하면 서로
다른 좌표계가 섞이기 때문이다.

## 5. 강건 평면 추정

각 서브맵 점군에 다음 평면을 맞춘다.

```math
z = ax + by + c
```

단순 최소제곱 한 번만 사용하면 벽, 장애물, 분리된 조각의 영향을 크게 받는다.
현재 구현은 다음 절차를 6회 반복한다.

1. 현재 inlier 점으로 `a`, `b`, `c`를 최소제곱 추정한다.
2. 모든 점의 잔차를 계산한다.

   ```math
   r_i = z_i - (ax_i + by_i + c)
   ```

3. 잔차 중앙값과 MAD 기반 표준편차를 계산한다.

   ```math
   \sigma_{MAD} = 1.4826\,\mathrm{median}(|r_i-\mathrm{median}(r)|)
   ```

4. 다음 조건을 만족하는 점만 다음 반복의 inlier로 사용한다.

   ```math
   |r_i-\mathrm{median}(r)| \leq \max(0.08,\ 2.5\sigma_{MAD})
   ```

최소 임계값 0.08 m는 평면이 완전히 평탄하지 않거나 depth noise가 있는 경우
inlier가 지나치게 줄어드는 것을 막는다.

## 6. 수평 회전행렬 계산

추정된 평면의 +Z 방향 법선은 다음과 같다.

```math
\mathbf{n} = \frac{(-a,-b,1)}{\|(-a,-b,1)\|}
```

이 법선을 정합 좌표계의 Z축으로 사용한다.

```math
\mathbf{z}_{aligned} = \mathbf{n}
```

원래 X축 `(1,0,0)`을 평면 위로 투영해 정합 X축을 만든다.

```math
\mathbf{x}_{aligned} =
\frac{\mathbf{x}_{raw}-(\mathbf{x}_{raw}\cdot\mathbf{n})\mathbf{n}}
{\|\mathbf{x}_{raw}-(\mathbf{x}_{raw}\cdot\mathbf{n})\mathbf{n}\|}
```

Y축은 오른손 좌표계를 유지하도록 외적으로 계산한다.

```math
\mathbf{y}_{aligned} = \mathbf{z}_{aligned}\times\mathbf{x}_{aligned}
```

세 축을 행으로 쌓아 회전행렬을 구성한다.

```math
R =
\begin{bmatrix}
\mathbf{x}_{aligned}^{T} \\
\mathbf{y}_{aligned}^{T} \\
\mathbf{z}_{aligned}^{T}
\end{bmatrix}
```

첫 번째 서브맵의 점 변환은 다음과 같다.

```math
\mathbf{p}'_0 = R_0\mathbf{p}_0
```

PLY의 `nx`, `ny`, `nz` normal에도 같은 회전을 적용하고 다시 단위벡터로
정규화한다. 색상과 curvature는 그대로 유지한다.

## 7. 서브맵 경계 자동 접합

각 map을 독립적으로 회전하면 서로 다른 회전 중심 때문에 map 경계가 벌어진다.
이를 막기 위해 연속된 map의 마지막/첫 odometry 위치를 접합 기준으로 사용한다.

이전 map의 마지막 원시 위치를 `p_last`, 현재 map의 첫 원시 위치를
`p_first`라고 하면, 이전 map 마지막 위치의 정합 좌표는 다음과 같다.

```math
\mathbf{q}_{last} = R_{prev}\mathbf{p}_{last}+\mathbf{t}_{prev}
```

현재 map의 이동량은 다음과 같이 정한다.

```math
\mathbf{t}_{current} =
\mathbf{q}_{last}-R_{current}\mathbf{p}_{first}
```

따라서 현재 map의 모든 점은 다음 식으로 변환된다.

```math
\mathbf{p}'_{current} =
R_{current}\mathbf{p}_{current}+\mathbf{t}_{current}
```

이 식을 적용하면 이전 map 마지막 pose와 현재 map 첫 pose가 변환 후 정확히
같은 위치에 놓인다. map이 3개 이상이면 같은 절차를 순서대로 반복한다.

현재 방식은 **경계 pose의 연속성**을 우선한다. 각 서브맵에서 추정한 평균
바닥 높이를 동일한 Z값으로 강제하면 경계 pose가 벌어질 수 있으므로, 평균 바닥
높이 자체를 맞추는 추가 수직 이동은 하지 않는다.

## 8. 결과 저장과 캐시

자동 결과는 DB와 같은 디렉터리 아래 `horizontal_aligned_auto/`에 저장된다.
기본 설정의 파일명은 다음과 같다.

```text
horizontal_opt3_d4_v0p030_r5p000_map0.ply
horizontal_opt3_d4_v0p030_r5p000_map1.ply
horizontal_opt3_d4_v0p030_r5p000_merged.ply
horizontal_opt3_d4_v0p030_r5p000.json
```

JSON에는 다음 정보가 기록된다.

- 선택되거나 제외된 map ID
- map별 노드 수와 점 개수
- 추정 평면 계수, 법선, 기울기, inlier 비율
- 회전행렬과 이동벡터
- 접합에 사용한 노드와 위치
- 병합 점 개수와 출력 경로

캐시 키는 다음 값으로 구성된다.

- 알고리즘 버전
- DB 파일 크기와 수정 시각
- depth decimation
- voxel 크기
- 최대 depth 범위

캐시 키가 같고 병합 PLY와 JSON이 존재하면 분리와 점군 생성을 반복하지 않는다.
GUI에서 `기존 cloud 캐시를 무시하고 다시 생성`을 선택하면 캐시를 무시한다.

## 9. RViz 표시와 세션 격리

병합 PLY는 `sensor_msgs/PointCloud2`로 변환되어 `map` 프레임에 발행된다.
각 RViz 프로세스에는 DB 경로 해시와 process ID가 들어간 전용 토픽을 할당한다.

```text
/rtabmap_db/session_<map-name>_<db-hash>_<pid>/cloud_all
```

RViz 설정의 기본 토픽 `/rtabmap_db/cloud_all`은 실행 시 이 전용 토픽으로
remap된다. 따라서 이전 test20/test21 퍼블리셔와 새 test23 점군이 같은 토픽에서
번갈아 표시되는 현상을 막는다. RViz 창을 닫으면 해당 점군 퍼블리셔도 종료된다.

## 10. test23 적용 예시

test23에서 자동 선택된 서브맵은 다음과 같다.

| DB map ID | 노드 | 점 개수 | 추정 기울기 | 처리 |
|---:|---:|---:|---:|---|
| 0 | 38 | 55,419 | 12.51° | 수평화 |
| 1 | 37 | 15,957 | 55.60° | 수평화 후 map 0에 접합 |
| 2 | 1 | - | 추정 불가 | 자동 제외 |

병합 결과는 71,376점이다. 수동으로 만든 test23 정합 결과와 자동 결과의 최대
좌표 차이는 약 `5.96e-8 m`였다.

실제 적용값은 다음 파일에 저장되어 있다.

```text
maps/test23/horizontal_aligned_auto/
  horizontal_opt3_d4_v0p030_r5p000.json
```

## 11. 사용 방법

GUI에서는 다음 순서로 실행한다.

1. `전체 맵 RViz`를 누른다.
2. `Map ID별 자동 수평 정합`을 체크한다. 기본값은 체크 상태다.
3. 필요하면 decimation, voxel, 최대 depth를 변경한다.
4. `생성 후 RViz 열기`를 누른다.

CLI에서는 다음과 같이 실행한다.

```bash
source /opt/ros/humble/setup.bash
source /home/duhun/main_ws/install/setup.bash

ros2 run slam_experiment_gui slam_map_viewer \
  /home/duhun/main_ws/maps/test23/rtabmap.db \
  --horizontal-align
```

강제로 다시 만들려면 `--regenerate`를 추가한다.

## 12. 한계와 해석 시 주의점

### 강체 정합만 수행한다

서브맵마다 하나의 회전행렬과 이동벡터만 적용한다. odometry 오류로 서브맵 내부가
활처럼 휘거나 중간부터 자세가 뒤집힌 경우, 전체 기울기는 줄어들어도 내부의
비선형 변형은 복구되지 않는다.

### 대표 평면이 실제 바닥과 다를 수 있다

현재 모델은 전체 점군을 `z=ax+by+c`로 설명한다. 벽이 대부분을 차지하거나
바닥이 여러 층으로 구성된 환경에서는 대표 평면이 실제 바닥과 달라질 수 있다.

### 경계 pose 접합은 loop closure가 아니다

마지막/첫 pose를 같은 위치로 옮기는 것은 시각적 연속성을 위한 변환이다. 두
서브맵 사이의 feature correspondence나 loop closure를 새로 계산하지 않는다.

### 심한 내부 오류는 원본 데이터 재처리가 필요하다

test23 map 1 후반처럼 프레임 사이 회전과 이동이 급격히 커진 경우에는 문제 시작
노드를 제외하고 점군을 다시 구성하거나, 원본 RGB-D와 올바른 TF/timestamp로
odometry 및 pose graph를 다시 계산해야 한다.

## 13. 검증

자동화 관련 테스트는 다음 내용을 검사한다.

- DB에서 map ID와 첫/마지막 pose 탐색
- 단일 노드 reset map 제외
- 임시 DB에서 비대상 Node/Data/Feature/Link 제거
- `Admin.opt_*` 캐시 제거와 SQLite `quick_check`
- 합성 평면의 수평 회전행렬
- PLY 쓰기/읽기 및 normal 회전
- CLI `--horizontal-align` 옵션

현재 `slam_experiment_gui` 테스트 25개가 모두 통과한다.
