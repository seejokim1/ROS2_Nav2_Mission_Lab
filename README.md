# ROS2_Nav2_Mission_Lab — 사무실 배달 로봇 미션 실습

TurtleBot3 + Nav2(ROS 2 Jazzy, Gazebo Harmonic)로 **"지도를 만들고 → 그 지도가 얼마나 정확한지 재고 → 여러 주문을 똑똑하게 배달하는"** 실습입니다.

기본 실습(`my_tb3_nav`: 10 m 방 + 고정 5거점 순찰)에서 한 단계 더 나아가 다음을 직접 다룹니다.

| 기본 실습 (my_tb3_nav) | 이 실습 (tb3_mission_lab) |
|---|---|
| SDF 월드를 손으로 작성 | **텍스트 그림(ASCII)으로 월드 설계** → SDF·정답지도 자동 생성 |
| SLAM 지도를 눈으로 확인 | **정답 지도와 비교해 정밀도·재현율·F1·커버리지로 정량 평가** |
| 거점 좌표를 코드에 하드코딩 | 거점·주문을 **YAML**로 관리 (코드 수정 없이 미션 변경) |
| 고정 순서 순찰 | 주문 순서 **전략 4가지** (fixed / nearest / priority / best = 외판원 문제) |
| 실패해도 다음으로 | **시뮬레이션 시간 기준 제한시간**, 코스트맵 초기화 후 재시도, **가상 배터리 → 충전 복귀** |
| 콘솔 출력만 | 결과를 **CSV로 저장**하고 그래프로 분석, 실행 중 **토픽으로 새 주문** 접수 |

> ### 👉 처음이라면 여기서 시작하세요: [**단계별 따라하기 (Step_by_step_proc.html)**]( https://github.com/seejokim1/ROS2_Nav2_Mission_Lab/Step_by_step_proc.html )
> 설치부터 SLAM·지도 채점·배달 미션·결과 분석까지 16단계를 복사 버튼과 "이렇게 보이면 성공" 예시로 안내합니다.
> (링크가 열리지 않으면 [미리보기로 열기](https://htmlpreview.github.io/?https://github.com/seejokim1/ROS2_Nav2_Mission_Lab/blob/main/Step_by_step_proc.html) · 내려받은 저장소에서는 `xdg-open Step_by_step_proc.html`)

![월드 미리보기](docs/images/office_preview.png)

---

## 0. 구성

```
ROS2_Nav2_Mission_Lab/
└── tb3_mission_lab/                 ← ROS 2 패키지 (ament_python)
    ├── layouts/office.txt           ← 월드 설계도 (1칸 = 0.5 m)
    ├── worlds/office_world.sdf      ← world_builder 가 생성
    ├── maps/office_gt.yaml/.pgm     ← 정답 지도 (world_builder 가 생성)
    ├── config/office_stations.yaml  ← 거점 좌표 (world_builder 가 생성)
    ├── config/mission.yaml          ← 주문·전략·배터리 설정
    ├── launch/slam.launch.py        ← Gazebo + SLAM + RViz
    ├── launch/nav.launch.py         ← Gazebo + AMCL/Nav2 + RViz
    ├── tb3_mission_lab/
    │   ├── world_builder.py         ← ASCII → SDF + 거점 + 정답지도 + 미리보기
    │   ├── sdf_to_map.py            ← 아무 SDF 월드 → 정답 점유격자 지도
    │   ├── map_compare.py           ← SLAM 지도 vs 정답 지도 정량 평가
    │   ├── plan_preview.py          ← (ROS 불필요) Dijkstra 로 전략별 경로 미리 계산
    │   ├── mission_core.py          ← 순서 결정·배터리 로직 (순수 파이썬)
    │   ├── delivery_node.py         ← Nav2 Simple Commander 배달 미션 노드
    │   └── plot_report.py           ← 결과 CSV 시각화 / 전략 비교
    └── test/test_mission_core.py    ← ROS 없이 돌아가는 단위 테스트
```

## 1. 준비 및 빌드

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim \
                 ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard \
                 python3-matplotlib python3-yaml fonts-nanum

mkdir -p ~/nav_lab_ws/src && cd ~/nav_lab_ws/src
git clone https://github.com/seejokim1/ROS2_Nav2_Mission_Lab.git
cd ~/nav_lab_ws
colcon build --symlink-install --packages-select tb3_mission_lab
source install/setup.bash
```

> 새 지도·월드 파일을 **추가**했으면 `colcon build`를 다시 한 번 실행해야 `install/` 에 복사됩니다.
> 실행 전에 이전 시뮬레이션이 남아 있으면 정리하세요: `pkill -f gz; pkill -f ros2`

ROS 없이 로직만 먼저 확인할 수도 있습니다.

```bash
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab
python3 -m pytest test -q          # 10 passed
```

---

## 실습 1. 텍스트 그림으로 나만의 월드 만들기

`layouts/office.txt` 를 열어 보세요. 한 글자 = 0.5 m 칸입니다.

| 기호 | 의미 |
|---|---|
| `#` | 벽 (높이 1 m, 연속된 칸은 자동 병합) |
| `X` | 상자 장애물 0.5 m |
| `o` | 원기둥 장애물 (반지름 0.2 m) |
| `@` | 로봇 시작점 = 월드 원점 = 지도 원점 (**정확히 1개**) |
| `A`~`Z` (X 제외) | 배달 거점 |

```bash
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab
ros2 run tb3_mission_lab world_builder layouts/office.txt --name office
```

결과로 `worlds/office_world.sdf`, `config/office_stations.yaml`, `maps/office_gt.yaml`, `maps/office_preview.png` 가 생깁니다.
거점이 벽에 너무 가까우면(기본 0.6 m 미만) **경고**가 나옵니다 — 목표점이 코스트맵 inflation 안에 들어가 Nav2가 계획을 거부하기 때문입니다.

**과제 1-1.** 방 하나를 추가하거나 문 폭을 바꿔 새 레이아웃(`layouts/my_office.txt`)을 만드세요.
문 폭을 2칸(1.0 m)으로 줄이면 무슨 일이 생기는지 실습 4에서 확인합니다.

## 실습 2. SLAM 으로 지도 만들기

```bash
# 터미널 1
ros2 launch tb3_mission_lab slam.launch.py
# 터미널 2 — 모든 방을 골고루 돌며 스캔
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# 터미널 3 — 지도 저장 (이름을 office_slam 으로 하면 nav.launch.py 가 자동으로 사용)
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab/maps
ros2 run nav2_map_server map_saver_cli -f office_slam
cd ~/nav_lab_ws && colcon build --symlink-install --packages-select tb3_mission_lab
```

가상머신이 느려서 2초 안에 못 받은 경우 대기시간을 늘려서 다시 저장해 보세요.
가상머신이 느려서 2초 안에 못 받은 경우
대기시간을 늘려서 다시 저장해 보세요.
```bash
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab
ros2 run tb3_mission_lab map_compare maps/office_slam.yaml maps/office_gt.yaml \
    --tol 0.05 --align --png maps/slam_eval.png
```
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab/maps
ros2 run nav2_map_server map_saver_cli -f office_slam \
  --ros-args -p save_map_timeout:=20.0 -p use_sim_time:=true
ls office_slam.*

## 실습 3. SLAM 지도 정확도 정량 평가

눈으로 "잘 나왔네" 대신 숫자로 평가합니다.

```bash
cd ~/nav_lab_ws/src/ROS2_Nav2_Mission_Lab/tb3_mission_lab
ros2 run tb3_mission_lab map_compare maps/office_slam.yaml maps/office_gt.yaml \
    --tol 0.05 --align --png maps/slam_eval.png
```

| 지표 | 의미 |
|---|---|
| precision | SLAM 이 그린 벽 중 실제 벽에서 tol 이내인 비율 — 낮으면 **헛것**을 그림 |
| recall | 로봇이 볼 수 있는 실제 벽 표면 중 SLAM 이 그려낸 비율 — 낮으면 **빠뜨림** |
| F1 | 둘의 조화평균 |
| coverage | 로봇이 갈 수 있는 빈 공간 중 탐사된 비율 |
| free_err | SLAM 이 "비었다"고 했는데 실제로는 장애물 — **충돌 위험** |
| 최적 정렬 dx, dy, dθ | SLAM 지도 좌표계가 실제와 어긋난 정도 (스폰 오차·오도메트리 드리프트) |

`sdf_to_map` 을 쓰면 **기본 실습의 my_world.sdf 처럼 손으로 만든 월드도** 똑같이 평가할 수 있습니다.

```bash
ros2 run tb3_mission_lab sdf_to_map ~/my_nav_ws/src/my_tb3_nav/worlds/my_world.sdf -o /tmp/my_world_gt.yaml
ros2 run tb3_mission_lab map_compare ~/my_nav_ws/src/my_tb3_nav/maps/my_map.yaml /tmp/my_world_gt.yaml --tol 0.05 --align
```

**과제 3-1.** 천천히 꼼꼼히 돈 지도와 빠르게 대충 돈 지도의 F1·coverage 를 비교하세요.
**과제 3-2.** `--tol` 을 0.05 → 0.10 → 0.20 으로 바꾸며 F1 곡선을 그리고, 지도 해상도(0.05 m)와의 관계를 설명하세요.

## 실습 4. 미션 계획 미리보기 (ROS 없이)

Nav2 전역 플래너가 하는 일(장애물을 로봇 반지름만큼 부풀리고 최단 경로 탐색)을 Dijkstra 로 직접 해 보고, 전략별 총 거리를 비교합니다.

```bash
ros2 run tb3_mission_lab plan_preview --map maps/office_gt.yaml \
    --stations config/office_stations.yaml --mission config/mission.yaml --png plan.png
```

기본 설정(주문 6건, 배터리 30 m)에서의 출력:

```
전략             총 거리[m]    충전   방문 순서
fixed            73.49     3   @ → D → A → H⚡ → B → H⚡ → C → L → H⚡ → D → H
nearest          49.20     2   @ → L → B → H⚡ → A → C → H⚡ → D → D → H
priority         72.59     3   @ → L → A → H⚡ → D → H⚡ → B → H⚡ → C → D → H
best             47.97     2   @ → L → B → H⚡ → A → D → D → H⚡ → C → H
```

![전략별 예상 경로](docs/images/plan_preview.png)

| 전략 | 규칙 |
|---|---|
| `fixed` | mission.yaml 에 적힌 순서 그대로 (기본 실습 방식) |
| `nearest` | 현재 위치에서 경로상 가장 가까운 주문 먼저 (탐욕법) |
| `priority` | 우선순위 1(긴급) → 2 → 3, 같은 우선순위 안에서는 가까운 순 |
| `best` | 남은 주문의 모든 순열을 조사해 총 거리가 가장 짧은 순서 (외판원 문제, 8건 초과 시 nearest) |

**과제 4-1.** `best` 는 배터리를 고려하지 않고 순서를 정합니다. 충전 복귀까지 포함해 최적인 순서를 찾도록 `mission_core.choose_next()` 를 개선하세요.
**과제 4-2.** `priority` 가 `nearest` 보다 23 m 더 달립니다. 긴급 주문의 대기시간(도착 시각)을 지표로 추가해 두 전략의 득실을 정리하세요.

## 실습 5. 가제보에서 배달 미션 실행

```bash
# 터미널 1 — 지도(office_slam.yaml 이 있으면 그것, 없으면 정답 지도)로 내비게이션
ros2 launch tb3_mission_lab nav.launch.py
# 터미널 2 — Gazebo·RViz 가 다 뜬 뒤
ros2 run tb3_mission_lab delivery_node --ros-args -p use_sim_time:=true -p strategy:=nearest
# 터미널 3 (선택) — 주행 중 새 주문 넣기  "거점:우선순위"
ros2 topic pub --once /delivery_order std_msgs/String "{data: 'B:1'}"
```

노드는 시작하면 Nav2 플래너(`getPath`)로 거점 간 실제 경로 길이를 구해 **예상 계획**을 먼저 출력하고, 주행 후에는
`~/mission_reports/office_delivery_<전략>_<시각>_legs.csv`(구간별 결과)와 `_trace.csv`(궤적)를 남깁니다.

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `strategy` | (mission.yaml) | fixed / nearest / priority / best |
| `mission_file` | config/mission.yaml | 주문·배터리·제한시간 |
| `stations_file` | config/office_stations.yaml | 거점 좌표 |
| `report_dir` | ~/mission_reports | 결과 저장 폴더 |

## 실습 6. 결과 분석

```bash
# 한 번의 실행: 지도 위 궤적 + 구간별 계획 vs 실제 거리·시간
ros2 run tb3_mission_lab plot_report ~/mission_reports/office_delivery_nearest_*_legs.csv \
    --map maps/office_gt.yaml --stations config/office_stations.yaml
# 전략 비교 (4개 전략을 한 번씩 실행한 뒤)
ros2 run tb3_mission_lab plot_report ~/mission_reports/*_legs.csv --compare
```

**과제 6-1.** 네 전략을 각각 실행하여 (예상 거리, 실제 odom 거리, 시뮬레이션 시간, 재시도 횟수) 표를 만드세요. 계획 대비 실제 거리가 몇 % 늘었는지, 왜 늘었는지(회전, 감속, 경로 재계획) 설명하세요.
**과제 6-2.** Nav2 파라미터를 바꿔 같은 미션을 반복하고 비교하세요.

```bash
cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml ~/nav_lab_params.yaml
# inflation_radius, cost_scaling_factor, controller 의 최대 속도 등을 수정한 뒤
ros2 launch tb3_mission_lab nav.launch.py params_file:=$HOME/nav_lab_params.yaml
```

## 도전 과제

1. 레이아웃에 좁은 문(1 m)을 만들고 `inflation_radius` 를 바꿔 가며 통과 성공률을 측정
2. Gazebo 에서 주행 중 장애물을 하나 끌어다 통로를 막아 보고, 재시도·건너뛰기 로직이 어떻게 동작하는지 기록
3. `delivery_node` 에 "주문 취소" 토픽(`/delivery_cancel`)을 추가
4. `nav2_simple_commander` 의 `followWaypoints()` 로 같은 미션을 구현해 `goToPose()` 반복 방식과 비교

---

## 문제 해결

- **로봇이 너무 느리다 / 한 구간에 몇 분씩 걸린다** — VirtualBox 에서는 Gazebo 실시간 비율(RTF, Gazebo 창 오른쪽 아래 %)이 20 % 안팎으로 떨어지는 일이 흔합니다. 이 패키지의 제한시간·대기·소요시간은 모두 **시뮬레이션 시간** 기준이라 PC 속도와 무관하게 공정하게 비교됩니다. `headless:=True` 로 Gazebo GUI 를 끄면 빨라집니다.
- **`Goal was rejected` / 계획 실패** — 거점이 벽·장애물에 너무 가깝습니다. `world_builder` 경고를 확인하고 거점을 옮기세요.
- **로봇이 엉뚱한 곳에 있다고 생각한다(AMCL)** — 레이아웃의 `@` 와 스폰 위치(0,0)가 같아야 합니다. RViz 의 *2D Pose Estimate* 로 다시 맞출 수 있습니다.
- **그래프 한글이 네모로 보인다** — `sudo apt install fonts-nanum && rm -rf ~/.cache/matplotlib`

## 라이선스

Apache-2.0
