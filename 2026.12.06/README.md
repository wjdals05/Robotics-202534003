# 로보틱스 AI 4주차 | 2026.12.06 (일)

## 오늘 배운 내용

- 저장한 지도와 **AMCL**을 사용해 출발 자세를 잡고, RViz에서 목표를 지정해 **Nav2**로 주행했다. 명령이 전달되지 않을 때 `/cmd_vel`의 메시지 타입을 확인했다.
- **전역·지역 Costmap**에서 로봇 크기와 장애물 주변 여유를 표현하고, Dijkstra·A* 경로와 MPPI가 계산하는 주행 궤적을 살펴봤다.
- **Behavior Tree**로 계획, 제어, 복구를 연결했다. 초기 자세 오류나 갑자기 생긴 장애물을 재현해서 복구 전후를 비교하는 과제를 받았다.

---

## 1. 저장한 지도에서 Nav2로 목표까지 가기

전날의 `8_custom_config`는 Gazebo, SLAM Toolbox, RViz, 회피 주행 노드를 묶어서 **지도를 만드는 실행**에 사용했다. 오늘은 이미 저장한 지도 YAML과 PGM을 지도 서버에 넘기고, **AMCL로 위치를 추정하며 목표까지 이동하는 실행**을 구성했다.

### Nav2 서버가 나누어 맡는 일

| 서버 | 하는 일 |
| --- | --- |
| **Planner Server** | 시작 자세에서 목표까지 갈 전역 경로를 구한다. |
| **Controller Server** | 전역 경로와 주변 상태를 바탕으로 선속도와 각속도를 계산한다. |
| **Behavior Server** | 회전, 대기, 후진과 같은 개별 복구 동작을 실행한다. |
| **BT Navigator** | 목표를 받고 트리에 따라 계획·제어·복구를 호출한다. |

주행처럼 시간이 걸리는 요청은 **Action**을 사용한다. 목표를 보낸 뒤 진행 중 피드백과 최종 성공·실패 결과를 받을 수 있다. 각 서버는 **Lifecycle**로 준비 상태를 관리한다. `unconfigured → inactive → active`로 넘어가면 설정과 활성화가 차례로 이루어진 상태다. `autostart:=true`는 실습 구성의 자동 활성화에 사용했다.

### RViz에서 출발 자세와 목표 주기

아래 명령은 **Ubuntu Bash · ROS 2 Jazzy**에서 실행한다. TurtleBot3 Gazebo, Nav2, RViz2가 필요하다. 6·9·10번 패키지가 있는 워크스페이스의 루트에서 `colcon build --packages-up-to 10_costmap`을 실행하고, 각 터미널에서 ROS 환경과 `install/setup.bash`를 불러온다. 지도 YAML과 PGM은 한 폴더에 두고 `map:=`에는 YAML 경로를 지정한다.

```bash
# 터미널 1 · 수업의 커스텀 월드
ros2 launch 9_navigation my_nav_world.launch.py

# 터미널 2 · 지도 서버, AMCL과 Nav2
SHARE="$(ros2 pkg prefix --share 10_costmap)"
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
  map:="$SHARE/maps/custom_world.yaml" use_sim_time:=true autostart:=true

# 터미널 3 · RViz
rviz2 --ros-args -p use_sim_time:=true
```

1. Fixed Frame을 `map`으로 두고 지도 `/map`과 LiDAR `/scan`을 표시한다. 지도 **Durability**는 **Transient Local**, LaserScan과 Particle Cloud의 **Reliability**는 **Best Effort**로 맞춘다.
2. **2D Pose Estimate** 또는 `P`로 Gazebo의 실제 출발 위치를 찍고, 로봇이 보는 방향으로 드래그한다. `/particle_cloud`와 `/amcl_pose`를 켜고 스캔 점이 지도 벽에 맞는지 본다.
3. **Nav2 Goal** 또는 `G`로 빈 공간의 목표 위치와 도착 방향을 지정한다. 전역 경로가 생기는지, 로봇이 움직이고 목표에 도달하는지, 터미널에서 어느 서버가 실패했는지 확인한다.

### 경로가 나오는데 로봇이 움직이지 않을 때

수업에서는 Nav2가 `geometry_msgs/msg/Twist`를 발행했지만 Gazebo 브리지는 `TwistStamped`를 구독했다. 같은 `/cmd_vel` 이름으로 두 노드가 떠 있어도 타입이 다르면 속도 명령이 로봇에 도달하지 않는다.

```bash
ros2 topic info /cmd_vel -v
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /controller_server
ros2 run tf2_ros tf2_echo map base_footprint
```

**수업에서 적용한 수정** · `9_navigation`에 월드·스폰 런치, Burger 모델, 브리지 YAML을 넣었다. 스폰 런치가 `9_navigation/config/turtlebot3_burger_bridge.yaml`을 읽게 하고, 브리지의 `/cmd_vel` ROS 타입을 `Twist`로 바꿨다. 전날 회피 코드가 여전히 `TwistStamped`를 발행하는 구성에서는 같은 브리지를 사용할 때 타입을 다시 확인한다.

## 2. Costmap에서 로봇의 크기와 안전거리 보기

점유 격자 지도는 공간의 상태를 나타낸다. **Costmap**은 그 위에 로봇 크기와 장애물 주변 비용을 반영해 경로를 계산하는 데 쓴다.

| 내부 비용 값 | 의미 |
| --- | --- |
| `0` | 추가 비용이 없는 빈 영역 |
| `1~252` | 장애물 주변의 팽창 비용. 장애물에서 멀어질수록 낮아진다. |
| `253` | 로봇 중심이 이 칸에 가면 내접 반경 안에 장애물이 걸리는 영역 |
| `254` | 충돌할 장애물이 있는 셀 |
| `255` | 관측 정보가 없는 셀 |

- **Static Layer**는 저장한 지도의 벽을 반영한다. **Obstacle Layer**는 현재 센서 관측을 추가한다. **Voxel Layer**는 높이 정보가 있는 관측을 입체 격자에 반영한 뒤 2D Costmap에 투영할 수 있다. **Inflation Layer**는 장애물 주변에 거리별 비용을 만든다.
- **전역 Costmap**은 `map` 기준으로 전체 경로를 계획한다. **지역 Costmap**은 수업 설정에서 `odom` 기준이며, 로봇을 따라 이동하는 **롤링 윈도우**로 주변만 빠르게 갱신한다. 수정 실습의 지역 지도 크기는 `3 × 3 m`다.
- Gazebo에서 원기둥을 새로 놓으면 센서가 본 위치가 **Obstacle Layer**에 나타난다. 제거한 뒤 빔이 그 공간을 지나가면 **clearing**이 장애물 표시를 지운다. 새 관측을 추가하는 동작은 **marking**이다.

### 어떤 값을 바꾸는지 구분하기

| 설정 | 바꿨을 때 확인할 점 |
| --- | --- |
| `robot_radius` 또는 `footprint` | 충돌 계산에서 쓸 로봇의 크기. 너무 크게 잡으면 좁은 통로가 막히고, 너무 작게 잡으면 실제 차체가 벽에 닿을 수 있다. |
| `inflation_radius` | 장애물 주변 어디까지 비용을 부여할지 정한다. 큰 값은 벽에서 여유를 두는 경로를 유도한다. |
| `cost_scaling_factor` | 장애물에서 멀어질 때 비용이 떨어지는 정도다. 큰 값은 비용을 더 가파르게 떨어뜨린다. |
| `resolution` | 셀 하나의 크기. 작은 값은 벽과 곡선을 세밀하게 표현하고 계산할 셀 수를 늘린다. |

> **수업에서 강조한 점**  
> 실제로 통과할 수 있는 폭과 확보해야 할 여유를 함께 본다. 같은 시작점·목표에서 한 항목씩 바꾸고, 테스트에서 정한 값은 제출용 `nav2_params.yaml`에 반영한다.

`10_costmap`의 `nav_bringup_costmap.launch.py`는 패키지 내부의 설정 YAML을 읽는다. RViz에는 `/global_costmap/costmap`, `/local_costmap/costmap`과 발자국(footprint)을 추가하고, 색상표를 **Costmap**으로 고르면 비용 분포와 로봇 외곽을 함께 볼 수 있다.

---

## 3. 전역 경로를 구하고 지역 경로를 따라가기

- **Dijkstra**는 시작점에서 지금까지 쌓인 비용 `g`가 작은 후보부터 확정한다. 각 이동의 비용이 같을 때는 시작점에서 가까운 칸부터 넓게 퍼지는 모양으로 볼 수 있다.
- **A 스타**(A*)는 `f = g + h`를 사용한다. `h`는 목적지까지 남은 비용의 추정값이다. 예를 들어 4방향 격자에서는 맨해튼 거리를 고려할 수 있다. 최적 비용을 과대평가하지 않는 적절한 휴리스틱을 쓰면 최적 경로를 찾을 수 있다. 수업 패키지의 NavFn 설정은 `GridBased.use_astar`가 `false`이면 Dijkstra, `true`이면 A*를 사용한다.
- **Frontier Exploration**은 이미 확인한 빈 공간과 미관측 공간이 맞닿은 경계를 다음 후보로 삼는다. 갈 때 드는 비용과 새로 볼 수 있는 면적을 비교한다.
- **지역 제어기**는 전역 경로를 따라가면서 가까운 장애물에 반응하고 실제 속도 명령을 만든다. RViz에서 전역 경로 `/plan`, 제어기 기준으로 변환한 `/transformed_global_plan`, MPPI의 `/optimal_trajectory`를 비교했다.

### 웨이포인트에서 바퀴 속도까지

경로는 웨이포인트 사이를 연결해 표현한다. **Lookahead** 예시에서는 가장 가까운 경로점에서 진행 방향으로 떨어진 목표점을 잡는다. 그 점을 로봇 기준 `(x, y)`로 바꾸면, X축은 정면이고 Y축은 왼쪽이다.

1. 곡률은 `κ = 2y / (x² + y²)`다. `κ > 0`이면 좌회전, `κ < 0`이면 우회전이다.
2. 선속도 `v`를 정하면 각속도는 `ω = vκ`다.
3. 바퀴 간 거리가 `L`이면 오른쪽 바퀴의 선속도는 `v + ωL/2`, 왼쪽은 `v − ωL/2`다. 차동 구동에서는 이 속도 차로 회전한다.

앞을 너무 짧게 보면 지그재그로 반응할 수 있고, 너무 멀리 보면 U자 구간 안쪽을 가로지르는 방향을 향할 수 있다. 곡선 구간의 모양과 목표점 방향에 따라 바라보는 거리를 조절하는 방법을 살펴봤다.

## 4. MPPI는 어떤 움직임을 선택할까?

**DWA/DWB**는 가능한 속도 조합의 짧은 궤적을 평가한다. **TEB**는 시간과 운동 제약을 고려해 경로를 최적화한다. 수업의 **MPPI(Model Predictive Path Integral)**는 여러 속도 시퀀스에 작은 변화를 주고, 운동 모델로 가능한 미래 궤적을 계산해 비용을 비교한다. 낮은 비용의 후보가 제어 갱신에 더 크게 반영된다.

- 수업 설정의 `FollowPath`는 `batch_size: 2000`, `time_steps: 56`, `model_dt: 0.05`를 사용했다. 한 번의 계산에서 앞쪽 **약 2.8초**를 평가한다.
- **CostCritic**은 Costmap의 위험을 평가하고, **Goal·GoalAngle**은 목표까지의 거리와 도착 방향을 본다. **PreferForward**는 전진을 선호하도록 비용을 준다.
- **PathFollow**는 경로를 따라 전진하는 정도, **PathAlign**은 예측 궤적이 전역 경로와 얼마나 잘 맞는지, **PathAngle**은 앞쪽 경로점을 바라보는 방향을 평가한다.
- `cost_weight`는 해당 평가의 영향력, `cost_power`는 비용에 대한 반응의 강도를 조절한다. 경로를 강하게 따라가게 하면 우회가 필요한 구간에서 여유가 줄 수 있으므로, **경로 추종과 장애물 회피 평가를 같이** 살핀다.

## 5. Behavior Tree로 복구하고 다시 시도하기

**FSM(유한 상태 머신)**은 상태와 전이로 행동을 표현한다. 앞선 회피 실습의 `MOVE → TURN`이 한 예다. **Behavior Tree**는 큰 행동을 조건과 동작으로 나누고, 각 노드의 결과 **성공·실패·실행 중**을 부모에 전달한다. 노드 사이에서 공유할 목표나 경로는 **블랙보드**에 둔다.

| 노드 | 실행 방식 |
| --- | --- |
| **Sequence** | 자식을 순서대로 실행하고, 모두 성공하면 성공한다. 중간에 하나가 실패하면 멈춘다. |
| **Fallback** | 앞에서부터 시도해 성공한 동작이 나오면 성공한다. 전부 실패하면 실패한다. |
| **Reactive** 유형 | 다음 틱에 앞쪽 조건부터 다시 확인해 진행 중인 행동을 중단할 수 있다. |
| **Parallel** | 여러 자식의 결과를 살피며, 설정된 성공·실패 개수에 따라 판단한다. |
| **RecoveryNode** | 본 행동이 실패하면 복구 행동을 실행하고, 복구가 성공하면 본 행동을 다시 시도한다. 복구 실패나 재시도 한도 초과 시 종료한다. |

**수업 실습** · **2D Pose Estimate**로 어긋난 초기 자세를 주거나, 시뮬레이터에서 경로를 장애물로 막아 실패를 재현한다. 기본 트리와 수정 트리에서 대기, 회전, 후진, Costmap 갱신 뒤 계획이 어떻게 재시도되는지 비교한다. 대칭 환경에서 자세가 크게 어긋나면 회전이나 후진만으로 위치가 맞지 않을 수 있다.

### Groot2에서 복구 트리 수정하기

1. `11_bt`에 기본 XML을 보관할 폴더와 편집용 폴더를 둔다. Groot2에서 Nav2 노드 정의를 불러온 뒤 편집용 트리를 연다.
2. 어느 조건에서 계획 또는 제어가 실패하는지 읽고, 그때 필요한 복구 행동을 부모 노드 아래에 연결한다. XML로 저장하고 `bt_navigator`가 실제로 그 경로를 읽는지 확인한다.
3. 수업 실습의 수정본을 비교할 때는 워크스페이스에서 아래 명령으로 기본 실행과 복구 트리 실행을 번갈아 연다.

```bash
ros2 launch 10_costmap class_navigation.launch.py
# 기본 실행을 종료한 뒤 수정 트리로 실행
ros2 launch 10_costmap class_navigation.launch.py use_class_recovery:=true

# 별도 터미널에서 적용된 트리 확인
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
```

## 6. 수정한 파일과 설정값이 주행에 주는 변화

아래 편집 명령은 Ubuntu Bash에서 Git의 `2026.12.06` 폴더를 열고 실행한다.

### 속도 명령과 브리지

```bash
nano 9_navigation/config/turtlebot3_burger_bridge.yaml
# /cmd_vel의 ros_type_name: TwistStamped → Twist. Nav2 속도 명령을 Gazebo에 전달한다.

nano 9_navigation/launch/spawn_my_burger_edit.launch.py
# 이후 수정본: 브리지 경로를 시스템 TurtleBot3 폴더 → 9_navigation/config/로 변경했다.

nano 10_costmap/launch/nav_bringup_costmap.launch.py
# params_file: 10_costmap/config/nav2_params.yaml을 읽도록 변경했다.
```

### Costmap과 MPPI 설정

```bash
nano 10_costmap/config/nav2_params.yaml
# global_costmap.robot_radius: 수업 Git 0.50 → 수정본 0.14 m. 좁은 통로의 가용 폭이 넓어진다.
# local_costmap.robot_radius: 수업 Git 0.22 → 수정본 0.14 m. 지역 충돌 판정 범위가 줄어든다.
# inflation_radius: 수업에서 0.1·0.4·1.5 m 시험, Git 0.70 m. 키우면 벽 주변 비용 영역이 넓어진다.
# cost_scaling_factor: Git 3.0. 키우면 벽에서 멀어질 때 비용이 더 빠르게 내려간다.
# local_costmap.resolution: 수업 실험 0.05 → 0.01 m/cell. 코너 윤곽이 세밀해지고 셀 수가 늘어난다.
# scan.marking/clearing: Git true. 새 장애물을 표시하고, 사라진 장애물의 흔적을 지운다.
# GridBased.use_astar: false → true로 바꾸면 Dijkstra에서 A 스타(A*)로 전환된다.
# FollowPath.batch_size: Git 2000. 키우면 더 많은 후보 궤적을 평가한다.
# FollowPath.time_steps: Git 56, model_dt: 0.05초. 현재 예측 구간은 2.8초다.
# CostCritic.cost_weight: Git 3.81. 키우면 높은 비용 구역을 지나는 궤적의 불이익이 커진다.
# PathAlignCritic.cost_weight: Git 14.0. 키우면 전역 경로에서 벗어난 궤적의 불이익이 커진다.
```

### 복구 트리

```bash
nano 10_costmap/behavior_trees/nav_to.xml
# 이후 비교용 수정본: 대기 2초 → Costmap 갱신 → 회전 약 45° → 후진 0.15 m를 순차 시도한다.
```

`nav_to.xml`은 단일 목표, `nav_thru.xml`은 여러 목표를 지나는 실행에 적용한다. `use_class_recovery:=true`로 켜고, 기본 트리와 같은 장애물 조건에서 복구 후 다시 출발하는지 비교한다.


