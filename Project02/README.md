# Project02 · Nav2의 경로 계획과 위치 추정 실패 복구

**김정민 · 202534003** | ROS 2 Jazzy · Gazebo Harmonic · TurtleBot3 Burger

Gazebo의 `custom_world`에서 TurtleBot3 Burger가 경로 계획 또는 경로 추종에 실패했을 때, Nav2가 원인에 따라 다른 복구 행동을 선택하도록 Behavior Tree를 수정했다. 초기 위치를 잘못 지정한 경우에는 AMCL을 재초기화했고, 임시 장애물로 경로가 막힌 경우에는 위치 추정을 유지한 채 대기하고 회전했다. 두 시연 모두 처음 지정한 목표까지 주행을 재개했고 RViz2에서 `reached`를 확인했다.

[수정 트리](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml) · [원본 트리](colcon_ws/src/11_bt/behavior_trees/original/navigate_to_pose_w_replanning_and_recovery.xml) · [모의 검사 결과](#5-모의-검사-결과) · [검사 코드](checks/check_recovery.py)

[실행 방법](#4-실행-방법) · [수정 전후 비교](#6-gazebo-실험과-비교) · [위치 복구 시연](#시연-1-잘못된-초기-위치-복구) · [장애물 복구 시연](#시연-2-임시-장애물-제거-후-주행-재개) · [제출 파일](#9-제출-자료)

## 1. 문제와 설계 근거

### 위치 추정과 장애물 관측

AMCL은 여러 입자로 로봇의 가능한 위치와 방향을 표현한다. 바퀴에서 추정한 이동량으로 입자를 이동시키고, 각 위치에서 예상되는 벽까지의 거리와 LiDAR 관측을 비교해 가중치를 갱신한다. RViz의 초기 위치를 잘못 지정하면 실제 로봇과 멀리 떨어진 곳에 입자가 집중될 수 있다. 이때는 지도상의 로봇 아이콘뿐만 아니라 스캔이 벽에 얼마나 잘 겹치는지도 확인해야 한다.

좌표 변환은 `map → odom → base_footprint → base_link → base_scan` 순서로 이어진다. AMCL은 지도와 오도메트리 사이의 변환을 보정한다. 시뮬레이터의 차동 구동 플러그인은 주행에 따른 상대 위치를 제공하고, 로봇 모델은 본체와 센서 사이의 고정 관계를 정의한다.

### 경로를 만들 때와 따라갈 때의 차이

NavFn은 AMCL이 추정한 현재 위치에서 목표까지 전역 경로를 계산한다. MPPI는 이 경로와 주위 장애물 정보를 이용해 속도 명령을 생성한다. 따라서 지도를 기준으로 로봇의 위치를 잘못 추정하면 출발점 자체가 잘못되고, 위치가 정확한 상태에서도 새 장애물이 등장하면 경로를 만들거나 따라가기 어려워진다.

기본 Behavior Tree는 계획과 추종 각각에 한 번의 Costmap 갱신 및 재시도를 둔다. 이후에도 실패하면 Costmap 초기화, 약 90° 회전, 5초 대기, 0.30 m 후진을 순환한다. Costmap 초기화는 장애물 비용을 갱신할 계기를 마련한다. 제자리 회전은 LiDAR 관측 방향을 바꾼다. AMCL의 위치 후보를 전역에 다시 분포시키려면 별도의 서비스 호출이 필요하다. [강사 과제 안내](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Project02)

### 복구 조건을 선택한 이유

참고 저장소는 상위 복구 조건에 시작점 오류 `203`, `205`를 추가하고, 공통 복구 순환에서 5초 대기 다음에 AMCL 재초기화 분기를 둔다. 이 순서에서는 지도 갱신이나 대기로 해소되는 실패를 먼저 처리할 수 있다. 공통 순환이 계속 진행되면 장애물로 인한 실패에서도 AMCL 초기화 단계에 도달할 수 있다. 본 트리는 시작점 관련 오류가 확인된 경우에만 AMCL 복구를 시도하고, 경로 계획과 경로 추종 오류에는 각각 대기·회전 또는 후진·회전을 사용한다. [참고 README](https://github.com/tngur0114/Robotics-202534102/blob/d7b6fdd16299a200fe01f89783557160e08aebca/Project%232/README.md) · [참고 nav_to.xml](https://github.com/tngur0114/Robotics-202534102/blob/d7b6fdd16299a200fe01f89783557160e08aebca/Project%232/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml)

## 2. 수정한 Behavior Tree

![Groot2에서 연 nav_to.xml의 MainTree 전체](assets/groot2_main_tree.png)

Groot2에서 수정한 `nav_to.xml`의 `MainTree`를 열어 캡처했다. 왼쪽의 `RetryAfterPoseRecovery`에서 위쪽 가지를 따라가면 주행과 장애물 복구가, 아래쪽 가지를 따라가면 위치 복구가 보인다. [Groot2 캡처 원본](assets/groot2_main_tree.png)과 [노드별 설정값](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml)을 함께 확인할 수 있다.

### 정상 주행

1. `ControllerSelector`와 `PlannerSelector`가 사용할 플러그인을 정한다. 기본값은 각각 `FollowPath`, `GridBased`다.
2. `ComputePathToPose`가 목표 `{goal}`을 읽어 경로 `{path}`를 블랙보드에 기록한다. `RateController`의 설정 주파수는 1 Hz다.
3. `FollowPath`가 경로를 받아 MPPI로 속도 명령을 계산한다. `PipelineSequence`는 추종 도중에도 앞쪽 계획 노드를 다시 실행할 수 있다. 각 서버는 실패 원인을 `{compute_path_error_code}`와 `{follow_path_error_code}`에 기록한다.

### 복구를 세 단계로 나눈 이유

```text
RetryAfterPoseRecovery (위치 복구 1회)
├── RetryAfterObstacleRecovery (장애물 복구 후 주행 재시도 3회)
│   ├── NavigateWithReplanning (경로 계획과 추종)
│   │   ├── RetryGlobalPlan (계획 단계 재시도 1회)
│   │   └── RetryTracking (추종 단계 재시도 1회)
│   └── InterruptObstacleRecovery
│       ├── GoalUpdated
│       └── ChooseByFailure (계획 차단 / 추종 차단)
└── InterruptPoseRecovery
    ├── GoalUpdated
    └── SuspectStartPose (203 또는 205에서 위치 복구)
```

1. **실패한 단계부터 복구한다.** 계획기가 복구 가능한 오류를 내면 Global Costmap을 지우고 같은 목표로 한 번 다시 계획한다. 시작점 점유 오류 `205`도 일시적인 장애물 관측에서 나올 수 있으므로 여기서 먼저 재계획한다. 추종기가 복구 가능한 오류를 내면 1.5초 동안 장애물이 움직일 시간을 준 뒤 Local Costmap을 지우고 추종을 다시 시도한다. 이렇게 하면 한 번의 센서 갱신으로 풀리는 실패에서 상위 복구까지 들어가는 일을 줄일 수 있다.
2. **주행 실패가 이어지면 계획과 추종을 구분한다.** `ChooseByFailure`는 먼저 계획 오류를 본다. 통로가 막혀 있으면 2초 기다린 뒤 재계획하고, 다음 복구에서는 약 90° 회전한다. 계획이 성공했다는 코드 `0`과 복구 가능한 추종 오류가 함께 있을 때는 짧은 후진이나 회전으로 로봇 주변 상황을 바꾼다. 코드 `0`을 확인해 이전 추종 오류가 남아 있어도 현재 경로 계획이 실패한 상황에서 후진 분기를 선택하지 않도록 했다.
3. **시작 위치 이상은 바깥에서 처리한다.** 시작점이 지도 밖이라는 `203`이나 Costmap 갱신 후에도 남는 `205`에서는 `SuspectStartPose`가 AMCL을 재초기화한다. 장애물만 관측된 경우에는 이미 얻은 위치 추정을 보존하는 편이 주행을 이어가는 데 유리하다. 위치 재초기화는 한 번으로 제한하고, 두 복구 분기의 앞에는 `GoalUpdated`를 둬 새 목표가 들어오면 현재 복구를 중단하고 그 목표를 처리하도록 했다.

### 실패 시 행동

아래 동작의 근거는 [수정 XML](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml)과 [Jazzy 플래너 오류 코드](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_msgs/action/ComputePathToPose.action)다.

| 실패 상황 | 검사 조건 | 해당 분기의 동작 |
| --- | --- | --- |
| 계획 경로를 만들지 못함 | `WouldAPlannerRecoveryHelp` · Jazzy 기준 200, 207, 208 | Global Costmap을 한 번 갱신하고 다시 계획한다. 계속 실패하면 시스템 복구가 2초 대기와 약 90° 회전을 순환 후보로 사용한다. |
| 유효한 경로를 따라가지 못함 | 계획 오류 코드 0과 `WouldAControllerRecoveryHelp` | 1.5초 대기하고 Local Costmap을 갱신한 뒤 다시 추종한다. 계속 실패하면 시스템 복구가 0.15 m 후진과 약 90° 회전을 순환 후보로 사용한다. 후진 속도는 0.08 m/s이다. |
| 계획 시작점이 지도 범위 밖 또는 점유 상태 | 203 또는 205. 205는 Global Costmap 갱신 후 다시 계산한다. | AMCL 초기화 서비스를 요청하고 약 180° 회전한다. 1초 기다린 뒤 Local·Global Costmap을 차례로 갱신하고 원래 목표로 재계획한다. |
| 목표가 지도 밖 또는 점유 상태 | 플래너가 204 또는 206을 반환한 경우 | 현재 복구 조건을 충족하지 않아 실패를 반환한다. 목표 위치를 유효한 곳으로 다시 지정해야 한다. |

`RecoveryNode`는 주 행동이 실패했을 때 복구를 호출한다. 복구 분기가 성공하면 주 행동의 첫 단계로 돌아가 같은 목표를 다시 시도한다. `RoundRobin`은 이번 복구에서 성공한 후보 뒤의 순서를 기억한다. 계획 실패가 이어지면 대기 → 회전 → 대기가 후보가 되며, 중간에 경로를 찾으면 바로 주행으로 이어진다. RViz2의 `Recoveries`는 Costmap 갱신과 회전 등 실제 복구 행동을 집계하므로 상위 노드의 재시도 한도와 수치가 다를 수 있다. [Jazzy RecoveryNode 구현](https://api.nav2.org/nav2-jazzy/html/recovery__node_8cpp_source.html) · [RoundRobin 구현](https://api.nav2.org/nav2-jazzy/html/round__robin__node_8cpp_source.html)

### 위치 복구가 실행되는 예

시작점이 지도 밖이면 NavFn이 203을 반환할 수 있다. 이 값은 기본 계획 복구 조건에 포함되지 않는다. 안쪽 분기의 계획·추종 조건이 모두 실패하면 바깥쪽 `SuspectStartPose`가 203을 확인한다. 이후 AMCL 서비스 요청, 회전, 대기, 두 비용 지도 갱신 순서로 실행한다. 회전 중 충돌 위험 등으로 행동이 실패하면 `Sequence`가 그 자리에서 종료된다. 이때 남은 Costmap 갱신을 실행하거나 주행 성공을 반환하지 않는다.

```xml
<ReinitializeGlobalLocalization service_name="reinitialize_global_localization" server_timeout="1000"/>
<Spin spin_dist="3.14" time_allowance="20.0" error_code_id="{spin_error_code}"/>
<Wait wait_duration="1.0"/>
```

서비스 응답 제한은 1,000 ms이며 회전 허용 시간은 20초다. AMCL 재초기화는 지도 전역에 위치 가설을 다시 분포시킨다. 그 상태에서 약 180° 회전하면 `update_min_a` 기준인 0.2 rad를 여러 차례 넘어 회전 중 LiDAR 관측으로 가설을 갱신할 수 있다. 1초 대기한 뒤 Local과 Global Costmap을 차례로 지운다. Local은 로봇 주변의 장애물을 다시 관측하고, Global은 보정된 지도 좌표계에서 장애물 위치를 반영한다. 이후 보정된 위치에서 기존 목표까지 경로를 계산한다. 서비스가 응답한 뒤에도 지도와 스캔의 정렬 및 Gazebo의 실제 이동으로 위치 복구 결과를 확인한다.

## 3. 환경과 파일

대상 환경은 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic이다. Nav2, TurtleBot3 Gazebo, ROS–Gazebo Bridge, Robot State Publisher, RViz2, colcon이 필요하다. Groot2는 편집과 캡처를 위해 사용한다. 기본 `custom_world`의 바닥은 월드 파일에 포함되어 Gazebo Fuel에 접속하지 않아도 시작된다.

| 파일 | 역할 |
| --- | --- |
| [`6_gazebo/worlds/custom_world.world`](colcon_ws/src/6_gazebo/worlds/custom_world.world) | 내장 바닥과 시연 월드의 벽·장애물 배치 |
| [`9_navigation/launch/my_nav_world.launch.py`](colcon_ws/src/9_navigation/launch/my_nav_world.launch.py) | 월드를 시작하고 Burger를 기본 위치 `(-2.0, -0.5)`, 방향 0 rad에 스폰 |
| [`9_navigation/config/turtlebot3_burger_bridge.yaml`](colcon_ws/src/9_navigation/config/turtlebot3_burger_bridge.yaml) | LiDAR와 주행 관련 토픽을 Gazebo와 ROS 2 사이에서 연결. `/cmd_vel`은 `geometry_msgs/msg/Twist`로 전달 |
| [`10_costmap/maps/custom_world.yaml`](colcon_ws/src/10_costmap/maps/custom_world.yaml) | PGM 지도 파일, 원점, 0.05 m 해상도 정의 |
| [`10_costmap/launch/nav_bringup_costmap.launch.py`](colcon_ws/src/10_costmap/launch/nav_bringup_costmap.launch.py) | 지도 서버·AMCL과 Nav2 주행 노드 실행 |
| [`11_bt/config/nav2_params.yaml`](colcon_ws/src/11_bt/config/nav2_params.yaml) | AMCL, NavFn, MPPI, Costmap 및 Spin·Wait·BackUp 설정. Local과 Global 모두 이전 실습의 로봇 반경 0.14 m, Inflation 반경 0.70 m, 비용 감쇠 계수 3.0 사용 |
| [`11_bt/launch/nav_bringup_bt.launch.py`](colcon_ws/src/11_bt/launch/nav_bringup_bt.launch.py) | 설치된 `nav_to.xml`, `nav_thru.xml` 절대경로를 `RewrittenYaml`로 삽입하고 지도와 함께 Nav2에 전달 |
| [`11_bt/setup.py`](colcon_ws/src/11_bt/setup.py) | XML, YAML과 Launch를 패키지 공유 디렉터리에 설치 |
| [`6_gazebo/launch/my_world.launch.py`](colcon_ws/src/6_gazebo/launch/my_world.launch.py) | 월드 이름을 읽고 Gazebo 서버·GUI와 Robot State Publisher를 시작한다. 프로젝트 실행 시 9번 패키지의 스폰 파일로 연결한다. |
| [`9_navigation/launch/spawn_my_burger_edit.launch.py`](colcon_ws/src/9_navigation/launch/spawn_my_burger_edit.launch.py) | [Burger SDF](colcon_ws/src/9_navigation/models/turtlebot3_burger/model.sdf)를 생성한다. 센서·주행 토픽용 YAML 브리지와 월드별 `/clock` 브리지를 각각 실행한다. |
| [`10_costmap/config/nav2_params.yaml`](colcon_ws/src/10_costmap/config/nav2_params.yaml) | 10번 실습의 기준 설정이다. 이 프로젝트에서는 11번 설정의 두 BT 경로를 실행 시 채운다. |
| [`10_costmap/rviz/class_navigation.rviz`](colcon_ws/src/10_costmap/rviz/class_navigation.rviz) | 지도, 스캔, 입자 분포, 전역 경로 및 목표 입력 도구를 표시한다. |
| [`11_bt/behavior_trees/edit`](colcon_ws/src/11_bt/behavior_trees/edit) | `nav2_tree_nodes.xml`은 Groot2의 노드 목록이며 `nav_thru.xml`은 다중 목표용이다. 단일 목표용 `nav_to.xml`을 수정했다. |
| [`11_bt/package.xml`](colcon_ws/src/11_bt/package.xml) | 10번 패키지 및 Launch 관련 의존성을 선언한다. 각 패키지의 `resource` 파일은 ament 색인에 등록된다. |

6번 패키지의 `spawn_burger.launch.py`와 자체 브리지 설정은 단독 월드 실습에 사용한다. Jazzy의 `ros_gz_bridge` 1.0.25는 CLI에서 월드 시계를 먼저 등록하면 같은 프로세스의 `config_file`을 읽지 않는다. 두 스폰 런치 모두 별도 브리지 노드로 시계와 YAML 토픽을 연결한다. 10번의 `class_navigation.launch.py`, 자체 BT와 좁은 통로용 `narrow_map` 및 `narrow_world`는 이전 실습용이다. 본 실험은 아래의 9번과 11번 런치 조합을 사용한다.

### Costmap과 제어 설정

두 트리의 동작을 비교할 때는 로봇 반경 0.14 m와 동일한 YAML을 사용한다. 로봇 반경은 충돌 검사 형상에, Inflation 반경은 장애물 주위에 비용을 적용하는 범위에 영향을 준다. [참고 저장소의 Costmap 실험](https://github.com/tngur0114/Robotics-202534102/blob/d7b6fdd16299a200fe01f89783557160e08aebca/Project%232/README.md#5-costmap-파라미터-조정)

Global Costmap은 `map` 기준으로 정적 지도와 센서 장애물을 합쳐 1 Hz로 갱신한다. Local Costmap은 `odom` 기준으로 5 Hz로 갱신하고 MPPI 제어기는 20 Hz로 동작한다. 비용 지도를 지워도 Gazebo에 놓인 물체는 다음 스캔에서 다시 관측된다. 따라서 우회로가 없는 상황에서는 기다리거나 목표를 다시 선택할 필요가 있다.

## 4. 실행 방법

세 터미널을 각각 저장소 루트에서 열고 아래 순서대로 실행한다. 터미널 1에서 빌드가 끝나고 Gazebo에 로봇이 나타나면 터미널 2를 실행한다. ROS 의존 패키지가 빠진 경우, Jazzy 환경을 불러온 뒤 빌드 전에 `rosdep install --from-paths src --ignore-src -r -y`를 실행한다.

```bash
# 터미널 1 · 빌드와 Gazebo
cd Project02/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to 11_bt
source install/setup.bash
ros2 launch 9_navigation my_nav_world.launch.py
```

시연 영상과 같은 중앙 시작점을 사용하려면 마지막 명령에 `x_pose:=-0.4 y_pose:=-0.5`를 추가한다.

```bash
# 터미널 2 · Nav2 및 RViz2
cd Project02/colcon_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch 11_bt nav_bringup_bt.launch.py rviz:=true
```

```bash
# 터미널 3 · 적용 확인
cd Project02/colcon_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 lifecycle get /bt_navigator
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 service type /reinitialize_global_localization
ros2 topic echo /clock --once
ros2 topic echo /scan --once --field header
ros2 topic echo /odom --once --field header
```

Gazebo 서버만 실행할 때는 첫 번째 런치에 `gui:=false`를 전달한다. `bt_navigator`가 `active`인지, XML 경로가 `11_bt/behavior_trees/edit/nav_to.xml`로 끝나는지 확인한다. AMCL 서비스 타입은 `std_srvs/srv/Empty`다. 목표를 보내기 전에 RViz에서 초기 자세를 지정하고 `bt_navigator`가 `active`가 될 때까지 기다린다. RViz에서 지도 또는 로봇이 비어 보이면 `/clock`과 `/scan` 수신, Fixed Frame `map`, `2D Pose Estimate`를 순서대로 확인한다.

### Groot2에서 트리 확인

Editor 설정에서 빈 포트를 XML에서 생략하는 옵션을 활성화한다. `src/11_bt/behavior_trees/edit`에서 `nav2_tree_nodes.xml`을 먼저 열고 같은 창에서 `nav_to.xml`을 연다. 전체 트리와 `SuspectStartPose`를 확대해 확인한다. 편집 후에는 저장하고 재빌드한 뒤 Nav2를 다시 실행한다.

## 5. 모의 검사 결과

[검사 코드](checks/check_recovery.py)는 XML에서 두 상위 복구 분기를 읽어 조건과 행동 순서를 검사한다. Python 3.10에서 독립된 사례 **17개가 모두 통과**했다. 플래너·제어기의 응답을 입력으로 주고 동작 서버의 결과를 가정했다. 각 사례는 `RoundRobin`의 첫 후보부터 시작한다. ROS 통신, 시간 경과, 재진입 시의 순환 상태와 실제 로봇 이동은 검사 범위 밖이다.

```bash
# Ubuntu Bash · Project02/colcon_ws에서 실행
python3 ../checks/check_recovery.py
```

17개 중 대표적인 다섯 사례를 정리했다. 계획 오류가 203일 때와 208일 때의 첫 행동을 비교하면 위치 복구와 장애물 복구가 어떻게 구분되는지 알 수 있다.

| 입력 조건 | 관찰한 모의 결과 | 해석 |
| --- | --- | --- |
| 계획 203, 이전 추종 실패가 남아 있음 | AMCL 초기화 → 회전 → 대기 → 지역·전역 지도 갱신 | 이전 제어 상태로 인해 후진하는 상황을 피했다. |
| 계획 208 | 대기 | 장애물로 경로가 막힌 경우에 위치 후보를 보존한다. |
| 계획 0, 제어 복구 가능, 후진 실패 | 후진 시도 → 회전 | 한 후보가 실패하면 다음 후보를 즉시 선택한다. |
| 계획 203, AMCL 서비스 실패 | 서비스 요청 단계에서 종료 | 초기화에 실패한 뒤 불필요한 회전을 생략한다. |
| 계획 204, 이전 추종 실패가 남아 있음 | 복구 실패 반환 | 목표 오류가 있을 때 후진하거나 위치를 초기화하지 않는다. |

## 6. Gazebo 실험과 비교

| 실험 | 재현 절차 | 판단 기준 |
| --- | --- | --- |
| 정상 주행 | RViz에서 실제 스폰 위치에 `2D Pose Estimate`를 주고 +x 방향으로 드래그한다. 예시 목표 `(1.6, 1.0)`를 지정한다. | LiDAR와 지도 벽이 정렬되고, Gazebo 로봇이 목표 영역에 도달한다. |
| 임시 장애물로 경로 차단 | `x_pose:=-0.4 y_pose:=-0.5`로 시작한다. 목표 `(1.6, 1.0)`을 보낸 직후 네 개의 벽으로 로봇 주변을 막고 시뮬레이션 시간으로 5초 뒤 벽을 제거한다. | 장애물이 비용 지도에 반영된 뒤 대기·회전과 같은 복구 행동이 실행되고, 벽이 사라진 뒤 같은 목표로 주행을 재개하는지 확인한다. |
| 잘못된 시작 위치 | `x_pose:=-0.4 y_pose:=-0.5`로 시작한다. RViz에서 지도 오른쪽 바깥 `(3.2, -0.5)`를 초기 자세로 준 뒤 목표 `(0.6, -0.5)`를 지정한다. | 플래너 오류 203, AMCL 재초기화, 약 180°의 회전, 같은 목표에 대한 주행 재개를 확인한다. |
| 지속 차단 | 장애물을 유지해 통로를 완전히 막고 같은 목표를 요청한다. | 재시도 한도 이후의 동작과 최종 Action 상태를 기록한다. |

원본 BT를 시험할 때는 터미널 3에서 기존 목표를 끝내고 아래 첫 번째 목표를 보낸다. 로봇과 장애물 배치를 복원하고 같은 초기 자세를 준 뒤 두 번째 목표로 수정 BT를 시험한다.

```bash
ORIG="$(ros2 pkg prefix --share 11_bt)/behavior_trees/original/navigate_to_pose_w_replanning_and_recovery.xml"
POSE='{header: {frame_id: map}, pose: {position: {x: 1.6, y: 1.0}, orientation: {w: 1.0}}}'
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: $POSE, behavior_tree: '$ORIG'}" --feedback
# 같은 조건으로 복원한 뒤 수정 BT 실행
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: $POSE}" --feedback
```

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Nav2 1.3.14 환경에서 GUI 없이 실행했다. 잘못된 초기 자세는 `/initialpose`로 보냈다. 좌표 오차는 Nav2의 추정 위치와 별도로 Gazebo에서 읽은 로봇 위치와 목표 사이의 거리다.

| 조건 | 원본 BT | 수정 BT |
| --- | --- | --- |
| 정상 출발 | 성공, 13.8초, 목표와 0.15 m | 성공, 12.7초, 목표와 0.22 m |
| 기본 시작점에서 위치 오류 | 203으로 종료. 로봇은 출발 위치에 머물렀다. | 최초 시험에서 AMCL 재초기화와 회전에 성공하고 움직였으나, 추정 위치가 벽 가까이 이동하면서 208로 종료했다. |
| 5초간 임시 장애물 | Costmap 갱신·회전·대기 후 성공, 17.0초, 목표와 0.26 m | 세 번째 복구에서 기다린 뒤 성공, 16.7초, 목표와 0.32 m |

시간은 목표를 보낸 시점부터의 시뮬레이션 시간이다. 장애물 실험에서는 `x_pose:=-0.4 y_pose:=-0.5`로 시작해 목표 `(1.6, 1.0)`을 보냈다. 로봇을 둘러싸는 네 개의 낮은 벽을 추가하고 5초 뒤 제거했다. 벽 중심은 시작점에서 네 방향으로 각각 0.58 m 떨어져 있고 두께는 0.10 m다. 재시도 한도가 2회였던 초기 트리는 벽을 제거한 직후에도 경로를 찾지 못해 208로 종료했다. 한도를 3회로 올리자 한 차례 더 대기하고 같은 목표에 대한 주행을 재개했다.

중앙 시작점의 위치 오류 실험에서는 203이 발생한 뒤 AMCL 재초기화, 회전, 비용 지도 갱신이 실행됐다. Nav2는 16.7초에 성공을 반환했고, Gazebo의 정지 위치는 `(0.463, -0.417)`로 목표에서 0.16 m 떨어졌다.

## 7. 시연 영상과 결과

![Gazebo 월드와 RViz2의 Navigation 및 Localization 활성 상태](assets/gazebo_rviz_ready.png)

Gazebo에는 로봇과 실제 장애물 배치를, RViz2에는 추정 위치·LiDAR 스캔·Costmap·내비게이션 상태를 표시했다. 위 캡처는 목표 전송 전의 준비 상태다. 두 시연은 중앙 시작점 `(-0.4, -0.5)`에서 각각 시작했으며, 영상 마지막의 `Feedback: reached`와 같은 실행의 Nav2 로그 `Goal succeeded`를 확인했다. [참고 프로젝트의 시연 구성](https://github.com/tngur0114/Robotics-202534102/blob/main/Project%232/README.md#72-수정-후-실험)

<details>
<summary>Gazebo 월드 전체와 RViz2 시작 화면</summary>

![custom_world 전경과 RViz2 실행 준비 화면](assets/gazebo_world_overview.png)

</details>

| 시연 | 영상 길이 | RViz2 주행 시간 표시 | Recoveries | 최종 Action |
| --- | --- | --- | --- | --- |
| 초기 위치 오류 복구 | 36.9초 | 13초 | 4회 | 성공 |
| 임시 장애물 복구 | 35.8초 | 14초 | 5회 | 성공 |

두 영상은 6절의 비교 실험과 별도로 녹화했다. 각 영상 링크 아래의 도착 화면은 해당 녹화의 마지막 프레임이다. 아래 표의 시각은 영상 재생 기준으로 실행 로그와 대조해 약 1초 단위로 정리했다. RViz2의 주행 시간은 목표가 실행된 동안의 시뮬레이션 시간이다.

위치 복구 영상의 RViz2 하단에는 Waypoint 선택 안내가 남아 있다. 이 시연은 단일 목표 액션 `NavigateToPose`로 실행했으며, 목표 도달은 `Feedback: reached`와 Nav2 로그의 `Goal succeeded`로 확인했다.

### 시연 1. 잘못된 초기 위치 복구

[위치 복구 영상 재생·다운로드](assets/position_recovery.webm)

![위치 복구 영상의 마지막 장면. Gazebo 로봇이 멈춰 있고 RViz2에 reached가 표시된다](assets/position_recovery_result.png)

| 영상 시각 | 화면과 로그에서 확인한 장면 |
| --- | --- |
| 00:00–00:06 | Gazebo 로봇과 RViz2의 지도·Costmap을 함께 표시한다. |
| 약 00:07 | 잘못된 초기 위치 `(3.2, -0.5)`가 적용된다. Gazebo의 로봇이 제자리에 있는 동안 RViz2의 추정 위치와 Costmap이 지도 오른쪽으로 이동한다. |
| 약 00:14 | 목표 `(0.6, -0.5)`를 전송한다. 로그에서 시작점이 지도 바깥이라는 계획 오류를 확인했고, AMCL 입자를 전역에 다시 분포시킨 뒤 3.14 rad 회전이 시작된다. |
| 00:19–00:21 | 회전 후 대기를 거친 뒤 경로 추종이 시작된다. 로봇은 같은 목표를 향해 이동한다. |
| 약 00:34 | RViz2의 `Feedback`이 `reached`로 바뀐다. 로그에서도 `Goal succeeded`가 확인된다. |

이 경우의 첫 실패는 시작점 오류 `203`이다. 실제 로봇은 월드 안에 있었지만, 계획기는 잘못 추정된 위치를 출발점으로 받았다. `SuspectStartPose`가 AMCL 초기화와 회전 관측을 실행하고, 비용 지도를 갱신한 뒤 보정된 시작점으로 같은 목표에 대한 경로를 다시 계산했다.

### 시연 2. 임시 장애물 제거 후 주행 재개

[장애물 복구 영상 재생·다운로드](assets/obstacle_recovery.webm)

![장애물 복구 영상의 마지막 장면. 임시 벽이 사라진 상태에서 RViz2에 reached가 표시된다](assets/obstacle_recovery_result.png)

| 영상 시각 | 화면과 로그에서 확인한 장면 |
| --- | --- |
| 약 00:07 | 목표 `(1.6, 1.0)`를 전송한다. RViz2에 경로가 표시되고 추종을 시작한다. |
| 약 00:09 | 로봇 주변에 만든 네 개의 임시 벽이 Gazebo에 보인다. RViz2의 Costmap에도 사각형 차단 영역이 나타나며 경로 계획이 실패한다. |
| 00:09–00:15 | 로그에서 `Wait`와 1.57 rad의 `Spin`을 확인한다. 로봇 주변이 막혀 있는 동안 대기와 회전 복구가 실행된다. |
| 00:15–00:17 | 시뮬레이션 시간 5초가 지난 뒤 벽을 제거한다. Costmap에서 차단이 해소되면서 같은 목표에 대한 경로 추종이 재개된다. |
| 00:29–00:31 | Nav2 로그가 `Goal succeeded`를 기록하고, 영상에서 정지한 로봇과 `reached`를 확인한다. |

위치는 유효한 상태였으므로 `PlanStillBlocked`가 장애물 복구를 선택했다. 벽을 제거한 뒤에도 직전 관측이 Costmap에 남아 잠시 계획이 실패했다. 이어진 갱신과 재계획에서 경로를 찾고 주행을 계속했다. 벽 제거는 실험 조건이며, 남아 있는 벽을 우회하는 실험은 별도의 조건이다.

## 8. 결과 해석과 한계

모의 검사에서 장애물 복구와 위치 복구가 서로 다른 조건으로 선택되는 것을 확인했다. 특히 203과 208의 첫 행동이 달라진다. 실제 복구 시간을 평가하려면 동일한 시작 위치와 목표, 장애물 배치에서 두 트리의 결과를 기록해야 한다.

203과 205는 시작점 이상에 대한 단서다. 잘못된 추정 위치가 지도 안의 빈 공간이면 계획이 성공할 수 있고, NavFn은 시작 위치가 벽에 걸친 경우에도 항상 205를 내지는 않는다. 또한 208은 실제 통로가 막혀도 발생한다. 이 설계는 208만으로 AMCL을 초기화하는 상황을 피하지만, 208만 반환되는 위치 오류를 자동으로 복구하는 범위에는 한계가 있다. 서비스 응답과 회전 완료 이후에도 AMCL 수렴은 지도와 스캔의 정합 및 실제 도착 위치로 판단한다. [NavFn 구현](https://api.nav2.org/nav2-jazzy/html/navfn__planner_8cpp_source.html)

강사 저장소의 원본 XML 세 파일과 제공된 원본의 Git 해시가 일치한다. 6절 결과는 Gazebo의 실행 로그와 위치 기록을 바탕으로 작성했다.

**수업 자료** · 강사 `Project02/README.md` 2~16줄과 94~135줄, `수업가이드.ipynb` 42번, 12월 6일 `로보틱스 AI 8-2.txt` 221~223줄과 245~263줄.

## 9. 제출 자료

| 항목 | 포함 파일 |
| --- | --- |
| 수정한 Behavior Tree | [nav_to.xml](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml) |
| 실제 시연 영상 | [위치 복구](assets/position_recovery.webm) · [임시 장애물 복구](assets/obstacle_recovery.webm) |
| 실제 화면 캡처 | [Groot2 MainTree](assets/groot2_main_tree.png) · [Gazebo 월드 전경](assets/gazebo_world_overview.png) · [Gazebo·RViz2 준비 화면](assets/gazebo_rviz_ready.png) |
| 시연 영상의 마지막 프레임 | [위치 복구 도착](assets/position_recovery_result.png) · [임시 장애물 복구 도착](assets/obstacle_recovery_result.png) |
| 실행에 필요한 파일 | [ROS 2 패키지·Launch·YAML·지도·월드·모델](colcon_ws/src) |

