# 로보틱스 AI 최종 프로젝트

202534003 김정민

ESP32에서 LiDAR로 장애물을 감지하고 직접 모터를 제어하는 것부터 시작하였다. Gazebo에서는 코너에 갇혔을 때 빠져나오는 방법과 좁은 통로를 지나가는 방법을 나누어 정리하였다. 실물 로봇은 바퀴의 엔코더와 LiDAR 데이터를 ROS 2로 보내도록 구성하였다.

| 항목 | 구현 | 검증 및 자료 |
| --- | --- | --- |
| [1번](#1-esp32-저수준-장애물-회피) | ESP32에서 LiDAR 거리로 장애물을 감지하고 모터를 직접 제어 | [실제 로봇 주행 영상](docs/videos/project1.mp4) |
| [2번](#2-lidar-장애물-회피와-custom_worldworld-매핑) | Gazebo에서 반복 경로를 감지하고 탈출하면서 SLAM 지도를 작성 | [맵핑 영상](docs/videos/2_feedback%20auto.webm) · [검증 기록](docs/item2_validation.md) |
| [3번](#3-narrow-world-주행) | 좁은 입구에서 로봇의 크기와 주행 설정 비교 | [주행 설정](final_project_nav/colcon_ws/src/final_project/config/narrow_gate_footprint.yaml) |
| [4번](#4-behavior-tree를-이용한-위치-복구) | 초기 위치 오류와 장애물 발생 시 복구 | [복구 트리](final_project_nav/colcon_ws/src/final_project/behavior_trees/nav_to.xml) |
| [5번](#5-실제-로봇-맵핑과-자율주행) | ESP32 센서와 ROS 2를 연결해 SLAM 맵핑과 Nav2 자율주행을 준비 | [가상 센서 검증 및 실기 점검 항목](docs/item5_implementation_report.md) |

[발표 자료 PDF](docs/obstacle_avoidance.pdf)

## 1. ESP32 저수준 장애물 회피

[최종 Arduino 코드](../project1/project_code/project1_demo6/project1_demo6.ino) · [실제 주행 영상 MP4 · 약 21초](docs/videos/project1.mp4)

| 출발 · 약 2초 | 장애물 앞에서 회전 · 약 9초 | 회피 후 주행 · 약 17초 |
| :---: | :---: | :---: |
| ![출발](docs/images/robot_start.jpg) | ![장애물 부근](docs/images/robot_turn.jpg) | ![방향을 바꾼 뒤 주행](docs/images/robot_later.jpg) |

### 센서 값에서 바퀴 동작까지

ESP32는 UART로 들어오는 47바이트 패킷의 헤더와 CRC를 검사한 뒤 12개 측정점의 각도와 거리를 구한다. 실제 로봇의 센서 장착 방향을 기준으로 앞 180°, 왼쪽 90°, 오른쪽 270°, 뒤 0°를 사용한다. 각 방향의 ±35°를 세 구간으로 나누고 세 곳 모두에 유효한 측정값이 있어야 해당 방향의 최솟값을 사용한다.

| 상태 | 판단과 동작 |
| --- | --- |
| `STOPPED` 정지 | 정지 상태에서 새로 시작한 한 바퀴의 스캔을 기다린다. 전방 정보가 부족하면 계속 기다린다. |
| `FORWARD` 전진 | 앞이 450 mm보다 멀면 출발한다. 전진 중 앞이 350 mm 이내로 들어오면 즉시 멈춘다. |
| `TURNING` 회전 | 전체 최단 거리와 회전할 쪽의 거리가 모두 220 mm를 넘어야 한다. 양쪽이 가능하고 거리 차가 100 mm를 넘으면 넓은 쪽을 고른다. 차이가 작으면 이전 방향을 유지한다. 350 ms가 지나거나 220 mm 이내에서 물체를 감지하면 멈춘다. |
| `REVERSING` 후진 | 전진과 회전이 어려우면서 뒤가 450 mm보다 멀면 최대 400 ms 후진한다. 뒤가 350 mm 이내이면 바로 멈춘다. 다음 스캔에서 회전할 수 있으면 회전을 우선한다. |

**출발과 정지 기준을 100 mm 다르게 둔 이유**는 경계에서 작은 거리 변화로 출발과 정지를 반복하는 현상을 줄이기 위해서다. 유효 패킷이 150 ms 이상 끊기거나 스캔이 400 ms 이상 지연돼도 정지한다. 출발 시 160 ms 동안 PWM 200을 적용한 뒤 전진 160, 회전 175, 후진 150으로 바꾼다.

<details>
<summary>알고리즘 그림 두 장 보기</summary>

![LiDAR 패킷 처리와 모터 제어 의사코드](docs/images/pseudocode_algorithm_1.png)
![스캔 완료 후 진행 방향을 선택하는 의사코드](docs/images/pseudocode_algorithm_2.png)

</details>

실물 시연에는 ESP32용 Arduino 보드 패키지와 원래 로봇의 모터 드라이버, 2D LiDAR가 필요하다. Arduino IDE에서 `project1_demo6.ino`를 연다. 핀 배열과 센서 방향은 해당 실물 로봇 기준이다.

## 2. LiDAR 장애물 회피와 custom_world.world 매핑

개선 제어기는 LiDAR `/scan`과 오도메트리 `/odom`으로 `/cmd_vel`을 계산한다. SLAM Toolbox는 Gazebo에서 받은 스캔과 좌표 변환으로 지도를 만들고, RViz2에서 `/map`을 확인한다. 지도 관측 면적은 로그에 기록하며 주행 판단에는 스캔과 오도메트리를 사용한다.

### 비교한 코드

| 버전 | 구현 내용 |
| --- | --- |
| [수업 실습 `3_LiDAR/simple_escape.py`](../2026.11.28/3_LiDAR/3_LiDAR/simple_escape.py#L48) | 스캔 콜백에서 전방 거리를 검사한다. 같은 기준 위치에서 두 번 회전한 뒤 다시 막히면 후진과 150° 회전을 시도한다. |
| [기존 시연 `simple_escape.py`](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape.py#L99) | 기존 알고리즘을 `avoid()`, `turn()`, `escape()`로 나누고, 시연용 출발·정지 서비스와 지도 면적 로그를 붙였다. 회피 횟수와 회전 각도 기준을 유지해 개선 주행의 비교 대상으로 쓸 수 있다. |
| [최종 시연 `simple_escape_fixed.py`](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py) | 반복 방문과 정체 감지, 후보 방향 평가, 회전 후 이동 검증을 추가했다. 단독 실행 개선안의 핵심 로직을 가져와 통합 시연용 ROS 시각, 출발·정지 서비스, 발행자 충돌 검사와 로그를 연결했다. |

### 기존 코드에서 실패한 지점과 설계 변경

**1. 짧은 거리의 회전 카운터만으로는 반복 경로를 감지하기 어려웠다.** 기존 `avoid()`는 전방이 다시 막힐 때 현재 위치가 첫 회피 기준점에서 **0.10 m 이상** 떨어져 있으면 회전 횟수를 0으로 초기화한다. 왼쪽 상단 모서리와 보라색 가로 장애물 사이를 오가는 주행에서는 회피 사이에 그만큼 이동할 수 있다. 이전 영상에서는 초반에 지도가 늘었지만, 이 구간을 여러 번 지난 뒤부터 관측 면적이 거의 늘지 않았다. [기존 회전 카운터](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape.py#L126) · [개선 전 영상](docs/videos/2_Local%20minima.webm)

개선본의 `odom_cb()`는 직전 위치 표본에서 **0.22 m 이상** 이동했을 때 새 표본을 기록한다. `cell()`로 좌표를 **0.45 m 격자**에 대응시키고 셀이 바뀔 때만 방문 횟수를 센다. 한 셀을 **3회 이상** 방문하거나, 최근 최대 24개 셀 방문 중 **10개 이상**의 기록이 있고 재방문 비율이 **75% 이상**이면 `loop_pending`을 설정한다. `tick()`은 이전 탈출 시점에서 7초 이상 지났을 때 이 표시를 처리한다. 최근 약 8초 동안 기록한 위치가 현재 위치에서 모두 0.18 m 미만이면 별도로 정체를 판정한다. 근거리 회전 카운터도 유지하되, 기준점 초기화 거리는 0.18 m로 바꿨다. [격자 변환](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L22) · [방문 이력 갱신](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L141) · [정체와 반복 방문 분기](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L321)

**2. 고정 인덱스와 고정 회전각을 스캔 기반 후보 평가로 바꿨다.** 기존 코드는 0°에서 시작하는 360개 표본을 전제로 전방의 좌우 거리 평균을 비교한다. 회전 방향이 정해지면 일반 회피는 **30°**, 탈출 회전은 **150°**를 사용해서, 그 방향의 다음 구간을 이전에 몇 번 방문했는지 반영하지 못했다. [기존 스캔 처리](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape.py#L99) · [기존 탈출 회전](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape.py#L156)

개선본의 `sector()`는 `angle_min + i × angle_increment`로 표본 각도를 계산한다. 전후방 구간의 유효 표본이 80% 미만이면 거리 0으로 처리한다. `choose_heading()`은 **15° 간격**으로 방향을 평가하고, 후보 주변 ±25°의 최솟값이 **0.38 m 미만**이면 제외한다. 후보 방향의 0.45·0.80·1.20 m 앞에서 여유 거리 안에 드는 셀의 방문 횟수 `n`을 읽고, `1/(1+n)`의 평균을 방문 점수로 사용한다. 탈출 때에는 이 점수의 가중치를 **2.3**, 일반 회피 때에는 **0.7**로 적용한다. 예를 들어 다른 조건이 같으면 방문 이력이 없는 셀이 네 번 방문한 셀보다 높은 점수를 받는다. [스캔 구간 계산](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L165) · [후보 방향 점수](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L188)

**3. 탈출 성공을 회전 완료에서 실제 이동으로 바꿨다.** 기존 `escape()`는 후진을 마치면 `TURN`으로 넘기고, `turn()`은 목표 yaw에 닿는 시점에 `MOVE`로 돌아간다. 개선본은 후진, 회전, 전진을 각각 처리한다. 이 구분으로 각 단계의 중단 조건과 이동 성공을 로그에서 따로 확인할 수 있다. [기존 회전 완료 처리](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape.py#L146)

| 개선 코드의 동작 | 전이 및 종료 조건 |
| --- | --- |
| 일반 회피 | `MOVE`에서 전방 ±30°의 최솟값이 0.30 m를 넘으면 전진한다. 전방이 막히고 후보가 있으면 `TURN`에서 회전한다. 목표 yaw 오차가 0.07 rad 이내면 `MOVE`로 돌아간다. |
| [탈출 후진](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L253) | `ESCAPE_BACK`에서 후방이 0.32 m보다 넓고 진입점에서 0.16 m 미만 떨어졌을 때 최대 1.4초 동안 0.10 m/s로 후진한다. 조건을 벗어나면 회전 후보를 평가한다. 후보가 없으면 1~3회째에는 120° 회전을 시도하고, 4회째에는 정지한다. |
| [탈출 회전](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L273) | `ESCAPE_TURN`은 목표 yaw 오차가 0.07 rad 이내가 될 때까지 회전하고, 그 위치를 `commit_origin`으로 저장한다. 일반 회전과 탈출 회전은 모두 15초를 넘기면 `STOP`으로 간다. |
| [탈출 전진](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L290) | `ESCAPE_FORWARD`는 전방 여유가 있는 동안 0.14 m/s로 전진한다. `commit_origin`에서 0.75 m 이동하면 `MOVE`로 복귀한다. 전방이 다시 막히거나 12초를 넘기면 `ESCAPE_BACK`부터 재시도하고, 네 번째 시도도 실패하면 `STOP`으로 간다. |

**4. 단독 실행 코드를 통합 시연에 연결했다.** 시뮬레이션에서는 `now()`에서 ROS 시각을 읽고, launch가 `use_sim_time=True`를 전달해 Gazebo의 시뮬레이션 시간으로 판단한다. `set_driving()`에 출발·정지 서비스를 연결했다. 센서 데이터가 없거나 마지막 수신이 0.8초를 넘으면 0속도 명령을 보내고, `/cmd_vel` 발행자가 둘 이상이면 개선 제어기가 주행을 비활성화하고 명령 발행을 중단한다. `mapping.launch.py`는 개선용 `fixed`와 비교용 `baseline` 중 한 실행 항목만 선택한다. [통합 제어 초기화](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L28) · [주행 서비스](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L82) · [launch 선택](final_project_nav/colcon_ws/src/final_project/launch/mapping.launch.py#L33)

### Gazebo 시연 결과

2026년 12월 13일 개선 시연 로그에서 탈출을 **6회** 시작했고, 그중 **5회**는 0.75 m 이동을 확인한 뒤 정상 주행으로 복귀했다. 마지막 시도는 회전 중 실행이 종료돼 완료 여부가 **미검증**이다. 지도 관측 면적은 출발 전 **1.83 m²**에서 마지막 로그 **20.07 m²**까지 증가했다. 이전 영상의 마지막 기록은 **18.20 m²**였고 두 주행의 종료 시점은 달랐다. [개선 후 영상](docs/videos/2_feedback%20auto.webm) · [검증 기록](docs/item2_validation.md)

개선 후 영상 **약 05:03**의 후진은 `repeated odometry cells`가 원인이었다. 코드가 전방 거리 분기 전에 반복 방문을 검사하기 때문에 벽을 따라 움직이는 중에도 탈출을 시작할 수 있다. 해당 시도는 시뮬레이션 시각 **301.40초**에 후진에 들어갔고, **302.80초**에 회전, **304.70초**에 전진, **310.31초**에 정상 주행으로 복귀했다. 로그는 격자 반복을 기록하지만 두 세부 조건 중 어느 쪽이 먼저 충족됐는지는 남기지 않는다. [분기 순서](final_project_nav/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L321) · [시연 로그 요약](docs/item2_validation.md#녹화-약-0503의-후진)

### 터미널 실행 방법

기존 시연 PC는 Ubuntu 22.04와 ROS 2 Humble을 사용했다. 시연 스크립트는 기존 Bubblewrap Jazzy 환경을 불러오고 Gazebo Harmonic, SLAM Toolbox, RViz2를 함께 띄운다. 기본 ROS 도메인은 `82`, Gazebo 파티션은 `item2-82`, 속도 메시지는 `TwistStamped`다.

이전 시뮬레이션이 열려 있다면 그 실행 터미널에서 **Ctrl+C**로 먼저 종료한다. 저장소 루트에서 아래를 실행하면 정지 상태에서 지도가 준비된다.

```bash
cd final_project
bash final_project_nav/scripts/mapping.sh prepare 2>&1 | tee ~/item2-fixed.log
```

두 번째 터미널에서도 저장소 루트에서 시작해 토픽을 확인한다. `/cmd_vel`에는 개선 노드 발행자 하나와 `/sim_bridge` 구독자가 있어야 한다. `/scan`, `/odom`, `/clock`, `/map`도 확인한다.

```bash
cd final_project
bash final_project_nav/scripts/mapping.sh inspect
```

비교할 때는 각 실행을 완전히 끝내고 새로 시작한다. 기존 버전은 `prepare controller:=baseline`을 사용한다. 양쪽 모두 기본 위치 `(2.17, 0.65)`, yaw `0.0`에서 시작하며 아래 `start` 명령을 공유한다. 지도는 매 실행에서 새로 작성한다.

두 번째 터미널에서 주행을 시작한다.

```bash
bash final_project_nav/scripts/mapping.sh start
```

주행을 멈춘 뒤 기존 지도와 다른 이름으로 저장한다.

```bash
bash final_project_nav/scripts/mapping.sh stop
bash final_project_nav/scripts/mapping.sh save item2_fixed_map
```

첫 번째 터미널의 **Ctrl+C**로 시뮬레이션을 종료한다.

<details>
<summary>ROS 2 Jazzy가 이미 설치된 다른 PC에서 실행</summary>

`turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `slam_toolbox`, `nav2_map_server`, `rviz2` 및 Colcon이 필요하다. Jazzy를 source한 뒤 `final_project` 폴더에서 위와 같은 실행 스크립트를 사용한다. 기존 `test_simple_escape.py`는 비교용 제어기의 테스트다.

</details>

## 3. Narrow World 주행

북쪽 입구의 폭은 약 31 cm이다. 처음 설정대로 로봇을 반지름 15 cm인 원으로 계산하면 지름이 30 cm가 된다. 정중앙으로 들어가더라도 양쪽에 5 mm씩밖에 남지 않는다. 실제 Burger의 폭은 18 cm 정도이므로 로봇을 어떤 모양으로 표시하는지에 따라 같은 통로에서도 경로를 따라갈 수 있는 범위가 달라진다.

[기본 설정](final_project_nav/colcon_ws/src/final_project/config/narrow_baseline.yaml)과 [통로 주행 설정](final_project_nav/colcon_ws/src/final_project/config/narrow_gate_footprint.yaml)을 비교하였다. 변경한 설정에서는 본체와 바퀴를 포함한 직사각형으로 로봇의 외곽을 표시하였다. 앞쪽은 기준점에서 4.1 cm, 뒤쪽은 10.5 cm이고 좌우로는 각각 9 cm이다.

| 항목 | 변경 전 | 변경 후 |
| --- | --- | --- |
| 로봇 크기 | 반지름 15 cm | 폭 18 cm, 길이 14.6 cm, 여유 0.5 cm |
| Local Costmap 한 칸의 크기 | 5 cm | 2.5 cm |
| 벽 주변에 비용을 주는 거리 (Local / Global) | 70 / 70 cm | 35 / 55 cm |
| MPPI 경로 정렬 / 경로 추종 가중치 | 14 / 5 | 10 / 7 |
| 진행 여부를 판단하는 기준 | 10초 동안 50 cm | 15초 동안 15 cm |

입구 앞에서 방향을 조금씩 맞추는 동안에는 이동 거리가 짧다. 이때 기존 기준을 그대로 적용하면 움직이고 있어도 주행에 실패했다고 판단할 수 있다. 그래서 진행 여부를 판단하는 거리를 줄이고 시간은 늘렸다. MPPI에서도 회전할 때 바퀴나 차체의 모서리가 벽에 닿는지 확인하도록 `consider_footprint`를 켰다.

### 실행 방법

Ubuntu 24.04와 ROS 2 Jazzy에서 실행한다. 저장소의 `final_project/final_project_nav` 폴더에서 한 번 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
(cd colcon_ws && colcon build --symlink-install --packages-select final_project)
```

같은 폴더에서 터미널을 세 개 열고 아래 명령을 한 줄씩 따로 실행한다.

```bash
# 터미널 1
bash scripts/run_narrow_navigation gazebo
# 터미널 2
bash scripts/run_narrow_navigation rviz
# 터미널 3
bash scripts/run_narrow_navigation nav2 --gate-footprint
```

RViz의 `2D Pose Estimate`로 중앙 (0, 0)에서 +X 방향을 지정한다. `Nav2 Goal`로 각 방 안을 한 곳씩 선택하고 도착한 뒤 다음 목표를 지정한다. 북쪽 입구만 비교할 때는 (5.58, 0.01)을 목표로 잡고, 세 터미널을 종료하고 Gazebo와 RViz를 다시 실행한다. 터미널 3에서는 `bash scripts/run_narrow_navigation nav2 --baseline`으로 실행하여 같은 위치에서 다시 시작한다.

[실행 스크립트](final_project_nav/scripts/run_narrow_navigation) · [Gazebo 실행](final_project_nav/colcon_ws/src/final_project/launch/narrow_gazebo.launch.py) · [Nav2 실행](final_project_nav/colcon_ws/src/final_project/launch/nav_bringup_narrow.launch.py) · [지도](final_project_nav/colcon_ws/src/final_project/maps/narrow_map.yaml) · [참고 주행 영상](https://github.com/tngur0114/Robotics-202534102/blob/41d1f7663885c0422c31268a0ce81468d7a7d83c/Project%233%28Final_project%29/docs/videos/narrow_world_1min.mp4)

## 4. Behavior Tree를 이용한 위치 복구

초기 위치를 벽 안쪽으로 잘못 지정한 경우에는 장애물 정보를 지워도 로봇의 위치가 그대로이기 때문에 다시 경로를 구하지 못할 수 있다. 이 경우를 처리하기 위해 시작점이 지도 밖에 있는 경우(203)와 장애물 위에 있는 경우(205)를 복구 조건에 포함하였다.

[단일 목표 주행 코드](final_project_nav/colcon_ws/src/final_project/behavior_trees/nav_to.xml)에서 `RecoveryActions`는 비용 지도 초기화, 회전, 대기, 위치 재추정, 후진을 순서대로 시도한다. 하나가 성공하면 주행을 다시 시도한다. 따라서 203이나 205가 발생하더라도 바로 위치를 초기화하는 것은 아니다.

위치 재추정 단계인 `RelocalizationRecovery`까지 오면 아래와 같이 동작한다.

1. AMCL의 위치 후보를 지도 전체에 다시 분포시킨다.
2. 로봇을 약 180° 회전시켜 주변을 다시 측정하고 2초간 기다린다.
3. 지역과 전역 Costmap을 초기화하고 처음 지정한 목표까지 경로를 다시 계산한다.

3번의 Nav2 명령을 실행하면 단일 목표에는 `nav_to.xml`, 여러 경유지에는 [nav_thru.xml](final_project_nav/colcon_ws/src/final_project/behavior_trees/nav_thru.xml)이 적용된다. 초기 위치를 잘못 지정했을 때와 주행 중 장애물이 생겼을 때를 따로 비교한다. 복구 동작이 끝난 뒤에도 처음 지정한 목표까지 도착했는지 확인해야 한다.

```bash
# 같은 ROS 도메인을 사용하는 별도 터미널
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=83
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 lifecycle get /bt_navigator
```

[초기 위치 오류 영상](https://github.com/tngur0114/Robotics-202534102/blob/41d1f7663885c0422c31268a0ce81468d7a7d83c/Project%233%28Final_project%29/docs/videos/Final_success_initial_pose.mp4) · [장애물 추가 영상](https://github.com/tngur0114/Robotics-202534102/blob/41d1f7663885c0422c31268a0ce81468d7a7d83c/Project%233%28Final_project%29/docs/videos/Final_success_Auto_driving.mp4) · [기존 Project02에서 구현한 복구 방식](../Project02/README.md)

3·4번은 [tngur0114의 Final Project](https://github.com/tngur0114/Robotics-202534102/tree/41d1f7663885c0422c31268a0ce81468d7a7d83c/Project%233%28Final_project%29)를 참고하여 현재 패키지에 맞게 경로와 실행 파일을 수정하였다. 위 세 영상은 해당 저장소의 시연 영상이다. 여기서는 기존 매핑과 실물 주행 설정을 그대로 사용할 수 있도록 좁은 통로용 지도, 브리지, RViz 설정을 따로 두었다.

## 5. 실제 로봇 맵핑과 자율주행

ESP32에서 양쪽 바퀴의 회전량과 LiDAR 스캔을 읽어 micro-ROS Agent로 전달한다. PC는 엔코더로 로봇의 움직임을 계산하고, 그 결과와 스캔을 사용해 지도를 작성하거나 저장된 지도에서 위치를 추정한다. 구현 파일, 검증 결과, 실기에서 확인할 항목은 [5번 구현 보고서](docs/item5_implementation_report.md)에 정리했다.

| 신호 | 형식 | 데이터 흐름 |
|---|---|---|
| `/wheel_ticks` | `std_msgs/msg/Int32MultiArray` | MCU → PC. 동일 시점의 누적 카운트 `[left, right]`. 전진이 양수 |
| `/scan` | `sensor_msgs/msg/LaserScan` | MCU → SLAM Toolbox, AMCL, Costmap, Collision Monitor. `base_scan` 기준 거리(m) |
| `/odom` | `nav_msgs/msg/Odometry` | 엔코더 노드 → Nav2. `odom` 기준 위치 및 `base_footprint` 기준 속도 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 매핑 시 Teleop → MCU. 자율주행 시 Controller/Behavior → Smoother → Collision Monitor → MCU |

`odom_dynamic_tf.py`는 좌우 카운트의 차이에 `2π × wheel_radius / ticks_per_rev`를 곱해 각 바퀴의 이동거리를 구한다. `ds = (s_right + s_left) / 2`는 전진 거리이고, `dyaw = (s_right - s_left) / wheel_separation`은 회전량이다. 이동 구간의 중간 방향 `yaw + dyaw/2`로 x·y를 갱신하고 같은 위치와 시각을 `/odom`과 TF에 사용한다. `/wheel_ticks`에 Header가 없으므로 PC 수신 시각을 쓴다.

```text
map → odom → base_footprint → base_link → base_scan, wheel_*_link
```

맵핑 중에는 SLAM Toolbox가 지도와 `map → odom`을 발행한다. 자율주행 중에는 Map Server가 저장 지도를 열고 AMCL이 스캔과 지도를 비교해 `map → odom`을 발행한다. `odom → base_footprint`은 엔코더 노드가, 그 아래 고정 TF는 PCB URDF를 읽는 `robot_state_publisher`가 담당한다. 실기 런치는 시스템 시간을 사용한다.

### ESP32와 RTOS 태스크

[ESP32 통합 펌웨어](final_project_nav/firmware/esp32/main/main.cpp)는 12월 12일 실습의 UDP 초기화, GPIO/LEDC 모터 제어, 좌측 엔코더 x4 디코딩, 47바이트 UART 프레임을 확장했다. 같은 GPIO 규격의 좌우 엔코더를 각각 읽으며 실제 1회전의 카운트로 환산 비율을 정한다. [스캔 조립 코드](final_project_nav/firmware/esp32/main/lidar_scan.cpp)는 CRC에 통과한 거리들을 회전마다 360개 각도 칸에 넣는다. 비어 있는 칸은 NaN이다.

| 태스크 | 함수와 역할 | 초기 주기 |
|---|---|---|
| Motor | `motor_task`가 `cmd_vel_callback`에서 넘긴 명령을 읽고 PWM을 설정한다. 명령이 350 ms를 넘기거나 연결·센서 상태가 오래되면 PWM을 0으로 내린다. | 20 ms |
| Encoder | `encoder_isr`가 각 엔코더의 A/B 변화를 센다. `encoder_task`가 좌우 카운트를 한 번에 복사해 최근 값 큐에 넣는다. | 25 ms |
| LiDAR | `lidar_task`가 UART 데이터를 읽고 완성된 스캔을 큐에 넘긴다. | 센서 회전 주기 |
| micro-ROS | `micro_ros_task`가 Agent 연결과 재연결, 시각 동기화, `/cmd_vel` 수신과 센서 발행을 담당한다. | 연속 |

### 설치와 실측 설정

ROS 2 Jazzy, `colcon`, Nav2, SLAM Toolbox, RViz2, `teleop_twist_keyboard` 및 Jazzy micro-ROS Agent가 필요하다. 펌웨어는 ESP32용 ESP-IDF 5.5.5와 micro-ROS ESP-IDF component 24.0.0에 맞췄다. Ubuntu 24.04의 Jazzy 셸에서 저장소 루트를 기준으로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
RN="$PWD/final_project/final_project_nav"
WS="$RN/colcon_ws"
PKG="$WS/src/final_project"
ASSETS="$HOME/.ros/final_project"
cd "$WS"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select final_project
source install/setup.bash

mkdir -p "$ASSETS"/{map,behavior_trees,rviz}
cp "$WS/rviz/hardware_config.rviz" "$ASSETS/rviz/"
cp -n "$PKG/config/odom_params.yaml" "$ASSETS/"
cp -n "$PKG/config/nav2_params.yaml" "$ASSETS/"
```

`$ASSETS/odom_params.yaml`의 `wheel_radius`, `wheel_separation`, `ticks_per_rev`, `max_tick_rate`를 실측값으로 채운다. 반지름은 전진 거리로, 유효 좌우 간격은 제자리 회전 오차로 보정한다. 바퀴를 1회전시켜 감속비·x4 디코딩이 반영된 카운트를 재고, 정상 최고속도에서 수신 지터를 감안해 최대 카운트율을 정한다. 전진이 양수가 되도록 MCU에서 부호를 설정한 경우 PC의 `left_sign`과 `right_sign`은 `1`을 유지한다.

**엔코더 설정 확인** · 예시 반지름 0.0325 m와 8,332 tick/회전으로 계산하면 0.10 m/s에서 약 4,080 tick/s가 필요하다. 예시 상한 2,000 tick/s를 그대로 적용하면 정상 이동도 카운트 이상으로 처리될 수 있다. 측정한 카운트율과 지터로 상한을 정하고 저속에서 `/wheel_ticks`와 `/odom`을 비교한다.

`$ASSETS/nav2_params.yaml`의 local·global costmap에 동일한 `footprint`를 넣는다. `base_footprint` 원점을 기준으로 외곽 좌표를 미터 단위로 재고, 바퀴를 포함해 둘레 순서대로 `"[[x1,y1],[x2,y2],[x3,y3],[x4,y4]]"` 형식으로 작성한다. Local costmap은 `odom`의 이동 창에서 가까운 장애물을 추적하고 global costmap은 `map`의 저장 지도와 실시간 스캔을 합친다. MPPI와 Smoother의 전진 `0.10 m/s`, 후진 `0.05 m/s`, 회전 `0.5 rad/s`는 초기 시험 상한이다. 실제 속도와 정지거리는 PWM 교정 후 측정한다.

ESP-IDF 환경만 활성화한 터미널에서 펌웨어를 설정하고 빌드한다. micro-ROS 빌드 도구는 ESP-IDF의 Python 가상 환경에 설치한다.

```bash
cd "$RN/firmware/esp32"
python -m pip install catkin_pkg colcon-common-extensions lark 'empy<4'
idf.py set-target esp32
idf.py menuconfig
idf.py build
```

`menuconfig`에서 `micro-ROS Settings`에 로컬 Wi-Fi 및 Agent 주소를 입력하고 `Final Project 5 hardware`에 동일한 ROS Domain ID, 양쪽 엔코더 A/B GPIO·부호, LiDAR 패킷 규격·RX·거리 범위를 설정한다. 부호는 PWM을 비활성화한 채 바퀴를 전진 방향으로 돌려 결정할 수 있다. 기존 실습의 왼쪽 엔코더 `18/13`과 LiDAR RX `16`도 현장에서 배선과 비교한다. PWM 활성화와 duty 상한은 바퀴를 띄운 상태에서 배선과 정지를 확인할 때 설정한다. `sdkconfig`에는 로컬 접속정보가 있으므로 개인 장비에 보관한다. 업로드할 ESP32 포트를 확인한 후 현장에서 `idf.py -p "$PORT" flash monitor`를 실행한다.

### 실기 매핑, 지도 복사, 자율주행

모든 ROS 터미널에서 Jazzy와 워크스페이스를 source하고 MCU와 같은 `ROS_DOMAIN_ID`를 사용한다. 먼저 별도 터미널에서 Agent를 실행한다.

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

바퀴를 들어 올려 좌우 카운트 방향을 확인하고 `ros2 topic hz /wheel_ticks`, `ros2 topic hz /scan`으로 수신을 검사한다. RViz에서 로봇 정면의 물체가 올바른 방향에 표시되는지 확인한다. 저속 시험에서 명령 중단, Agent 단절, LiDAR 입력 상실에 따른 정지를 각각 확인한 뒤 지면 주행으로 진행한다. 정지 조건이 동작하지 않으면 전원을 차단하고 원인을 확인한다.

```bash
cd "$WS"
ros2 launch final_project hardware_mapping.launch.py \
  odom_params:="$ASSETS/odom_params.yaml" rviz:=true

# 별도 터미널에서 저속 수동 주행
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.05 -p turn:=0.3

# 맵핑 후 실기 지도 저장
mkdir -p "$WS/map"
ros2 run nav2_map_server map_saver_cli -f "$WS/map/final_map" --fmt pgm
cp "$WS/map/final_map.yaml" "$WS/map/final_map.pgm" "$ASSETS/map/"
```

`final_map.yaml`의 `image`를 같은 폴더에 놓인 `final_map.pgm`으로 지정한다. 수동 주행과 매핑 런치를 종료하고 모터 정지를 확인한다. 저장소의 [Project02 단일 목표 복구 트리](../Project02/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml)를 사용할 경우 아래처럼 복사한다. 실기에서의 복구 성능은 따로 확인해야 한다.

```bash
cp "$RN/../../Project02/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml" "$ASSETS/behavior_trees/"
ros2 launch final_project full_navigation.launch.py \
  odom_params:="$ASSETS/odom_params.yaml" params_file:="$ASSETS/nav2_params.yaml"
```

Nav2 기본 BT로 시험하려면 복사 명령을 건너뛰고 마지막 명령에 `use_custom_bt:=false`를 추가한다. 런치는 지도, 지도 이미지, 측정값, BT, RViz 설정을 검사한 후 시작한다. RViz의 `2D Pose Estimate`로 실제 위치와 방향을 설정하고 스캔과 지도가 겹치는지 확인한다. 가까운 목표를 `Nav2 Goal`로 지정해 도착과 정지를 검증한다.

실물 로봇으로 지도를 작성하고 목표까지 주행하는 과정은 아직 확인하지 못하였다.
