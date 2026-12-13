# 로보틱스 AI 최종 프로젝트 1·2번 | LiDAR 장애물 회피와 지도 작성

1번에서는 ESP32가 LiDAR 측정값으로 바퀴를 제어한다. 2번에서는 Gazebo의 `custom_world.world`에서 반복 경로를 감지하고 탈출을 시도하며, SLAM Toolbox로 지도를 작성한다.

[발표 자료 PDF](docs/obstacle_avoidance.pdf) · [1번 주행 영상](docs/videos/project1.mp4) · [2번 매핑 영상](docs/videos/2_feedback%20auto.webm) · [과제 안내](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Final_Project)

## 1. ESP32 저수준 장애물 회피

[최종 Arduino 코드](robot_navigation/firmware/project1_demo6/project1_demo6.ino) · [실제 주행 영상 MP4 · 약 21초](docs/videos/project1.mp4)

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
| [수업 원본 `3_LiDAR/simple_escape.py`](../2026.11.28/3_LiDAR/3_LiDAR/simple_escape.py#L47) | 스캔 콜백에서 전방 거리를 검사한다. 같은 기준 위치에서 두 번 회전한 뒤 다시 막히면 후진과 150° 회전을 시도한다. |
| [기존 시연 `simple_escape.py`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py#L93) | 기존 알고리즘을 `avoid()`, `turn()`, `escape()`로 나누고, 시연용 출발·정지 서비스와 지도 면적 로그를 붙였다. 회피 횟수와 회전 각도 기준을 유지해 개선 주행의 비교 대상으로 쓸 수 있다. |
| [최종 시연 `simple_escape_fixed.py`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py) | 반복 방문과 정체 감지, 후보 방향 평가, 회전 후 이동 검증을 추가했다. 단독 실행 개선안의 핵심 로직을 가져와 통합 시연용 ROS 시각, 출발·정지 서비스, 발행자 충돌 검사와 로그를 연결했다. |

### 기존 코드에서 실패한 지점과 설계 변경

**1. 짧은 거리의 회전 카운터만으로는 반복 경로를 감지하기 어려웠다.** 기존 `avoid()`는 전방이 다시 막힐 때 현재 위치가 첫 회피 기준점에서 **0.10 m 이상** 떨어져 있으면 회전 횟수를 0으로 초기화한다. 왼쪽 상단 모서리와 보라색 가로 장애물 사이를 오가는 주행에서는 회피 사이에 그만큼 이동할 수 있다. 이전 영상에서는 초반에 지도가 늘었지만, 이 구간을 여러 번 지난 뒤부터 관측 면적이 거의 늘지 않았다. [기존 회전 카운터](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py#L118) · [개선 전 영상](docs/videos/2_Local%20minima.webm)

개선본의 `odom_cb()`는 직전 위치 표본에서 **0.22 m 이상** 이동했을 때 새 표본을 기록한다. `cell()`로 좌표를 **0.45 m 격자**에 대응시키고 셀이 바뀔 때만 방문 횟수를 센다. 한 셀을 **3회 이상** 방문하거나, 최근 최대 24개 셀 방문 중 **10개 이상**의 기록이 있고 재방문 비율이 **75% 이상**이면 `loop_pending`을 설정한다. `tick()`은 이전 탈출 시점에서 7초 이상 지났을 때 이 표시를 처리한다. 최근 약 8초 동안 기록한 위치가 현재 위치에서 모두 0.18 m 미만이면 별도로 정체를 판정한다. 근거리 회전 카운터도 유지하되, 기준점 초기화 거리는 0.18 m로 바꿨다. [격자 변환](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L22) · [방문 이력 갱신](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L137) · [정체와 반복 방문 분기](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L302)

**2. 고정 인덱스와 고정 회전각을 스캔 기반 후보 평가로 바꿨다.** 기존 코드는 0°에서 시작하는 360개 표본을 전제로 전방의 좌우 거리 평균을 비교한다. 회전 방향이 정해지면 일반 회피는 **30°**, 탈출 회전은 **150°**를 사용해서, 그 방향의 다음 구간을 이전에 몇 번 방문했는지 반영하지 못했다. [기존 스캔 처리](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py#L93) · [기존 탈출 회전](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py#L146)

개선본의 `sector()`는 `angle_min + i × angle_increment`로 표본 각도를 계산한다. 전후방 구간의 유효 표본이 80% 미만이면 거리 0으로 처리한다. `choose_heading()`은 **15° 간격**으로 방향을 평가하고, 후보 주변 ±25°의 최솟값이 **0.38 m 미만**이면 제외한다. 후보 방향의 0.45·0.80·1.20 m 앞에서 여유 거리 안에 드는 셀의 방문 횟수 `n`을 읽고, `1/(1+n)`의 평균을 방문 점수로 사용한다. 탈출 때에는 이 점수의 가중치를 **2.3**, 일반 회피 때에는 **0.7**로 적용한다. 예를 들어 다른 조건이 같으면 방문 이력이 없는 셀이 네 번 방문한 셀보다 높은 점수를 받는다. [스캔 구간 계산](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L158) · [후보 방향 점수](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L176)

**3. 탈출 성공을 회전 완료에서 실제 이동으로 바꿨다.** 기존 `escape()`는 후진을 마치면 `TURN`으로 넘기고, `turn()`은 목표 yaw에 닿는 시점에 `MOVE`로 돌아간다. 개선본은 후진, 회전, 전진을 각각 처리한다. 이 구분으로 각 단계의 중단 조건과 이동 성공을 로그에서 따로 확인할 수 있다. [기존 회전 완료 처리](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py#L137)

| 개선 코드의 동작 | 전이 및 종료 조건 |
| --- | --- |
| 일반 회피 | `MOVE`에서 전방 ±30°의 최솟값이 0.30 m를 넘으면 전진한다. 전방이 막히고 후보가 있으면 `TURN`에서 회전한다. 목표 yaw 오차가 0.07 rad 이내면 `MOVE`로 돌아간다. |
| [탈출 후진](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L235) | `ESCAPE_BACK`에서 후방이 0.32 m보다 넓고 진입점에서 0.16 m 미만 떨어졌을 때 최대 1.4초 동안 0.10 m/s로 후진한다. 조건을 벗어나면 회전 후보를 평가한다. 후보가 없으면 1~3회째에는 120° 회전을 시도하고, 4회째에는 정지한다. |
| [탈출 회전](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L255) | `ESCAPE_TURN`은 목표 yaw 오차가 0.07 rad 이내가 될 때까지 회전하고, 그 위치를 `commit_origin`으로 저장한다. 일반 회전과 탈출 회전은 모두 15초를 넘기면 `STOP`으로 간다. |
| [탈출 전진](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L272) | `ESCAPE_FORWARD`는 전방 여유가 있는 동안 0.14 m/s로 전진한다. `commit_origin`에서 0.75 m 이동하면 `MOVE`로 복귀한다. 전방이 다시 막히거나 12초를 넘기면 `ESCAPE_BACK`부터 재시도하고, 네 번째 시도도 실패하면 `STOP`으로 간다. |

**4. 단독 실행 코드를 통합 시연에 연결했다.** 첨부 개선안은 `time.monotonic()`으로 경과 시간을 잰다. 저장소의 시연 버전은 `now()`에서 ROS 시각을 읽고, launch가 `use_sim_time=True`를 전달해 Gazebo의 시뮬레이션 시간으로 판단한다. `set_driving()`에 출발·정지 서비스를 연결했다. 센서 데이터가 없거나 마지막 수신이 0.8초를 넘으면 0속도 명령을 보내고, `/cmd_vel` 발행자가 둘 이상이면 개선 제어기가 주행을 비활성화하고 명령 발행을 중단한다. `mapping.launch.py`는 개선용 `fixed`와 비교용 `baseline` 중 한 실행 항목만 선택한다. [통합 제어 초기화](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L27) · [주행 서비스](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L81) · [launch 선택](robot_navigation/colcon_ws/src/final_project/launch/mapping.launch.py#L32)

### 실제 주행 결과

2026년 12월 13일 개선 시연 로그에서 탈출을 **6회** 시작했고, 그중 **5회**는 0.75 m 이동을 확인한 뒤 정상 주행으로 복귀했다. 마지막 시도는 회전 중 실행이 종료돼 완료 여부가 **미검증**이다. 지도 관측 면적은 출발 전 **1.83 m²**에서 마지막 로그 **20.07 m²**까지 증가했다. 이전 영상의 마지막 기록은 **18.20 m²**였고 두 주행의 종료 시점은 달랐다. [개선 후 녹화](docs/videos/2_feedback%20auto.webm) · [검증 기록](docs/item2_validation.md)

개선 후 녹화 **약 05:03**의 후진은 `repeated odometry cells`가 원인이었다. 코드가 전방 거리 분기 전에 반복 방문을 검사하기 때문에 벽을 따라 움직이는 중에도 탈출을 시작할 수 있다. 해당 시도는 시뮬레이션 시각 **301.40초**에 후진에 들어갔고, **302.80초**에 회전, **304.70초**에 전진, **310.31초**에 정상 주행으로 복귀했다. 로그는 격자 반복을 기록하지만 두 세부 조건 중 어느 쪽이 먼저 충족됐는지는 남기지 않는다. [분기 순서](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L302) · [시연 로그 요약](docs/item2_validation.md#녹화-약-0503의-후진)

## 터미널 실행 방법

이 PC의 호스트는 Ubuntu 22.04와 ROS 2 Humble을 사용한다. 시연 스크립트는 기존 Bubblewrap Jazzy 환경을 불러오고 Gazebo Harmonic, SLAM Toolbox, RViz2를 함께 띄운다. 기본 ROS 도메인은 `82`, Gazebo 파티션은 `item2-82`, 속도 메시지는 `TwistStamped`다.

이전 시뮬레이션이 열려 있다면 그 실행 터미널에서 **Ctrl+C**로 먼저 종료한다. Ubuntu 데스크톱 터미널에서 아래를 실행하면 정지 상태에서 지도가 준비된다.

```bash
cd ~/Documents/git/Robotics-202534003/final_project
bash robot_navigation/scripts/mapping.sh prepare 2>&1 | tee ~/item2-fixed.log
```

두 번째 터미널에서 토픽을 확인한다. `/cmd_vel`에는 개선 노드 발행자 하나와 `/sim_bridge` 구독자가 있어야 한다. `/scan`, `/odom`, `/clock`, `/map`도 확인한다.

```bash
cd ~/Documents/git/Robotics-202534003/final_project
bash robot_navigation/scripts/mapping.sh inspect
```

비교할 때는 각 실행을 완전히 끝내고 새로 시작한다. 기존 버전은 `prepare controller:=baseline`을 사용한다. 양쪽 모두 기본 위치 `(2.17, 0.65)`, yaw `0.0`에서 시작하며 아래 `start` 명령을 공유한다. 지도는 매 실행에서 새로 작성한다.

촬영 전에 Gazebo를 왼쪽, RViz2를 오른쪽으로 배치한다. Ubuntu의 **Print Screen** 메뉴에서 화면 녹화를 시작한 뒤 다음 명령으로 출발한다.

```bash
bash robot_navigation/scripts/mapping.sh start
```

녹화를 종료한 후 주행을 멈추고 새 지도 이름으로 저장한다. 기존 `custom_map`과 구분하기 위해 `item2_fixed_map`을 사용한다.

```bash
bash robot_navigation/scripts/mapping.sh stop
bash robot_navigation/scripts/mapping.sh save item2_fixed_map
```

첫 번째 터미널의 **Ctrl+C**로 시뮬레이션을 종료한다. 녹화 파일은 `~/Videos/Screencasts/`에서 찾는다. 이 README의 비교 영상은 [영상 폴더](docs/videos/)에서 확인한다.

<details>
<summary>ROS 2 Jazzy가 이미 설치된 다른 PC에서 실행</summary>

`turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `slam_toolbox`, `nav2_map_server`, `rviz2` 및 Colcon이 필요하다. Jazzy를 source한 뒤 `final_project` 폴더에서 위와 같은 실행 스크립트를 사용한다. 기존 `test_simple_escape.py`는 비교용 제어기의 테스트다.

</details>
