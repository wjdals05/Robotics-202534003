# 로보틱스 AI 최종 프로젝트 1·2번 | LiDAR 장애물 회피와 지도 작성

1번에서는 ESP32가 LiDAR 측정값으로 바퀴를 제어한다. 2번에서는 Gazebo의 `custom_world.world`에서 반복 경로를 감지하고 탈출을 시도하며, SLAM Toolbox로 지도를 작성한다.

[발표 자료 PDF](docs/obstacle_avoidance.pdf) · [1번 주행 영상](docs/videos/project1.mp4) · [2번 FSM 그림](docs/images/item2_fixed_fsm.png) · [과제 안내](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Final_Project)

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

## 2. 반복 회피에서 벗어나며 custom_world.world 맵핑하기

[개선 주행 코드](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py) · [비교용 기존 코드](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py) · [통합 launch](robot_navigation/colcon_ws/src/final_project/launch/mapping.launch.py) · [Gazebo 월드](robot_navigation/colcon_ws/src/final_project/worlds/custom_world.world) · [검증 기록](docs/item2_validation.md)

기존 제어기는 기준 위치에서 0.10 m 이상 이동하면 회전 횟수를 초기화했다. 왼쪽 통로를 오가는 것처럼 회피 한 번보다 큰 경로는 이 조건으로 감지하기 어렵다. 개선 제어기는 오도메트리 위치를 0.45 m 격자로 기록해 반복 방문을 감지한다. 탈출 방향을 고를 때 LiDAR 여유 거리와 예상 이동 경로의 방문 횟수를 함께 점수에 넣는다. 주행 결정에는 `/scan`과 `/odom`을 사용한다. SLAM Toolbox가 발행하는 `/map`은 RViz2 표시와 로그의 관측 면적 계산에 사용한다.

### FSM의 상태와 전이

![일반 회피와 탈출 후진, 회전, 전진의 전이를 나타낸 FSM](docs/images/item2_fixed_fsm.png)

| 상태 | 동작과 전이 조건 |
| --- | --- |
| `MOVE` | 전방 ±30°가 0.30 m보다 멀면 주행한다. 전방 0.55 m 이내에서는 0.09 m/s, 더 멀면 0.17 m/s다. 장애물이 가까우면 회피 후보를 고르고 `TURN`으로 간다. 약 8초 동안 변위 0.18 m 미만, 반복 방문 감지, 0.18 m 안에서 회전 두 번 후 재차 막힘, 회피 후보 없음 중 하나면 `ESCAPE_BACK`으로 간다. 반복 방문이 원인일 때는 직전 탈출 이후 7초 간격을 둔다. |
| `TURN` | 선택한 방향으로 최대 0.60 rad/s로 돈다. yaw 오차가 0.07 rad 이내면 `MOVE`로 돌아간다. 회전에 15초를 넘기면 `STOP`으로 간다. |
| `ESCAPE_BACK` | 후방 ±30°가 0.32 m보다 멀 때 0.10 m/s로 최대 1.4초 및 0.16 m 조건 내에서 후진한다. 후진을 마치거나 건너뛰면 방향을 골라 `ESCAPE_TURN`으로 간다. 1~3회째에 후보가 없으면 120° 회전해 다시 확인한다. 4회째에 후보가 없으면 `STOP`으로 간다. |
| `ESCAPE_TURN` | 탈출 방향으로 회전한다. yaw 오차가 0.07 rad 이내면 현재 위치를 기록하고 `ESCAPE_FORWARD`로 간다. 15초를 넘기면 `STOP`으로 간다. |
| `ESCAPE_FORWARD` | 전방 여유가 있으면 0.14 m/s로 전진한다. 회전 종료 위치에서 변위가 0.75 m에 도달하면 `MOVE`로 복귀한다. 막히거나 12초를 넘기면 `ESCAPE_BACK`으로 재시도하고, 4회째 실패하면 `STOP`으로 간다. |
| `STOP` | 속도 0을 유지한다. 원인을 확인하고 `mapping.sh stop`, `mapping.sh start` 순으로 새 주행을 시작한다. |

데이터가 없거나 마지막 수신 후 0.8초를 넘으면 현재 상태에서 속도 0을 발행한다. 시간 기준은 Gazebo의 `/clock`을 사용하는 ROS 시각이다. `READY`는 출발 서비스 대기 또는 수동 정지를 뜻하는 로그다.

### 코드 리뷰

| 구현 | 판단 근거 |
| --- | --- |
| [`odom_cb`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L137) | 0.22 m 이상 이동할 때 위치를 표본으로 잡고 셀이 바뀌면 방문을 기록한다. 셀 한 곳에 세 번 들어가거나, 최근 최대 24개 기록 중 10개 이상이 쌓인 상태에서 재방문 비율이 75% 이상이면 반복 후보로 표시한다. |
| [`sector`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L158) | 스캔 각도를 직접 사용하고 섹터의 최소 거리를 비교한다. 센서 측정 범위 안의 값과 유효한 최대 측정 범위를 사용한다. 유효 샘플 비율이 80% 미만이면 해당 구간을 막힌 것으로 취급한다. |
| [`choose_heading`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L176) | 후보를 15° 간격으로 검사한다. 후보 주변 ±25°의 여유가 0.38 m 미만이면 제외하고, 0.45·0.80·1.20 m 앞에서 아직 방문이 적은 셀에 점수를 더 준다. |
| [`begin_escape`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L203) | 새 시도를 기록하고 좌우 동점 우선순위를 바꾼다. 누적 방문 횟수는 다음 후보에도 사용한다. |
| [`tick`](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py#L217) | 10 Hz로 상태를 갱신한다. `/cmd_vel` 발행자가 둘 이상 발견되면 개선 제어기의 주행을 비활성화한다. launch는 `fixed` 또는 `baseline` 하나만 실행한다. |

### 비교 주행 현황

기존 녹화의 60·95·125·155초 구간에서 로봇이 화면 왼쪽 상단 모서리와 보라색 가로 장애물 사이를 반복 방문했다. 같은 주행 로그에서 관측 면적은 주행 시작 후 약 59초의 **18.12 m²**에서 약 168초의 **18.20 m²**까지 0.08 m² 증가했고, 탈출 시도는 총 4회였다. 아래 지도는 이전 실행에서 저장한 참고 자료다.

![이전 주행의 Gazebo 배치와 RViz2 지도](docs/images/mapping_result.png)

개선 코드는 Jazzy 빌드와 모의 센서 FSM 검사까지 통과했다. 개선 코드의 **실제 반복 구간 탈출, 지도 갱신, Gazebo·RViz2 동시 화면, 최종 영상은 미검증**이다. 로그의 0.75 m 도달은 내부 복귀 조건이다. 시연에서는 왼쪽 반복 구간에서 벗어난 뒤 새 구역의 지도가 채워지는지 따로 확인한다.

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

첫 번째 터미널의 **Ctrl+C**로 시뮬레이션을 종료한다. 녹화 파일은 `~/Videos/Screencasts/`에서 찾는다. 시연이 확인된 클립을 MP4로 변환하고 재생을 확인한 뒤 [영상 폴더](docs/videos/)에 `obstacle_avoider_mapping.mp4`로 저장한다.

<details>
<summary>ROS 2 Jazzy가 이미 설치된 다른 PC에서 실행</summary>

`turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `slam_toolbox`, `nav2_map_server`, `rviz2` 및 Colcon이 필요하다. Jazzy를 source한 뒤 `final_project` 폴더에서 위와 같은 실행 스크립트를 사용한다. 기존 `test_simple_escape.py`는 비교용 제어기의 테스트다.

</details>
