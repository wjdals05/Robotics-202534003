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

[ESP32 통합 펌웨어](robot_navigation/firmware/esp32/main/main.cpp)는 12월 12일 실습의 UDP 초기화, GPIO/LEDC 모터 제어, 좌측 엔코더 x4 디코딩, 47바이트 UART 프레임을 확장했다. 같은 GPIO 규격의 좌우 엔코더를 각각 읽으며 실제 1회전의 카운트로 환산 비율을 정한다. [스캔 조립 코드](robot_navigation/firmware/esp32/main/lidar_scan.cpp)는 CRC에 통과한 거리들을 회전마다 360개 각도 칸에 넣는다. 비어 있는 칸은 NaN이다.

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
RN="$PWD/final_project/robot_navigation"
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

`$ASSETS/nav2_params.yaml`의 local·global costmap에 동일한 `footprint`를 넣는다. `base_footprint` 원점을 기준으로 외곽 좌표를 미터 단위로 재고, 바퀴를 포함해 둘레 순서대로 `"[[x1,y1],[x2,y2],[x3,y3],[x4,y4]]"` 형식으로 작성한다. Local costmap은 `odom`의 이동 창에서 가까운 장애물을 추적하고 global costmap은 `map`의 저장 지도와 실시간 스캔을 합친다. MPPI와 Smoother의 전진 `0.10 m/s`, 후진 `0.05 m/s`, 회전 `0.5 rad/s`는 초기 시험 상한이다. 실제 속도와 정지거리는 PWM 교정 후 측정한다.

ESP-IDF 환경만 활성화한 터미널에서 펌웨어를 설정하고 빌드한다. micro-ROS 빌드 도구는 ESP-IDF의 Python 가상 환경에 설치한다.

```bash
cd "$RN/firmware/esp32"
python -m pip install catkin_pkg colcon-common-extensions lark 'empy<4'
idf.py set-target esp32
idf.py menuconfig
idf.py build
```

`menuconfig`에서 `micro-ROS Settings`에 로컬 Wi-Fi 및 Agent 주소를 입력하고 `Final Project 5 hardware`에 동일한 ROS Domain ID, 양쪽 엔코더 A/B GPIO·부호, LiDAR 패킷 규격·RX·거리 범위를 설정한다. 부호는 PWM을 비활성화한 채 바퀴를 전진 방향으로 돌려 결정할 수 있다. 기존 실습의 왼쪽 엔코더 `18/13`과 LiDAR RX `16`도 현장에서 배선과 대조한다. PWM 활성화와 duty 상한은 바퀴를 띄운 상태에서 배선과 정지를 확인할 때 설정한다. `sdkconfig`에는 로컬 접속정보가 있으므로 개인 장비에 보관한다. 업로드할 ESP32 포트를 확인한 후 현장에서 `idf.py -p "$PORT" flash monitor`를 실행한다.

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

`final_map.yaml`의 `image`를 같은 폴더에 놓인 `final_map.pgm`으로 지정한다. 수동 주행과 매핑 런치를 종료하고 모터 정지를 확인한다. 팀에서 제출용 Recovery BT를 `$WS/behavior_trees/nav_to.xml`에 모은 뒤 다음을 실행한다.

```bash
cp "$WS/behavior_trees/nav_to.xml" "$ASSETS/behavior_trees/"
ros2 launch final_project full_navigation.launch.py \
  odom_params:="$ASSETS/odom_params.yaml" params_file:="$ASSETS/nav2_params.yaml"
```

제출용 BT가 도착하기 전 Nav2 기본 BT로 시험하려면 마지막 명령에 `use_custom_bt:=false`를 추가한다. 런치는 지도, 지도 이미지, 측정값, BT, RViz 설정을 검사한 후 시작한다. RViz의 `2D Pose Estimate`로 실제 위치와 방향을 설정하고 스캔과 지도가 겹치는지 확인한다. 가까운 목표를 `Nav2 Goal`로 지정해 도착과 정지를 검증한다.

실기 지도와 도착·정지 시연 영상은 현장 시험 후 작성한다. 최종 영상의 제출 위치는 `docs/videos/final_project.mp4`다.
