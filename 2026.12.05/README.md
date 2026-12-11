# 로보틱스 AI 4주차 | 2026.12.05 (토)

## 오늘 배운 내용

- 점유 격자 지도에서 각 칸이 장애물일 확률을 베이즈 정리로 갱신하고, SLAM Toolbox로 만든 지도를 **PGM 이미지와 YAML 설정**으로 저장했다.
- 저장한 지도에서 **AMCL**로 위치와 방향을 추정했다. RViz에서 초기 자세와 QoS를 설정하고, 대칭 구조·고속 회전·LiDAR 노이즈가 추정과 지도에 주는 영향을 살펴봤다.
- **루프 클로저**가 누적 오차를 줄이는 방법을 배웠다. 커스텀 월드와 EKF 센서 융합을 다루고, 모델·브리지·SLAM 설정을 패키지 안에서 관리했다.

---

## 1. LiDAR 스캔이 점유 격자 지도가 되기까지

### 한 칸에 장애물이 있을 확률

**점유 격자 지도(Occupancy Grid Map)**는 공간을 일정한 크기의 칸으로 나눈다. 로봇 자세와 TF를 사용해 스캔을 지도에 놓고, 빔이 지나간 칸에는 빈 공간이라는 증거를, 유효한 반사가 돌아온 칸에는 장애물이라는 증거를 더한다. 벽 뒤처럼 빔이 닿지 않은 곳은 미관측 상태로 남는다.

1. 관측 전에는 한 칸이 점유됐을 확률을 0.5로 두는 예를 들었다.
2. 장애물이 있을 때 반사가 검출될 확률을 0.80, 빈 칸에서 반사가 잘못 검출될 확률을 0.02라고 가정한다.
3. 첫 반사를 검출하면 점유 확률은 `(0.80 × 0.50) / (0.80 × 0.50 + 0.02 × 0.50) ≈ 0.976`이다. 같은 칸에서 반사를 다시 관측하면 앞서 구한 0.976을 새 사전확률로 써서 약 0.999로 갱신한다.

반사가 반복되는 곳은 장애물 쪽으로, 빔이 반복해서 통과하는 곳은 빈 공간 쪽으로 확신이 쌓인다. **보충** · 확률을 반복 갱신할 때 로그 오즈를 쓰면 관측의 영향을 덧셈으로 누적할 수 있다.

### 지도를 화면에 표시하는 세 가지 값

| 격자 값 | 화면에서 보이는 모습 | 의미 |
| --- | --- | --- |
| `0` | 흰색 | 빈 공간 |
| `100` | 검은색 | 장애물 |
| `-1` | 회색 | 관측하지 않았거나 아직 확신하기 어려운 공간 |

수업에서는 두 임계값으로 분류하는 **Trinary** 방식을 사용했다. 지도의 분류 값과 저장된 PGM의 픽셀 밝기는 서로 대응한다. YAML의 `resolution`은 1픽셀이 몇 m인지, `origin: [x, y, yaw]`는 지도의 왼쪽 아래가 `map` 좌표계의 어디에 놓이는지 나타낸다.

> **수업에서 강조한 점**  
> 스캔 당시의 로봇 자세가 틀어지면 벽도 엉뚱한 위치에 그려진다. 주행 중 자세를 보정하고, 보정한 자세에 맞춰 새 스캔을 지도에 반영한다.

## 2. Gazebo에서 지도를 만들고 저장하기

Ubuntu Bash의 **ROS 2 Jazzy · Gazebo Harmonic** 실습이다. TurtleBot3 Gazebo, SLAM Toolbox, RViz2와 지도를 저장할 Nav2 Map Server가 필요하다. ROS 환경을 불러온 뒤 Gazebo, SLAM Toolbox, RViz를 각각 다른 터미널에서 연다.

```bash
# 터미널 1 · TurtleBot3 시뮬레이션
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 터미널 2 · 주행 중 SLAM
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true

# 터미널 3 · RViz
rviz2 --ros-args -p use_sim_time:=true
```

1. RViz의 Fixed Frame을 `map`으로 두고 **RobotModel**, **TF**, **LaserScan**과 **Map**을 추가한다. LaserScan은 `/scan`, Map은 `/map`을 고른다. SLAM이 시작되기 전에는 `map` 프레임이 아직 없을 수 있다.
2. 키보드나 지난 실습의 탈출 주행 노드 하나로 움직인다. 양쪽 벽과 구석을 충분히 관측하고, RViz 설정은 **Save Config As**로 저장한다. 다음에는 `rviz2 -d 설정파일.rviz`로 같은 화면을 열 수 있다.
3. 지도 저장 명령의 `-f` 뒤에는 디렉터리와 이름을 붙인 경로를 쓴다. 확장자는 명령이 붙인다.

```bash
# 워크스페이스 루트에서 지도 저장
mkdir -p map
ros2 run nav2_map_server map_saver_cli -f "$PWD/map/world_map"
```

- **`world_map.pgm`**은 흰색·검은색·회색으로 표현한 지도다. **`world_map.yaml`**은 `image`, `mode`, `resolution`, `origin`, `negate`, 점유·자유 임계값을 담는다. 수업 예시는 `trinary`, `0.05 m/cell`, `occupied_thresh: 0.65`, `free_thresh: 0.196`이었다.
- **해상도 비교** · 같은 면적에서 `0.10 m/cell`은 `0.05`의 약 ¼만큼 칸을 쓰고, `0.01 m/cell`은 약 25배의 칸을 쓴다. `0.01`은 벽을 촘촘하게 표현하는 대신 지도 크기와 처리량이 늘어난다. 실습에서 비교한 뒤 기본값 `0.05`로 돌렸다.

## 3. 저장한 지도에서 내 위치 찾기

### AMCL과 초기 자세

오도메트리는 바퀴가 움직인 양으로 다음 자세를 빠르게 예측한다. 미끄러지거나 바퀴가 헛돌면 그 오차도 쌓인다. **AMCL**은 저장한 지도와 현재 LiDAR 스캔을 대조해 지도 기준에서 가능한 자세의 가중치를 갱신한다. 파티클 하나는 위치와 방향을 가진 후보 하나다.

- **ESS(유효 표본 수)**는 파티클의 정규화된 가중치가 얼마나 고르게 분포하는지 보여 준다. 식은 `1 / Σ(wᵢ²)`이다. 10개 중 하나의 가중치만 1이면 ESS는 1이고, 10개가 모두 0.1이면 10이다.
- **MAP 추정**은 갱신한 후보 중 사후확률이 가장 높은 자세를 고르는 방법으로 살펴봤다. 같은 모양의 복도나 방에서는 틀린 후보에 파티클이 모일 수 있다. 지도에서 구별되는 모서리나 기둥을 보고, 초기 위치와 방향을 제대로 설정하는 것이 중요하다.

```bash
# Gazebo의 월드는 유지하고, 지도 작성용 SLAM을 종료한 뒤 실행
ros2 launch nav2_bringup bringup_launch.py \
  map:="$PWD/map/world_map.yaml" use_sim_time:=true autostart:=true
```

1. RViz에서 **Map → `/map` → Durability: Transient Local**로 설정한다. 지도 서버가 먼저 지도를 발행했어도 나중에 연 RViz에서 마지막 지도를 받을 수 있다.
2. **Particle Cloud → `/particle_cloud` → Reliability: Best Effort**를 설정한다. **Pose With Covariance → `/amcl_pose`**를 추가해 추정 자세와 불확실성을 본다.
3. **2D Pose Estimate** 또는 `P`를 누르고 지도에서 실제 위치를 클릭한 뒤 로봇이 바라보는 방향으로 드래그한다. 스캔이 지도 벽과 겹치는지 확인한다. 초기 방향을 반대로 주거나 대칭 구조 반대편에 자세를 주면 잘못된 위치에 수렴할 수 있다.

## 4. SLAM이 틀어질 때와 다시 맞추는 방법

- **주행 조건** · `5_slam`의 `random_motion`으로 고속 주행과 회전을 주고, SLAM Toolbox에서 벽의 정합이 무너지는 경우를 관찰했다. LiDAR 모형의 가우시안 표준편차를 `0.01 m`에서 크게 올린 시연에서는 스캔 끝점이 더 넓게 흩어졌다.
- **프런트엔드**는 연속 스캔이나 오도메트리에서 자세 사이의 제약을 만든다. 그래프 SLAM에서는 로봇의 자세를 노드로 두고, 두 자세의 상대 이동이나 관측 관계를 엣지로 연결한다. 랜드마크를 별도의 노드로 두는 표현도 있다.
- **백엔드**는 제약에 맞도록 여러 자세를 함께 조정한다. 한 바퀴 돌아 전에 본 곳을 다시 알아보면 두 자세 사이에 추가 제약을 건다. 이 **루프 클로저(Loop Closure)**를 통해 경로가 벌어지거나 벽이 겹치는 오차를 줄인다.
- **갱신 조건** · `minimum_time_interval`, `minimum_travel_distance`, `minimum_travel_heading`을 낮춰 스캔을 반영할 기회를 늘렸다. 수정 실습의 값은 각각 `0.1 s`, `0.05 m`, `0.05 rad`다. 값을 바꿀 때는 지도 일관성과 처리량을 같이 본다.

---

## 5. 커스텀 월드와 EKF 센서 융합

### 월드 실행 파일을 나누는 이유

`6_gazebo`의 `my_world.launch.py`는 월드 파일을 골라 Gazebo를 열고, Robot State Publisher와 스폰 런치를 실행한다. 스폰 런치는 **Burger의 SDF 모델과 브리지 YAML**을 선택한다. SDF에는 차체·센서·물리 설정이 있고, 브리지는 `/scan`, `/imu`, `/odom`, `/cmd_vel`처럼 Gazebo와 ROS 2가 주고받는 토픽과 타입을 연결한다.

### IMU와 바퀴 데이터를 합치기

바퀴가 벽에 막힌 채 헛돌면 엔코더는 전진했다고 기록할 수 있다. IMU는 충돌 순간의 가속도 변화와 회전을 감지한다. 충돌 뒤 가속도가 다시 거의 0이 될 수 있으므로, 실제로 이동했는지는 바퀴 정보와 LiDAR 관측까지 함께 확인한다.

- **EKF(Extended Kalman Filter)**는 현재 추정 주변에서 비선형 모델을 국소적으로 선형화해 센서 관측을 합친다. 실습은 `30 Hz`로 갱신하도록 설정했다. `ekf.yaml`에서 바퀴의 XY 위치·선속도와 IMU의 Z축 각속도·X축 선가속도를 선택한다.
- EKF를 사용하는 구성에서는 **`odom → base_footprint`**의 발행을 EKF에 맡긴다. Gazebo의 중복 TF를 꺼도 EKF 입력으로 쓸 원시 `/odom` 토픽과 `/imu`는 들어와야 한다. **`map → odom`**의 전역 보정은 매핑 중에는 SLAM Toolbox, 저장한 지도로 주행할 때는 AMCL이 맡는다.
- 수업에서는 7번에서 EKF 연결을 다룬 뒤, 시간이 부족해 8번 묶음은 기본 SLAM으로 진행했다. 프로젝트의 8번 실행에는 `robot_localization`의 EKF가 포함돼 있으며, 회피 노드는 `/odometry/filtered`를 읽는다.

```bash
# Ubuntu Bash · 3번과 5~8번 패키지를 둔 워크스페이스의 루트
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to 5_slam 7_sensor_fusion 8_custom_config
source install/setup.bash

# Ubuntu Bash · 한 번에 하나씩 실행
ros2 launch 5_slam my_slam.launch.py
ros2 launch 6_gazebo my_world.launch.py
ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py
ros2 launch 8_custom_config custom_slam.launch.py
```

## 6. 설정을 패키지에 넣고 함께 실행하기

| 설정의 출발점 | 패키지에서 맡는 역할 |
| --- | --- |
| `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml` | 지도 해상도, 프레임 및 스캔 갱신 조건 |
| `/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py` | 패키지에 넣은 YAML로 SLAM Toolbox 시작 |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/`의 월드·스폰 런치 | 시뮬레이션 월드 실행과 로봇 생성 |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | ROS 2와 Gazebo의 토픽·메시지 타입 매핑 |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/` | Burger 모델과 센서 정의 |

**`8_custom_config`의 실행 순서** · `custom_slam.launch.py`가 모델을 지정하고 월드 런치를 연다. 월드 런치는 Burger를 스폰하고, SLAM 런치는 패키지의 설정을 읽는다. RViz와 주행 노드도 같은 실행에서 열 수 있다.

- `get_package_share_directory()`로 설치된 패키지 위치를 얻고, 거기에 `launch/`와 `config/` 경로를 붙인다. 파일 이름을 바꾸면 그 파일을 호출하는 런치도 바꿔야 한다.
- `setup.py`의 `data_files`에 실제로 사용할 파일을 등록한다. `glob('launch/*.launch.py')`는 런치 파일 목록을 만들며, 넓은 패턴은 백업 파일도 포함할 수 있다. 빌드 뒤 `source install/setup.bash`를 다시 실행하고, 실행 중인 런치가 어떤 YAML과 모델을 읽는지 확인한다.

> **수업에서 강조한 점**  
> 실습에 필요한 설정은 패키지 안에 넣어 함께 버전 관리한다. 시스템 설치 폴더의 설정만 바꾸면 다른 컴퓨터에서 같은 실행을 재현하기 어렵고, 업데이트할 때 수정 내용이 사라질 수 있다.

## 7. 수정한 파일과 설정값이 지도에 주는 변화

### LiDAR 노이즈와 지도 해상도

```bash
sudo nano /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
# GPU LiDAR의 noise → stddev: 0.01 → 0.3 m. 벽면 스캔 점이 더 넓게 퍼진다.
# IMU의 gz_frame_id: imu_link 추가. ROS에서 수신한 IMU 메시지의 프레임을 지정한다.
# EKF 실습에서 DiffDrive의 publish_odom_tf: false를 설정한다.
```

`stddev: 0.3`은 수업 실험값이다. 8번 패키지에 저장된 값은 `0.01`이다.

```bash
sudo nano /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
# resolution: 0.05 → 0.10 → 0.01 m/cell 시험. 값이 작을수록 격자가 촘촘해진다.
# minimum_time_interval: 0.5 → 0.1 s. 짧은 간격의 스캔도 처리할 수 있다.
# minimum_travel_distance: 0.5 → 0.05 m. 더 짧게 움직여도 스캔을 반영할 수 있다.
# minimum_travel_heading: 0.5 → 0.05 rad. 회전량 기준이 약 29°에서 3°로 낮아진다.
```

8번 패키지의 `config/mapper_params_online_async.yaml`에는 해상도 `0.05`와 스캔 조건 `0.1 / 0.05 / 0.05`가 저장돼 있다.

### EKF와 실행 파일

아래 상대 경로는 Git의 `2026.12.05` 폴더 기준이다.

```bash
nano 7_sensor_fusion/config/ekf.yaml
# 바퀴 /odom의 XY 위치·선속도와 /imu의 Z 각속도·X 선가속도를 30 Hz EKF에 입력한다.
# publish_tf: true. EKF가 odom → base_footprint를 발행한다.

nano 8_custom_config/config/turtlebot3_burger_bridge.yaml
# EKF를 쓰는 수정본에서 Gazebo의 tf 브리지 항목을 뺀다. odom과 imu는 EKF 입력으로 전달한다.
```

- `5_slam/launch/my_slam.launch.py` · Gazebo, SLAM, RViz, 탈출 주행을 한 번에 연다.
- `6_gazebo/launch/my_world.launch.py` · `custom_world.world`를 연다. 월드를 바꾸면 지도도 해당 월드와 맞춘다.
- `7_sensor_fusion/launch/sensor_fusion_slam.launch.py` · `ekf.yaml`을 읽는 EKF 노드를 추가했다. 이후 `setup.py`의 `comfig/ekf.yaml`을 `config/ekf.yaml`로 고쳤다.
- `8_custom_config/launch/` · 월드·스폰·SLAM 런치를 연결했다. 이후 실행용 사본에서는 스폰과 SLAM이 패키지에 저장된 모델·브리지·YAML을 읽는다.


