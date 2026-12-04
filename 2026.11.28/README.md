# 로보틱스 AI 3주차 | 2026.11.28 (토)

## 오늘 배운 내용

- 자율 이동 로봇이 **인지 → 계획 → 제어**를 반복하고, LiDAR·IMU·엔코더가 판단에 필요한 정보를 어떻게 만드는지 살펴봤다.
- Gazebo에서 TurtleBot3를 움직이고, RViz에서 로봇 모델과 `/scan`을 띄웠다. 토픽의 이름, 메시지 타입, QoS를 확인했다.
- 전방 거리에 반응하는 코드에 **30° 회전 상태**를 붙이고, 코너에 갇혔을 때의 **탈출 동작**을 설계했다. 마지막에는 프레임을 연결하는 TF를 배웠다.

---

## 1. 자율 이동 로봇은 무엇을 판단할까?

통로를 지나는 중에 사람이 앞을 막으면, 로봇은 사람의 위치와 자기 위치를 파악하고 목적지까지의 경로를 다시 정한다. **인지**에서 주변 환경과 로봇 상태를 추정하고, **계획**에서 갈 길을 정하고, **제어**에서 전진·회전 속도를 명령한다. 사람이 이동하면 관측하고 계획하는 과정도 반복된다.

- **AGV**는 수업에서 유도선을 따라가는 공장 운반차로, **AMR**은 주변을 관측하고 경로를 갱신하는 자율 이동 로봇으로 설명했다. 실내 배달 로봇과 로봇 청소기가 AMR의 예다.
- **카메라**는 물체의 외형과 특징점을, **IMU**는 가속도와 각속도 등을 읽는다. IMU 값을 누적하면 오차도 쌓인다. 모듈에 지자기 센서가 있으면 주변 금속과 전자기기의 영향을 받을 수 있다.
- **엔코더**는 바퀴가 돌았던 양을 읽는다. 지름이 D인 바퀴가 두 바퀴 굴렀다면, 미끄러짐이 없을 때 바퀴가 이동한 거리는 $2\pi D$다. **GNSS**는 실내에서 위성 신호 수신이 어려워 이번 실습에 쓰지 않았다.

> **수업에서 강조한 점**  
> 센서의 범위와 해상도는 로봇이 풀어야 할 문제에 맞춘다. 더 멀리, 더 촘촘히 측정할수록 데이터 처리량과 비용도 함께 따져야 한다.  
> — 교수 설명 · 전사 5, 57~75줄

## 2. LiDAR가 읽는 거리와 LaserScan

회전형 2D LiDAR는 한 평면에서 여러 방향으로 레이저를 쏘고, 빛이 돌아오는 시간으로 거리를 구한다. 왕복 시간이 Δt이면 한쪽 거리는 $d=c\Delta t/2$다. 3D LiDAR의 예에서는 여러 높이 방향을 함께 측정해 XYZ 점군을 만든다. 불투명한 물체 뒤는 가려지고, 유리는 빔을 통과시키거나 반사 방향을 바꿀 수 있다.

### 측정 배열에서 각도와 거리 읽기

| 필드 | 읽는 방법 |
| --- | --- |
| `header` | 스캔을 측정한 좌표계와 첫 빔의 시각을 담는다. |
| `angle_min`, `angle_max`, `angle_increment` | 스캔의 시작·끝 각도와 빔 사이 각도. 단위는 rad다. |
| `time_increment`, `scan_time` | 빔 사이 시간과 스캔 사이 시간. 단위는 s다. |
| `range_min`, `range_max`, `ranges` | 유효한 거리 범위와 방향별 거리 배열. 단위는 m다. |
| `intensities` | 장치가 제공하는 반사 신호 강도. 제공하지 않으면 빈 배열이다. |

**수업 화면 예시** · 대략 0~2π rad, 간격 약 0.017 rad(1°), 약 360개 거리값을 읽었다. 270° 센서처럼 범위가 다른 장치도 있으므로 빔 개수는 `len(ranges)`, i번째 방향은 `angle_min + i * angle_increment`로 확인한다.

> **수업에서 강조한 점**  
> RViz에서 방 윤곽처럼 보이는 점은 그 순간 LiDAR가 관측한 거리의 끝점이다. 여러 위치에서 본 점을 지도에 쓰려면 각 스캔을 어느 위치에서 측정했는지 알아야 한다.  
> — 교수 설명 · 전사 5, 65~75줄

- **보충** · 반사 강도는 물체의 재질, 거리, 입사각 등에 영향을 받는다. 거리 범위 밖의 값은 제외한다. [ROS 2 LaserScan 메시지 정의](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg)

## 3. Gazebo에서 움직이고 RViz에서 센서 값 보기

### 시뮬레이터와 주행 명령

아래는 수업 환경에 맞춘 **Ubuntu Bash · ROS 2 Jazzy** 명령이다. Gazebo를 켜 놓고 키보드 조종, 토픽 확인, RViz는 각각 별도 터미널에서 실행한다. Stage 2를 연습할 때는 첫 월드를 종료하고 파일 이름을 `turtlebot3_dqn_stage2.launch.py`로 바꾼다. 수업용 월드 파일이 설치된 환경을 기준으로 한다.

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage1.launch.py

# 다른 터미널 · 키보드 조종
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard

# 토픽 확인용 터미널
ros2 topic list
ros2 topic info /cmd_vel -v
ros2 topic echo /cmd_vel
ros2 topic echo /scan --once --qos-reliability best_effort
```

- **Gazebo**에서 로봇과 가상 환경이 움직인다. **RViz**에서는 로봇이 발행한 모델, 센서 관측, 좌표계 등을 살펴본다. 키보드 조종에서 W/X는 선속도, A/D는 각속도를 조정하고, S로 멈춘다.
- 수업의 `/cmd_vel`은 `geometry_msgs/msg/TwistStamped`를 사용했다. `twist.linear.x`는 전후 이동, `twist.angular.z`는 제자리 회전에 쓰인다. 직진할 때는 각속도를 0으로 둔다.
- **연결 확인** · 움직이지 않으면 `ros2 topic info /cmd_vel -v`에서 발행자·구독자 수와 타입을 확인한다. 같은 토픽에서 발행 쪽과 구독 쪽의 메시지 타입 및 QoS가 맞아야 한다.

### RViz에서 로봇과 스캔 표시

1. `rviz2`를 열고 **Fixed Frame**을 `base_footprint`로 설정한다. 수업 초반에는 `map` 프레임이 아직 발행되지 않아, 화면 기준을 `map`에 두면 Global Status에 오류가 떴다.
2. **RobotModel**을 추가하고 Description Topic을 `/robot_description`으로 고른다. **LaserScan**을 추가하고 Topic을 `/scan`으로 고른다.
3. LaserScan의 Reliability는 수업에서 **Best Effort**로 맞췄다. 빠르게 갱신되는 거리 관측에서는 최신 값을 제때 받는 것이 중요하다. [ROS 2 QoS의 센서 데이터 설정](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)

## 4. 장애물 회피를 세 단계로 만들기

### 전방 거리에 따라 반응하기 · `simple_oa.py`

처음에는 전방 빔 하나를 보고 너무 가까우면 멈추는 방법을 생각했다. 빔이 모서리를 벗어난 직후 전진하면 차체 옆면이 벽에 닿을 수 있어, 전방을 좌우 약 30°씩 나눠 봤다.

1. **멈출 때** · 전방 빔의 **최솟값**이 기준 거리 이하면 전진 속도를 0으로 둔다. 수업 템플릿의 기준은 0.25 m다.
2. **돌아갈 쪽** · 좌우 구간의 평균 거리를 비교해 여유가 큰 쪽으로 회전한다.
3. **전진할 때** · 전방이 충분히 비면 `linear.x`에 전진 속도를 주고 `angular.z`를 0으로 둔다. `scan_callback()`은 `/scan`이 도착할 때 실행되고, 판단 결과를 `TwistStamped`로 `/cmd_vel`에 발행한다.

**코너에서 생긴 문제** · 한쪽으로 조금만 돌면 반대쪽이 더 넓게 측정될 수 있다. 스캔마다 방향을 다시 고르면 좌회전과 우회전을 번갈아 하면서 로봇이 한곳에 머문다.

### 오도메트리로 30° 회전하기 · `simple_yaw_oa.py`

**오도메트리(Odometry)**는 바퀴 회전 등으로 추정한 이동량을 누적해 출발 기준 자세를 구한다. `/odom`의 `pose.pose.position`은 위치, `pose.pose.orientation`은 방향, `twist.twist`는 속도다. `pose`와 `twist`에는 추정 불확실성을 담는 공분산 필드도 있다.

- **Roll, pitch, yaw**는 각각 X, Y, Z축 회전이다. 평면 주행에서 회피에 사용하는 값은 **yaw**다. 수업에서는 휴대폰을 X축과 Y축에 대해 각각 90°씩 돌리고 순서를 바꾸면 최종 자세가 달라지는 것을 보였다. 표준 roll–pitch–yaw 표현에서는 pitch가 ±90°일 때 roll과 yaw의 회전 효과를 독립적으로 구분하기 어려운 **짐벌 락**이 생긴다.
- **쿼터니언(Quaternion)**의 축은 지구본에 꽂은 꼬챙이로 생각하면 된다. ROS 순서는 `(x, y, z, w)`다. 회전을 나타내는 단위 쿼터니언은 $x^2+y^2+z^2+w^2=1$이고, `(0, 0, 0, 1)`은 회전이 0인 자세다. `odom_callback()`에서 네 값을 꺼내 `euler_from_quaternion()`으로 변환한 뒤 yaw를 저장한다.

**MOVE → TURN → MOVE** · 전방이 막히면 좌우 평균으로 방향을 고르고, 목표를 `현재 yaw + 방향 × 30°`로 저장한다. TURN에서는 같은 목표를 유지하며 회전한다. 예를 들어 현재 19°에서 왼쪽으로 돌기로 하면 목표는 49°다. 목표와 현재 각도의 차이를 각도 경계에서 정규화하고, 절댓값이 0.05 rad(약 2.9°) 이내면 회전을 마친다.

> **수업에서 강조한 점**  
> 센서 값은 목표각을 건너뛸 수 있다. 현재각과 목표각의 차이가 허용 범위 안에 들어왔는지 확인한다.  
> — 교수 설명 · 전사 5, 429~455줄

### 코너에 갇히면 후진하기 · `ESCAPE`

30°씩 돌아도 코너 양쪽을 번갈아 보는 자세로 돌아올 수 있다. 수업에서는 이런 상황을 **local minima**라고 설명했다. 회전 각도만 크게 바꿔도 다른 형태의 코너나 양쪽이 막힌 공간에서 왕복할 수 있다.

- **수업 설계** · 갇힘을 감지하면 `MOVE`·`TURN`에 더해 **ESCAPE(Recovery Action)** 상태로 전환한다. 예시 동작은 후진해서 여유를 만든 다음 회전하고, 다른 방향으로 진행하는 것이다. 벽 따라가기도 논의했는데, 고립된 기둥 둘레를 계속 돌 수 있다는 문제가 나왔다.
- **프로젝트 구현 예** · `simple_escape.py`는 반복 회피 중 이동이 거의 없으면 뒤쪽 거리를 확인한 뒤 후진과 회전을 시도한다. 후진 조건과 탈출 각도는 구현에서 정한 값이다.

```bash
# Ubuntu Bash · 패키지를 src 아래에 놓고 ROS 워크스페이스 루트에서 실행
colcon build --packages-select 3_LiDAR
source install/setup.bash
ros2 run 3_LiDAR simple_oa

# 첫 노드를 종료하고 두 번째 노드 실행
ros2 run 3_LiDAR simple_yaw_oa

# 두 번째 노드를 종료하고 워크스페이스 루트에서 탈출 구현 실행
python3 src/3_LiDAR/3_LiDAR/simple_escape.py
```

`ros2 run`으로 실행할 이름은 패키지의 `setup.py`에 등록돼 있어야 한다. 마지막 줄은 `simple_escape.py`를 해당 위치에 둔 프로젝트 구조를 기준으로 한다. Gazebo에서 회피 코드는 한 번에 하나씩 실행해 `/cmd_vel`을 확인한다.

---

## 5. TF는 어떤 좌표를 연결할까?

센서가 본 점은 센서 원점 기준이고, 로봇이 지도에서 이동할 때는 지도 원점을 기준으로 본다. **TF(Transform)**는 프레임 사이의 평행이동과 회전을 연결해 같은 점을 다른 원점과 축으로 표현한다. RViz에서 스캔 점이 바닥보다 위에 보인 이유도 라이다가 몸체 위에 달려 있기 때문이다.

```text
map → odom → base_footprint → base_link → LiDAR / IMU / 바퀴
```

- `map`은 지도 기준, `odom`은 오도메트리 기준이다. 실습에서는 출발 위치를 `odom`의 원점으로 생각했다. `base_footprint`는 바닥에 투영한 로봇 기준이고, `base_link`는 로봇 몸체 기준이다.
- **Static TF**는 몸체와 고정 센서의 관계처럼 일정한 변환이다. **Dynamic TF**는 `odom` 기준으로 움직이는 로봇처럼 변하는 관계를 주기적으로 알린다. **Broadcaster**가 관계를 보내고 **Listener**는 이를 받아 좌표 계산에 쓴다.
- **TransformStamped**의 `header.frame_id`는 부모, `child_frame_id`는 자식 프레임이다. `header.stamp`는 시각을 담는다. `transform.translation`은 XYZ 이동량, `transform.rotation`은 쿼터니언이다. 부모 기준으로 자식의 원점과 축이 어디에 있는지를 읽으면 된다.

## 6. 과제와 다음 시간

- **기존 장애물 회피 프로젝트** · 11월 29일 13시까지 GitHub에 동작 영상, 코드, README를 올리라고 안내했다. 렌더링한 알고리즘은 README 안에 이미지로 보이게 넣는다. (전사 5, 1~7줄)
- **오늘 ROS 2 실습** · 단순 회피, yaw 회피, 탈출 동작을 포함한 코드 세 가지를 다음 날 수업 전까지 완료한다. 실습 README는 다음 주 토요일까지로 안내했다. (전사 5, 493~507줄)
- **시험 언급** · 쿼터니언을 설명하며 시험에 언급될 수 있다고 말했고, 당시 문제는 아직 내지 않았다고 덧붙였다. (전사 5, 323~329줄)
- 다음 날 정적·동적 TF와 리스너를 직접 실행한 뒤 SLAM으로 넘어간다. (전사 5, 565~567줄)

---

**수업 자료** · `로보틱스 AI 5.txt` 1~568줄. 고수준 제어·센서 9~77줄, LaserScan·Gazebo·RViz 79~195줄, 회피·오도메트리·탈출 197~525줄, TF 527~567줄을 참고했다. 녹취에 발음대로 적힌 `가지보`, `알비즈`, `오동`은 각각 Gazebo, RViz, `/odom`으로 적었다. 명령은 수업 환경에 맞춘 복습용이며, 노트를 작성하면서 시뮬레이터와 실제 로봇을 다시 구동하지 않았다.
