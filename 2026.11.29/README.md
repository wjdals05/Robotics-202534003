# 로보틱스 AI 3주차 | 2026.11.29 (일)

## 오늘 배운 내용

- 정적·동적 TF를 방송하고, 리스너로 **같은 점의 좌표가 기준 프레임에 따라 어떻게 바뀌는지** 확인했다.
- 가짜 LaserScan의 거리와 각도를 좌표로 바꿔 정사각형을 찾고, TurtleBot3가 움직일 때 측정한 점을 `odom`에 누적했다.
- SLAM Toolbox로 점유 격자 지도를 만들었다. 바퀴 오도메트리와 스캔 정합, 칼만 필터와 파티클 필터를 통해 **로봇의 위치와 방향을 추정하는 방법**을 살펴봤다.

---

## 1. 정적 TF와 동적 TF 실행하기

### 몸체와 센서를 연결하는 정적 TF

Gazebo 없이 가상 프레임을 만들었다. `tf_static.py`는 `StaticTransformBroadcaster`를 만들고 시작할 때 `TransformStamped` 두 개를 보낸다. 부모는 `hello_base_link`이고, 자식은 `hello_laser`와 `hello_imu`다.

- 몸체 기준 라이다 위치는 `(0.2, 0.3, 1.0) m`, IMU 위치는 `(0, 0, -1.0) m`다. 회전은 둘 다 `(0, 0, 0, 1)`이다.
- `tf_listener.py`는 받은 변환을 **Buffer**에 보관한다. 수업에서는 좌표 관계를 기록해 두는 **수첩**에 비유했다. 0.5초마다 몸체의 원점 `(0, 0, 0)`을 `PointStamped`로 만들고, 라이다 기준 좌표로 바꾼다.
- 두 프레임의 축 방향이 같으므로 몸체 원점에서 라이다 원점까지의 이동량을 빼면 된다. 라이다에서 본 몸체 원점은 **`(-0.2, -0.3, -1.0) m`**다.

### 몸체가 원을 그리는 동적 TF

`tf_dynamic.py`는 `TransformBroadcaster`를 사용한다. 타이머가 0.1초마다 실행되며 `hello_odom → hello_base_link` 변환을 발행한다. 몸체 위치가 `(cos a, sin a, 0)`으로 갱신되어 반지름 1 m의 원을 그리고, 몸체에 고정한 두 센서도 함께 움직인다. 몸체 자체의 축 방향은 유지한다.

```bash
# Ubuntu Bash · 4_transform 패키지를 둔 ROS 2 Jazzy 워크스페이스 루트
colcon build --packages-select 4_transform
source install/setup.bash

# 각각 별도 터미널에서 실행하고, 같은 ROS 환경을 source한다.
ros2 run 4_transform tf_static
ros2 run 4_transform tf_listener
ros2 run 4_transform tf_dynamic
rviz2
```

RViz에서 **TF**를 추가한다. Fixed Frame이 `hello_base_link`이면 몸체가 화면 기준에 고정되어 오도메트리 원점 쪽이 움직인다. `hello_odom`으로 바꾸면 몸체와 센서가 원을 그리는 모습을 볼 수 있다.

> **수업에서 강조한 점**  
> 좌표에는 숫자와 기준 프레임이 함께 필요하다. RViz의 Fixed Frame을 바꿀 때는 어느 원점과 축을 화면에 고정했는지부터 확인한다.  
> — 교수 설명 · 전사 6-1, 55~69줄과 121~129줄

## 2. 가짜 LaserScan에서 정사각형 찾기

수업에서는 가상의 라이다 스캔을 발행했다. 처음에는 빔 개수와 간격을 알려주지 않았고, RViz를 보기 전에 터미널에 출력한 좌표를 종이에 그려 모양을 맞혔다.

```bash
# Ubuntu Bash · 수업 실습의 도메인 99 예시
export ROS_DOMAIN_ID=99
ros2 topic echo /scan --once --qos-reliability best_effort
```

`export`는 현재 터미널에 적용된다. 송신 노드와 수신 노드가 같은 도메인에 있어야 하며, 실습 도중 도메인 번호가 바뀌면 사용 중인 터미널마다 맞춘다.

1. `/scan`을 구독하고 **스캔이 들어올 때** `scan_callback()`을 실행한다. 앞 실습의 리스너는 0.5초마다 점 하나를 변환했고, 이번에는 새 스캔이 계산을 시작하는 신호다.
2. `ranges[i]`에서 거리 $r_i$를 읽는다. $i$번째 빔 각도는 $\theta_i=\text{angle\_min}+i\times\text{angle\_increment}$다. NaN, 무한대, 유효 거리 범위 밖의 값은 건너뛴다. 빔 번호 $i$는 원래 배열의 번호를 사용한다.
3. 라이다 기준으로 $x=r_i\cos\theta_i$, $y=r_i\sin\theta_i$, $z=0$을 구한다. `PointStamped`에 스캔의 기준 프레임과 시각을 담고, TF로 `hello_base_link` 또는 `hello_odom` 기준으로 바꾼다.
4. 빔 번호와 XYZ를 로그에 출력한다. 수업 스캔에는 **8개 빔**이 있었고 간격은 **45°**였다. 높이는 같고 평면의 윤곽은 정사각형이었다. 마지막에 RViz의 TF와 LaserScan을 켜 화면과 비교했다.

**계산 예시** · 첫 빔이 0°이고 거리가 1 m이면 라이다 기준 점은 `(1, 0, 0)`이다. `hello_base_link` 기준으로는 센서 위치 `(0.2, 0.3, 1.0)`을 더해 `(1.2, 0.3, 1.0)`이 된다.

## 3. TurtleBot3가 지나가면서 본 점 쌓기

수업의 `lidar_mapper.py`는 스캔을 `odom`으로 변환해 리스트에 담고, 최근 2,000점을 `/lidar_points`에 `MarkerArray`로 발행한다. 현재 스캔은 RViz의 **LaserScan**에서, 지나오면서 본 점은 **MarkerArray**에서 확인한다. 로봇이 움직여도 같은 벽의 점이 비슷한 자리에 쌓이는지 본다.

```bash
# Ubuntu Bash · 수업의 TurtleBot3 World 실행
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 별도 터미널 · 프로젝트의 tf_mapping 완성본으로 재현하는 예
ros2 run 4_transform tf_mapping --ros-args \
  -p target_frame:=odom -p use_sim_time:=true -p log_points:=false

# 별도 터미널 · RViz
rviz2 --ros-args -p use_sim_time:=true
```

RViz에서 Fixed Frame을 `odom`으로 두고 `LaserScan → /scan`, `MarkerArray → /lidar_points`를 설정한다. 수업에서는 전날의 탈출 주행 코드로 로봇을 움직였다. 화면 기준을 `base_link`로 바꾸면 로봇은 화면에 고정되고 누적 점이 함께 움직여 보인다.

**다음 실습으로 이어지는 점** · 점 누적은 TF가 알려 준 위치에 거리 끝점을 쌓는 작업이다. 오도메트리에 오차가 쌓이면 같은 벽도 다른 곳에 찍힌다. SLAM에서는 스캔 정보를 사용해 로봇의 자세를 보정하면서 격자 지도도 갱신한다.

---

## 4. SLAM으로 위치와 지도를 함께 구하기

**SLAM(Simultaneous Localization and Mapping)**은 로봇의 자세와 지도를 동시에 추정하는 방법이다. 지도를 그리려면 현재 관측을 지도 어디에 놓을지 알아야 하고, 지도에서 내 위치를 찾으려면 현재 관측과 비교할 지도가 있어야 한다. 수업에서는 이 관계를 **닭과 달걀 문제**로 설명했다.

- **오도메트리**는 출발 기준에서 얼마만큼 이동하고 회전했는지 추정한다. 바퀴가 케이블에 걸리거나 미끄러지면 바퀴 회전과 실제 이동이 달라지고, 방향 오차도 이동하면서 계속 누적된다.
- **위치 추정(Localization)**은 지도 위에서 로봇이 어디에 있고 어느 방향을 보는지 알아내는 일이다. 평면에서는 자세를 `(x, y, yaw)`로 나타낼 수 있다. 수업의 위치 추정 예제는 초기 자세를 알고 시작하며, 이동 중 로봇을 들어 옮기는 **로봇 납치 문제**는 기본 가정에서 제외했다.
- 수업에서는 2D LiDAR와 바퀴 이동 정보를 사용했다. 출력은 로봇 자세와 **2D 점유 격자 지도**다. 입력 센서에 따라 카메라를 쓰는 Visual SLAM도 소개했다.

### SLAM Toolbox에서 지도 보기

```bash
# Ubuntu Bash · TurtleBot3 World를 실행해 둔 상태
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true

# 별도 터미널 · 현재 위치에 TF 트리 PDF 생성
ros2 run tf2_tools view_frames
```

RViz에서 **Map**을 추가하고 토픽을 `/map`으로, Fixed Frame을 `map`으로 둔다. 회피 주행 코드를 실행하면 로봇이 새 구역을 관측할 때 지도가 갱신된다. TF 결과에서는 `map → odom → base_footprint → base_link → base_scan`의 연결을 살폈다. `map → odom`은 스캔과 지도를 대조해 얻은 전역 보정을 담고, `odom`은 주행 중 이어지는 로컬 기준으로 쓰인다. [SLAM Toolbox Jazzy 온라인 실행 파일](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/launch/online_async_launch.py)

**온라인·오프라인**은 주행 중에 처리하는지, 기록을 모아 나중에 처리하는지의 구분이다. **동기·비동기**는 들어온 스캔을 어떤 방식으로 처리할지의 구분이다. 수업에서는 주행 중 스캔을 처리하는 **Online Async** 모드를 실행했다.

## 5. 바퀴와 라이다로 얼마나 움직였는지 구하기

### 휠 오도메트리 · 두 바퀴 이동거리에서 자세 계산

**차동 구동(Differential Drive)**은 좌우 바퀴 이동량의 차이로 회전한다. 두 바퀴가 같은 거리만큼 구르면 직진하고, 같은 크기로 서로 반대 방향으로 구르면 제자리에서 돈다.

1. 바퀴 반지름이 $r$이고 1회전당 $N$틱인 엔코더에서 $n$틱 움직였으면 거리는 $2\pi r(n/N)$이다. 한 바퀴가 10틱이면 1틱은 36°다. 바퀴 회전량을 rad로 받는 시뮬레이터에서는 호의 길이 $r\Delta\phi$를 사용한다.
2. 왼쪽·오른쪽 바퀴 거리 $d_L$, $d_R$과 바퀴 사이 거리 $L$을 쓰면, 중심이 움직인 호의 길이는 $\Delta s=(d_L+d_R)/2$, 방향 변화는 $\Delta\theta=(d_R-d_L)/L$이다.
3. **수업 식 정리** · 한 구간에서 바퀴 속도가 일정하면 회전 반지름은 $R=\Delta s/\Delta\theta$다. 로봇의 출발 자세를 기준으로 $\Delta x=R\sin\Delta\theta$, $\Delta y=R(1-\cos\Delta\theta)$를 구한다. **보충** · $\Delta\theta=0$이면 직진이므로 로컬 변화량은 $(\Delta s,0)$이다. 지도 기준으로 누적할 때는 출발 yaw에 맞춰 이 변화량을 회전시킨다.

### 스캔 정합 · 벽을 두 번 봤을 때의 차이

- **Scan-to-Scan**은 이전 스캔과 현재 스캔에서 겹치는 구조를 맞춘다. 두 스캔 사이의 이동·회전을 추정해 LiDAR 오도메트리에 쓸 수 있다.
- **Scan-to-Map**은 오도메트리로 예상 자세를 구한 뒤 현재 스캔과 지도에서 예상되는 관측을 비교해 지도 기준 자세를 보정한다.

**ICP(Iterative Closest Point)**는 두 점 집합을 맞추는 방법이다. 현재 변환에서 각 점에 가까운 대응점을 찾고, 점 집합의 중심을 빼서 회전을 구한 다음 중심의 차이로 평행이동을 구한다. 변환을 적용한 뒤 대응점을 다시 찾는 과정을 오차가 수렴하거나 최대 반복 횟수에 닿을 때까지 반복한다.

1. **대응점이 이미 보이는 수업 예시**에서는 한 점 집합이 다른 점 집합에 비해 +90° 돌아가 있었다. 각 집합에서 평균점(중심)을 빼고, 중심을 뺀 대응 좌표로 만든 행렬을 **SVD(특이값 분해)** 한다.
2. 분해 결과에서 회전행렬 $R$을 구한다. +90° 회전이면 첫 열이 `(0, 1)`이다. 원래 평균점이 $\bar p,\bar q$이면 이동량은 $t=\bar q-R\bar p$다. 이 예시의 이동량은 0이었다.
3. 실제 스캔에서는 어느 점끼리 대응하는지 모르므로 가까운 점을 매번 다시 찾는다. 긴 직선 복도는 앞으로 가도 양쪽 벽의 모양이 비슷하고, 센서의 측정 범위 때문에 두 스캔이 일부만 겹칠 수 있다. 이런 곳에서는 정합 결과가 불안정해진다.

## 6. 위치 후보를 확률로 다루기

### 베이즈 추정과 칼만 필터

- **예측(Prediction)** · 이전 추정과 이동 모델로 현재 상태를 먼저 예측한다.
- **갱신(Update)** · 새 센서 측정이 오면 예측과 측정의 차이를 보고 추정을 보정한다. 수업의 농구공 영상에서는 가려진 동안 공이 계속 움직일 위치를 예측하고, 다시 보일 때 관측을 반영했다.
- **보충** · 기본 칼만 필터는 선형·가우시안 모델에서 평균과 공분산으로 불확실성을 나타낸다. 대칭인 복도의 서로 다른 두 위치처럼 떨어진 후보가 동시에 유력할 때는 여러 위치에 파티클을 분포시켜 후보를 표현할 수 있다.

### 파티클 필터와 AMCL

몬테카를로는 많은 표본을 써서 확률을 근사하는 방법이다. 수업에서는 인형 뽑기를 4번 시도해 한 번 성공한 비율 25%로 기계의 실제 성공 확률을 확정하기 어렵다는 예를 들었다. 파티클 필터에서는 각 표본이 로봇의 가능한 자세 하나다.

1. **초기화** · $N$개의 자세 후보를 뿌리고 각 가중치를 $1/N$로 둔다. 수업에서는 지도 전체에 뿌리는 경우를 설명했고, 시연 영상에서는 알려진 초기 자세 주변에 뿌렸다.
2. **예측** · 오도메트리로 각 후보를 움직이고, 미끄러짐이나 센서 오차를 반영하도록 이동량과 회전량에 조금씩 차이를 준다.
3. **갱신** · 후보 자세에서 지도상으로 보일 스캔과 실제 스캔을 비교해 가중치를 매기고, 합이 1이 되도록 정규화한다.
4. **재표본화(Resampling)** · 가중치가 높은 후보가 더 자주 뽑히게 하고 중복도 허용한다. 수업에서는 가장 높은 사후확률의 후보를 고르는 방법을 MAP 추정의 예로 들었다.

**후보가 사라지는 문제** · 대칭 구조에서 우연히 한 후보가 반복해서 뽑히면 다른 위치의 가능성이 사라질 수 있다. 수업에서는 지터링(복제된 후보에 작은 변화 추가), 누적 분포를 이용한 systematic resampling, 가중치가 얼마나 쏠렸는지 보여 주는 **ESS(유효 표본 수)**, 새로운 후보 추가를 살펴봤다.

**AMCL(Adaptive Monte Carlo Localization)**은 지도 위에서 파티클로 로봇 위치를 추정한다. 수업 영상에서는 벽과 스캔이 잘 맞으면서 후보가 모였고, 열린 공간에 들어가자 후보 분포가 넓어졌다. **보충** · ESS는 수업에서 소개한 재표본화 판단 기준이다. ROS 2 Jazzy의 Nav2 AMCL은 새 표본이 차지하는 자세 구간을 바탕으로 표본 수 한도를 계산한다. [Nav2 Jazzy AMCL 표본화 구현](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_amcl/src/pf/pf.c)



