# 로보틱스 AI

202534003 김정민

## 프로젝트

- [Project 1. ESP32와 LiDAR를 이용한 장애물 회피](project1/README.md)
- [Project 2. 경로 계획과 위치 추정 실패 시 복구](Project02/README.md)
- [Final Project. 장애물 회피, 지도 작성, 좁은 통로 주행, 위치 복구와 실물 로봇 제어](final_project/README.md)

## 날짜별 실습

| 날짜 | 핵심 내용 | 코드에서 확인할 부분 |
| --- | --- | --- |
| [11/14](2026.11.14/README.md) | LED 점멸 | HIGH와 LOW를 합한 한 주기 |
| [11/15](2026.11.15/README.md) | 버튼, ADC, PWM, 서보 | 10비트 입력을 8비트 출력으로 변환 |
| [11/21](2026.11.21/README.md) | IMU, LiDAR, ROS 2 토픽 | 바이트 순서와 센서 단위, 발행과 구독 |
| [11/22](2026.11.22/README.md) | 좌표와 서비스 | 방향 입력, 누적 좌표, 사용자 정의 메시지 |
| [11/28](2026.11.28/README.md) | 장애물 회피 | 각도별 거리, 30° 회전과 코너 탈출 |
| [11/29](2026.11.29/README.md) | TF 변환 | 스캔 시각에 맞춘 점 좌표 변환 |
| [12/05](2026.12.05/README.md) | SLAM과 EKF | 지도 작성과 오도메트리 보정 |
| [12/06](2026.12.06/README.md) | Nav2와 비용 지도 | 전역 경로, 지역 제어, 복구 트리 |
| [12/12](2026.12.12/README.md) | ESP32와 micro-ROS | UDP Agent를 통한 양방향 통신 |

## 날짜별 ROS 2 패키지 빌드

Ubuntu 24.04의 Bash에서 ROS 2 Jazzy, colcon과 rosdep을 준비하고 저장소 루트에서 실행한다. Project02에는 같은 이름의 Gazebo와 Nav2 패키지가 있어 [프로젝트용 워크스페이스](Project02/README.md)에서 별도로 빌드한다. 최종 프로젝트도 자체 작업공간을 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
labs=("$PWD"/2026.{11.21,11.22,11.28,11.29,12.05,12.06})
mkdir -p "$HOME/robotics_class_ws"
cd "$HOME/robotics_class_ws"
rosdep install --from-paths "${labs[@]}" --ignore-src -r -y
colcon build --base-paths "${labs[@]}"
source install/setup.bash
ros2 pkg executables 1_pubsub
```

목록에 `publisher`, `processor`, `subscriber`, `talker`, `listener`가 보이면 [11/22의 키 입력 실습](2026.11.22/README.md)을 시작할 수 있다. 새 터미널에서도 Jazzy와 `$HOME/robotics_class_ws/install/setup.bash`를 차례로 불러온다.

Arduino 스케치는 같은 이름의 하위 폴더에서 하나씩 연다. ESP-IDF 펌웨어는 [12/12 안내](2026.12.12/firmware/esp32/README.md)를 따른다.
