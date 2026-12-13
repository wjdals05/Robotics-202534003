# 12월 12일 · ESP32와 ROS 2 토픽 통신

ESP32의 [main.cpp](firmware/esp32/main/main.cpp)는 1초마다 `/esp32_int32`에 0부터 증가하는 정수를 보낸다. PC가 `/esp32/cmd`로 보낸 정수는 보드의 직렬 로그에 표시된다. 두 토픽 모두 `std_msgs/msg/Int32`를 사용한다.

## 1. PC에서 Agent 시작

Ubuntu 24.04와 ROS 2 Jazzy를 쓰는 터미널에서 실행한다. Agent를 별도 워크스페이스에 설치했다면 그 환경도 불러온다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=13
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

## 2. 보드 설정과 빌드

[ESP-IDF 실습 안내](firmware/esp32/README.md)에 따라 보드를 설정한다. Wi-Fi와 Agent 주소는 각자 PC 환경에 맞춘다. 도메인은 노드를 찾는 범위이고 UDP 포트는 Agent가 기다리는 통신 창구다.

## 3. 양방향으로 확인

다른 Ubuntu 터미널에서 아래 명령을 실행한다. 첫 명령으로 정수를 수신하고 마지막 명령으로 42를 보낸다. 보드 로그에 `Received /esp32/cmd: 42`가 나오는지 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=13
ros2 topic echo /esp32_int32 --once
ros2 topic pub --once /esp32/cmd std_msgs/msg/Int32 "{data: 42}"
```

## 사용한 파일

- `Arduino/`의 엔코더, LiDAR, 원격 조종 파일은 각 기능을 따로 확인할 때 사용한 ESP-IDF 코드이다. 현재 빌드는 [main/CMakeLists.txt](firmware/esp32/main/CMakeLists.txt)가 선택한 파일만 사용한다.
- `micro_ros_setup`과 `uros/` 안의 외부 저장소는 커밋 참조만 남아 있다. 이 폴더만 복사하면 Agent가 설치되지 않는다. PC에서 `ros2 pkg prefix micro_ros_agent`로 설치 여부를 먼저 확인한다.
- 모터와 라이다를 함께 다루는 최종 실습은 [최종 프로젝트](../final_project/README.md)에서 확인한다.
