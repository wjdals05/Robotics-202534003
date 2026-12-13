# 5번 실제 로봇 자율주행 구현 보고서

작업일은 2026-12-13(KST)이다. 강사 과제 명세와 사용자 첨부 구현 가이드를 대조했다. 수정 대상은 기존 1·2번 문서 개선이 반영된 `FinalProject_Readme_Update`의 `final-project-readme-update` 브랜치(기준 커밋 `5b5539c`)다. 기존 과제의 ROS 코드, 지도, 영상과 Project02 BT는 그대로 보관했다. [강사 최종 과제 명세](https://github.com/kyu-rae-kim/GachonUniv-Robotics/blob/main/Final_Project/README.md)

## 변경 사항

아래 경로에서 **ROS 패키지**는 `final_project_nav/colcon_ws/src/final_project/`이고 **펌웨어**는 `final_project_nav/firmware/esp32/`이다.

| 파일 | 변경 전 | 변경 후 | 이유 | 검증 상태 |
|---|---|---|---|---|
| ROS 패키지 `final_project/encoder_odometry.py`, `odom_dynamic_tf.py`, `config/odom_params.yaml` | 시뮬레이터 Odometry 사용 | 좌우 누적 카운트 적분, 같은 시각의 `/odom` 및 TF, 끊김 감지, 실측 파라미터 검사 | PCB 로봇의 이동량을 엔코더로 산출 | PASS, 가상 카운트 |
| ROS 패키지 `urdf/pcb_robot.urdf`, `launch/pcb_robot_state_publisher.launch.py` | PCB 모델 없음 | 강사 원본 URDF 및 고정 TF 발행 | PCB의 바퀴 위치와 LiDAR 프레임 사용 | PASS, URDF 및 TF |
| ROS 패키지 `config/mapper_params_hardware.yaml`, `launch/hardware_mapping.launch.py` | `mapping.launch.py`가 Gazebo/Bridge와 SLAM 실행 | SLAM Toolbox, Encoder Odometry, 고정 TF, 선택 RViz를 실시간으로 실행 | 실제 센서를 이용해 지도 작성 | PASS, 가상 스캔의 지도 발행 |
| ROS 패키지 `config/nav2_params.yaml` | 실습용 Burger 설정 | 실기 TF, 저속 MPPI·Smoother, 두 costmap의 측정 footprint, Collision Monitor 최종 Twist | 실기에 맞게 위치 추정과 이동 명령 연결 | PASS, Jazzy lifecycle 및 토픽 연결. 실물 튜닝 NOT RUN |
| ROS 패키지 `final_project/hardware_launch.py`, `launch/nav_bringup_final.launch.py`, `launch/full_navigation.launch.py` | 실기 자율주행 진입점 없음 | 실측·지도·BT·RViz 경로 검사 후 Nav2와 RViz 실행. 기본 BT는 인자로 명시해서 선택 | 한 명령으로 저장 지도 기반 주행 준비 | PASS, 가상 지도 및 기존 Project02 BT |
| ROS 패키지 `setup.py`, `package.xml`, `test/test_encoder_odometry.py` | 회피 노드와 기존 리소스만 등록 | Odometry 실행 파일, URDF, 의존성, 계산 회귀 시험 추가 | 설치된 패키지에서 실행 검증 | PASS |
| `final_project_nav/colcon_ws/rviz/hardware_config.rviz` | 2번용 매핑 화면 | Map, Scan, RobotModel, Odometry, TF, 계획 경로, costmap, 초기 위치와 목표 도구 구성 | 실기 TF·위치추정·경로 확인 | PASS, RViz 프로세스와 ROS 노드 시작. 아래 렌더링 제약 참고 |
| 펌웨어 `main/main.cpp` | 별도 실습에 Int32 통신, 좌측 엔코더, 모터 제어 | 양쪽 엔코더, LiDAR, UDP micro-ROS, 모터 watchdog을 독립 태스크와 큐로 통합 | 주행 명령과 센서 상태를 분리해 처리 | PASS, ESP32 빌드. 실기 NOT RUN |
| 펌웨어 `main/lidar_scan.cpp`, `main/lidar_scan.hpp`, `test/test_lidar_scan.cpp` | UART 거리의 네 방향만 사용 | CRC, 전체 360개 각도 칸, 최소 커버리지, 누락 범위 NaN | SLAM과 장애물 검출에 전체 스캔 전달 | PASS, 호스트 C++ 시험. 실기 NOT RUN |
| 펌웨어 `CMakeLists.txt`, `main/CMakeLists.txt`, `main/Kconfig.projbuild`, `main/idf_component.yml`, `dependencies.lock`, `sdkconfig.defaults`, `app-colcon.meta`, `.gitignore` | 최종 프로젝트 내 ESP-IDF 펌웨어 없음 | 기존 24.0.0 잠금 파일과 새 하드웨어 메뉴, UDP 기본값, XRCE reliable history 설정 | 접속정보와 보정값을 현장에서 넣어 재현 | 빌드 결과는 검증 표 참고 |
| `README.md`, `docs/item5_implementation_report.md` | 5번 안내 없음 | 연결 구조, RTOS 코드 리뷰, 설치, 실측, 매핑, 파일 복사, 자율주행 절차와 검증 기록 | 재현 및 발표 준비 | PASS |

`worlds/`는 패키지 설치 목록에서 제외된다. PCB 모델은 [강사 URDF](https://github.com/kyu-rae-kim/GachonUniv-Robotics/blob/main/sample_code/ROS/urdf/pcb_robot.urdf)의 원본 blob `38295da…`와 해시가 일치한다.

## 설계와 현장 보정

- 모터·엔코더·LiDAR 작업을 독립적으로 실행한다. micro-ROS 태스크가 센서의 최신 값만 발행하며, 모터 태스크는 새 명령과 센서·연결 상태를 20 ms마다 확인한다. 명령 350 ms 또는 센서 400 ms가 지나면 PWM은 0이다. 이전 실습의 PWM 분배를 사용하므로 바퀴 속도 피드백 제어와 정지거리 평가는 별도의 실기 과제다.
- 엔코더는 UInt32 내부 카운터로 wrap을 정의하고 ROS로 signed Int32 비트 표현을 보낸다. PC에서 두 바퀴의 증분으로 적분한다. 첫 입력·장시간 단절 후에는 카운트 기준을 다시 세우며, 비정상 시간 간격과 카운트 점프는 적분하지 않는다. MCU 재부팅으로 카운트가 바뀌었더라도 변화량이 정상 범위 안이면 wrap 또는 움직임과 구별할 수 없다. 재부팅 후에는 로봇을 멈춘 상태에서 자세 및 초기 위치를 재확인한다.
- 실습 UART 예제의 `0x54/0x2C` 헤더와 230400 baud를 기준으로 제조사 규격의 CRC-8과 각도 단위를 적용했다. 360칸 중 최소 270칸 수신, 60칸 유효 거리, 30° 구간별 최소 12칸 수신을 시작 기준으로 사용한다. 실제 센서 모델과 회전율을 확인해 조정한다. [LDROBOT 패킷 문서](https://storage.googleapis.com/mauser-public-images/prod_description_document/2021/315/8fcea7f5d479f4f4b71316d80b77ff45_096-6212_a.pdf)
- 스캔은 raw 시계 방향을 ROS 반시계 각도로 바꾼다. 배열 순서와 센서 수집 순서가 반대이므로 `time_increment`는 음수다. 첫 배열 원소의 시각은 UART 도착, 패킷 내 각도 및 회전속도로 추정한 뒤 Agent 동기화 시각으로 바꾼다. 센서 자체 시계와 UART 큐 지연을 포함한 정밀 시각 보정은 실기에서 확인해야 한다. 스캔의 배열 크기를 감안해 reliable XRCE 전송과 8개 stream history를 설정했다. 실제 Wi-Fi에서 전송 지연과 누락률은 미측정이다. [micro-ROS XRCE-DDS 전송 설정](https://micro.ros.org/docs/tutorials/advanced/microxrcedds_rmw_configuration/)
- Nav2 실습의 MPPI critic, planner, costmap 및 collision 구성을 재사용했다. Controller·Behavior·Docking 출력은 `/cmd_vel_nav`, Smoother 출력은 `/cmd_vel_smoothed`, Collision Monitor 출력은 `/cmd_vel`이다. 앞의 세 경로는 Jazzy의 노드별 remap과 launch를 따르며 Docking도 같은 Smoother로 들어간다. [Jazzy Nav2 런치](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/launch/navigation_launch.py)
- 왼쪽 엔코더와 LiDAR RX는 수업의 후보 배선을 기본으로 노출했다. 오른쪽 A/B 핀, 양쪽 부호, LiDAR 유효 범위, ROS Domain ID 및 PWM 상한은 현장 확인 후 입력한다. PC에서도 바퀴 반지름·유효 간격·1회전 카운트·최대 카운트율과 footprint를 입력해야 한다. PCB 고정 TF의 LiDAR 오프셋과 yaw를 실제 장착과 비교한다.

## 검증 기록

Ubuntu 22.04 호스트의 Humble 설치와, 기존 실습용 Ubuntu 24.04 rootfs의 ROS 2 Jazzy를 확인했다. 패키지 동작 검증은 Jazzy의 독립 ROS Domain(139), localhost DDS, 가상 센서 발행기로 실행했다.

| 검증 | 결과 | 실행 및 핵심 관찰 |
|---|---|---|
| Python, YAML, XML, JSON, 공백 | PASS | Python 소스 컴파일, PyYAML 중복 키 검사와 ROS 노드 YAML 계층 확인, `ElementTree.parse`로 package/URDF, `git diff --check` 및 신규 텍스트 공백 검사 |
| ROS 패키지 빌드 | PASS | `colcon build --symlink-install --packages-select final_project`를 Jazzy에서 완료. Humble에서도 Python 패키지 빌드는 통과했으며, Nav2 런타임 검증은 Jazzy에서 수행 |
| CLI와 단위 시험 | PASS | `ros2 pkg executables final_project`에서 3개 실행 파일 확인. `ros2 launch final_project full_navigation.launch.py --show-args` 확인. `python3 -m pytest -q test`에서 14개 통과 |
| 실측값·경로 검사 | PASS | 기본 Odometry YAML로 노드 및 두 실기 런치가 측정값 오류를 출력했다. 누락 지도도 경로 오류 후 시작을 중단했다. |
| 가상 Mapping 및 Odometry | PASS | `hardware_mapping.launch.py`에서 SLAM Toolbox active, `/map`, `base_scan` 정적 TF, `map → odom` 및 `odom → base_footprint` 확인. 직진 변위, TF/Odometry 타임스탬프 일치, 카운트 점프·잘못된 배열·입력 중단 시 재기준화 확인 |
| 가상 Navigation | PASS | `full_navigation.launch.py`에 시험용 지도와 기존 `Project02/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml`을 주입했다. 초기 위치 입력 후 Nav2 핵심 lifecycle 노드와 RViz를 확인했다. 토픽 그래프에서 `/cmd_vel`의 유일한 발행자는 Collision Monitor였고 세 명령 경로 모두 Twist였다. `use_custom_bt:=false`로 기본 BT를 선택한 별도 실행에서는 `ComputePathToPose`가 경로를 반환했다. |
| ESP32 펌웨어 빌드 | PASS | ESP-IDF 5.5.5와 micro-ROS 컴포넌트 24.0.0으로 `idf.py build`를 실행했다. 저장소 기본 설정 이미지(0x2c500 바이트)와 임시 빌드용 설정으로 센서·모터·네트워크 경로를 모두 링크한 이미지(0xda4b0 바이트)가 각각 0x100000 바이트 앱 파티션에 들어갔다. 컴파일 전용 설정값은 장치 설정에 반영하지 않았다. |
| LiDAR CRC 및 스캔 조립 | PASS | 펌웨어 폴더에서 `g++ -std=c++17 -Wall -Wextra -Werror -pedantic -I main main/lidar_scan.cpp test/test_lidar_scan.cpp -o /tmp/item5-lidar-test` 후 실행. 정상·변조 CRC, 회전 주기, 축 방향, 빈 칸, 센서 가시 구간 누락을 검증했다. |
| LiDAR·Encoder·Agent 및 모터 watchdog 현장 연결 | BLOCKED | ESP32와 USB 포트, 실제 PCB 배선, LiDAR 모델, 엔코더 해상도·치수·통신 설정이 필요하다. |
| 실측 footprint, 최종 팀 BT 및 실제 목표 도착 | NOT RUN | 팀원이 통합한 최종 3·4번 설정과 Recovery 시험이 필요하다. 가상 통합 시험에는 기존 Project02 BT를 사용했다. |
| 실기 지도와 시연 영상 | NOT RUN | 현장 매핑 결과 `final_map.yaml`과 PGM, 실제 목표 도착과 정지를 기록한 `docs/videos/final_project.mp4`가 필요하다. |

Jazzy 시험의 가상 화면(Xvfb/OpenGL 소프트웨어 렌더러)에서 RViz 지도 shader 링크 경고가 기록됐다. ROS 지도 발행과 RViz 프로세스 실행을 확인했으며 실제 장비의 화면 렌더링은 현장 확인이 필요하다. Nav2는 AMCL 초기 위치를 받아야 global costmap을 활성화할 수 있다.

## 실기 검증 순서

[README 5번](../README.md#5-실제-로봇-맵핑과-자율주행)의 명령을 사용한다. 먼저 Agent, 센서 토픽 발행 주기, 좌우 부호를 확인한다. `ros2 run tf2_ros tf2_echo base_link base_scan`과 `ros2 run tf2_ros tf2_echo odom base_footprint`에서 TF를 확인한다. 바퀴를 띄운 상태로 모터 방향, 명령 정지, Agent 단절, LiDAR 입력 끊김에 대한 정지를 검증한다. 저속 이동으로 바퀴 치수를 보정한 뒤 지도를 생성하고, Nav2에서 초기 위치를 설정한다. 마지막으로 명령 경로와 가까운 목표에 대한 도착·정지를 확인하고 시연을 촬영한다.

이전 실습의 Git 추적 파일 `2026.12.12/firmware/esp32/sdkconfig` 및 `sdkconfig.old`에는 예시 기본값과 다른 Wi-Fi 비밀번호 설정이 있었다. 해당 값을 아직 사용 중이라면 교체한다. 새 펌웨어는 로컬 `sdkconfig`와 빌드 산출물을 무시하며 접속정보는 빌드 기본값에 들어가지 않는다.

추천 커밋 메시지

```text
Implement hardware navigation pipeline with encoder odometry and ROS 2 bringup
```
