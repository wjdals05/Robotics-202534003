# 최종 프로젝트 2번 검증 기록

기준일은 2026-12-13 KST다. 아래의 이전 주행 수치는 개선 전 로그에서 확인했다.

## 사용한 Ubuntu 환경

| 항목 | 확인 결과 |
| --- | --- |
| 호스트 | Ubuntu 22.04.5 LTS, ROS 2 Humble 설치 |
| 기존 시연 진입점 | `~/Documents/git/Robotics-202534003/final_project/robot_navigation/scripts/mapping.sh` |
| 기존 Jazzy 런타임 | `~/.local/share/robotics-item2/jazzy`가 Bubblewrap으로 같은 폴더의 `rootfs`를 실행한다. 루트 파일시스템은 Ubuntu 24.04.5 LTS이며 ROS 2 Jazzy와 Gazebo Sim 8.15.0을 확인했다. |
| 시뮬레이션 설정 | `ROS_DOMAIN_ID=82`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_PARTITION=item2-82`, `GZ_IP=127.0.0.1`이 기본값이다. |
| 시연 구성 | TurtleBot3 Burger, `custom_world.world`의 월드 이름 `dqn`, SLAM Toolbox 온라인 비동기 매핑, `final_config.rviz`. `/sim_bridge`의 `/cmd_vel` 구독 형식은 `geometry_msgs/msg/TwistStamped`다. |
| 증거 | `~/.local/share/robotics-item2/cache/ros/.ros/log/2026-12-13-04-27-26-289582-wjdals-950QDB-2/launch.log`에 Gazebo, 로봇 스폰, ROS 브리지, SLAM Toolbox, 기존 `simple_escape`, RViz2의 실행이 기록돼 있다. 같은 로그 디렉터리에 있던 `python3_52_1797103647130.log`에서 주행 수치를 추출했다. |

기존 런처를 기준으로 교체본을 준비했다. 이번 작업에서 Docker 컨테이너를 시작하거나 ROS를 재설치한 작업은 없다.

## 변경 파일

| 경로 | 변경 |
| --- | --- |
| `robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py` | 바탕화면 배포본에 기존 `/set_driving`과 `autostart`를 연결했다. ROS 시각으로 FSM 시간을 계측하고, 발행자 충돌에 대비해 개선 제어기의 주행을 비활성화한다. 상태 전이와 오도메트리 위치, 지도 관측 면적을 기록한다. |
| `robot_navigation/colcon_ws/src/final_project/setup.py` | 개선 제어기 실행 항목을 등록했다. |
| `robot_navigation/colcon_ws/src/final_project/launch/mapping.launch.py` | 기본값 `fixed`와 비교용 `baseline` 중 제어기 하나를 실행한다. |
| `robot_navigation/scripts/mapping.sh` | `inspect` 명령으로 토픽 형식과 발행자·구독자를 확인할 수 있다. |
| `README.md`, `docs/images/item2_fixed_fsm.png`, `docs/item2_validation.md` | 제출 설명, 상태 전이 그림, 검증 근거와 재현 순서를 갱신했다. |

바탕화면 원본 배포본의 SHA-256은 `8dc1978370adaf9d21c696c01970b45dc61487b3a6fdca9f095c47df63c3aea1`이다. 통합 제어기 SHA-256은 `14749c95843c2114f162f7b2f4004eadb36c1369749f13856dc28eae22215d90`이다. 시험 대상 월드 SHA-256은 `6d71a7f9ff4f6b67dd1c89864ea1855e88f81bdaaeea8af887c31052f83ea01c`이다.

## 검증 결과

| 항목 | 상태와 근거 |
| --- | --- |
| 개선 코드 적용 위치 | 기존 Git 작업 폴더와 바탕화면은 이 세션에서 읽기 전용이었다. 별도 작업 사본에 통합했고, 기존 작업 폴더에 적용 가능한 패치를 만들었다. |
| 패키지 빌드와 launch | **확인.** 기존 Jazzy 루트 파일시스템에서 `colcon build --packages-select final_project --symlink-install` 성공. `--show-args`에 기본 `fixed`와 선택값 `baseline` 표시. 개선 launch 시작 로그에서 제어기 실행 항목은 `simple_escape_fixed` 하나다. |
| 개선 제어기 로직 | **모의 검사 6건 통과.** 실제 Jazzy 메시지 클래스와 모의 Node로 대기·출발·정지, 발행자 충돌, 장애물 회전과 데이터 지연 정지, 반복 방문에서 0.75 m 탈출 전진, 후방 차단과 4회째 실패 시 STOP, 지도 관측 면적 계산을 확인했다. |
| 기존 영상 문제 | **이전 녹화 확인.** `Screencast from 2026년 12월 13일 04시 29분 25초.webm`에서 화면 왼쪽 상단 모서리와 보라색 가로 장애물 사이를 반복 방문했다. 기존 로그 기준 약 59초에 18.12 m², 약 168초에 18.20 m²였다. |
| 개선 상태의 라이브 ROS 그래프 | **미검증.** 두 launch 모두 `getifaddrs: Operation not permitted` 및 `Socket creation failed`가 발생했다. `/cmd_vel`의 실제 발행자 수와 센서 연결은 데스크톱에서 재확인해야 한다. |
| 반복 구간 탈출 및 새 지도 갱신 | **미검증.** 위 소켓 제한으로 Gazebo 서버와 브리지가 종료되어 주행을 시작할 수 없었다. |
| 두 창 표시 및 녹화 | **미검증.** RViz2는 `qt.qpa.xcb: could not connect to display`로 종료됐고 세션에서 기존 X11·Wayland 소켓 연결도 허용되지 않았다. 개선 시연 영상은 미촬영이다. |

## Ubuntu 데스크톱에서 실제 검증

1. 첫 번째 터미널에서 README 순서대로 `mapping.sh prepare`를 실행하고, 두 번째 터미널에서 `mapping.sh inspect`를 실행한다. `/cmd_vel`에 `/simple_yaw_obstacle_avoider` 발행자 1개와 `/sim_bridge` 구독자가 있고 둘 다 `TwistStamped`인지 확인한다. `/scan`, `/odom`, `/clock`, `/map` 발행을 확인한다.
2. Gazebo 왼쪽과 RViz2 오른쪽을 함께 보이게 하고 RUN 시작 시각을 기록한다. `mapping.sh start` 후 같은 월드와 초기 위치에서 약 170초를 관찰한다. 비교용 재주행이 필요하면 실행을 완전히 끝낸 뒤 `prepare controller:=baseline`으로 반복한다.
3. 왼쪽 상단 모서리와 보라색 가로 장애물 사이 진입 시각, 이탈 시각과 위치를 영상과 로그에서 대조한다. 반복 감지 시 `ESCAPE_BACK: repeated odometry cells`, `ESCAPE_TURN`, `ESCAPE_FORWARD`, `MOVE: escaped`의 순서와 각 상태의 오도메트리 좌표를 확인한다. 개선 경로가 해당 구간을 처음부터 피한 경우에는 그 사실을 영상에 남기고, 반복 방문 FSM 검증은 별도로 기록한다.
4. 개선 성공은 반복 구간을 실제로 벗어나고, 이전에 비어 있던 지도 구역이 갱신되는 장면으로 확인한다. `DEMO`의 지도 면적만 늘거나 0.75 m 로그만 나온 경우에는 반복 구간 이탈 증거를 추가로 확보한다. 개선 주행 로그에 `STOP`이나 같은 통로 재진입이 보이면 위치, 마지막 상태, 전방 차단 여부를 기록한다.
5. `mapping.sh stop`, `mapping.sh save item2_fixed_map`으로 주행을 마무리한다. 녹화 파일에서 왼쪽 반복 구간, Gazebo와 RViz2 동시 화면, 지도 갱신이 재생되는 것을 확인한 뒤 제출용 MP4로 저장한다.

이 제어기의 반복 검출은 오도메트리 격자에 기반한다. 0.75 m는 상태 전환을 위한 변위 기준이며, 장애물이 가까운 구역의 실제 통과에는 로봇 형상과 방향도 영향을 준다.
