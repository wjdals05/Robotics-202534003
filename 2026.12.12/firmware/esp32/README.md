# ESP32 Wi-Fi 통신 실습

[실습 순서와 토픽](../../README.md) · [소스](main/main.cpp) · [초기 설정](sdkconfig.defaults)

수업 저장본의 `dependencies.lock`은 ESP-IDF 5.5.5와 micro-ROS 컴포넌트 24.0.0을 지정한다. ESP-IDF 개발 환경을 불러온 Ubuntu Bash에서 이 폴더로 이동한다.

```bash
idf.py menuconfig
idf.py build
```

메뉴에서 Wi-Fi 네트워크, 비밀번호, PC의 Agent IPv4 주소, 포트 8888을 설정한다. `0.0.0.0`은 미설정 상태다. 네트워크 정보는 로컬 `sdkconfig`에만 보관한다. 생성된 설정과 빌드 결과물은 커밋 대상에서 제외한다.

현재 펌웨어는 Wi-Fi를 사용한다. `esp32_serial_transport.c`는 UART 방식의 참고 코드다. `pytest_micro_ros.py`는 보드와 Agent가 준비된 상태에서 펌웨어의 노드 초기화 로그를 확인하는 테스트다. 실제 송수신은 PC 토픽과 보드 로그를 함께 확인한다.
