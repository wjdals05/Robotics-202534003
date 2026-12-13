# ESP32와 LiDAR를 이용한 장애물 회피 로봇

2D LiDAR로 주변 거리를 측정하고, ESP32로 네 바퀴를 제어해 장애물을 피하며 주행하는 로봇이다. 전방 장애물 앞에서 정지하는 1차 코드부터 좌우 회전과 후진을 포함한 6차 코드까지 실험했으며, 최종 버전에서 장애물 회피 주행에 성공하였다.

[주행 결과](#최종-주행-결과) · [의사코드](#의사코드) · [최종 Arduino 코드](./project_code/project1_demo6/project1_demo6.ino)

## 최종 주행 결과

의자와 물건이 놓인 실내 공간에서 최종 코드의 장애물 회피 주행을 확인하였다.

| 주행 시작 · 약 2초 | 장애물 주변 · 약 9초 | 이후 주행 · 약 17초 |
| :---: | :---: | :---: |
| ![주행 시작 장면](./project_result/robot_start.jpg) | ![장애물 주변을 주행하는 장면](./project_result/robot_turn.jpg) | ![회피 이후 주행 장면](./project_result/robot_later.jpg) |

[최종 주행 영상 보기 (MP4, 약 21초)](./project_result/project1%20.mp4) · [주행 GIF 보기 (GitHub 이슈 #1)](https://github.com/wjdals05/Robotics-202534003/issues/1)

## 의사코드

### Algorithm 1 · LiDAR 기반 장애물 회피

LiDAR 패킷을 읽고 주행 상태를 갱신한다. 가까운 장애물을 감지하거나 센서 수신이 끊기면 정지한다.

![Algorithm 1. LiDAR 기반 장애물 회피 의사코드](./pseudocode_algorithm_1.png)

<details>
<summary>의사코드 텍스트 보기</summary>

```text
Require: LiDAR, four-wheel motors; distances in mm, time in ms
 1: procedure ObstacleAvoidance
 2:    Initialize(LiDAR, Motors)
 3:    motion ← STOPPED, previousAngle ← −1
 4:    scanning, backedUp ← false
 5:    turnLeft ← true
 6:    START_PWM ← 200
 7:    Fs ← [145°, 215°]
 8:    Bs ← [325°, 360°) ∪ [0°, 35°]
 9:    while true do
10:       t ← Millis
11:       if SensorTimeout(t, 150, 400) then
12:           SetMotion(STOPPED, t)
13:           ResetScan
14:           backedUp ← false
15:       else if MotionExpired(t, 350, 400) then
16:           SetMotion(STOPPED, t)
17:       else if BoostExpired(t, 160) then
18:           ApplyNormalPWM(160, 175, 150)
19:       end if
20:       P ← ReadValidPacket
21:       if P = INVALID then
22:           continue
23:       end if
24:       lastPacket ← t
25:       for (θ, d) in DecodePoints(P) do
26:           if previousAngle − θ > 180 then
27:               if scanning then
28:                   FinishScan(t)
29:               end if
30:               StartScan(t, motion = STOPPED)
31:           end if
32:           previousAngle ← θ
33:           if scanning ∧ 0 < d ≤ 12000 then
34:               UpdateSectorDistances(d)
35:               UpdateSectorDistances(θ, d)
36:               hit ← (motion = FORWARD ∧ θ ∈ Fs ∧ d ≤ 350)
37:               hit ← hit ∨ (motion = REVERSING ∧ θ ∈ Bs ∧ d ≤ 350)
38:               if hit ∨ (motion = TURNING ∧ d ≤ 220) then
39:                   SetMotion(STOPPED, t)
40:               end if
41:           end if
42:       end for
43:    end while
44: end procedure
```

</details>

### Algorithm 2 · 스캔 결과에 따른 주행 방향 결정

한 바퀴 스캔이 끝날 때 전방과 좌우, 후방의 거리를 확인해 전진, 회전, 후진, 정지 중 다음 동작을 선택한다.

![Algorithm 2. 스캔 결과에 따른 주행 방향 결정 의사코드](./pseudocode_algorithm_2.png)

<details>
<summary>의사코드 텍스트 보기</summary>

```text
 1: procedure FinishScan(t)
 2:    latest ← scan, lastScan ← t
 3:    F, L, R, B ← GetValidDistances(latest)
 4:    dmin ← latest.nearest
 5:    if motion ≠ STOPPED then
 6:        bad ← (motion = FORWARD ∧ F < 0)
 7:        bad ← bad ∨ (motion = REVERSING ∧ B < 0)
 8:        if bad ∨ (motion = TURNING ∧ dmin = 0) then
 9:            SetMotion(STOPPED, t)
10:        end if
11:        return
12:    end if
13:    if ¬scanStartedStopped ∨ F < 0 then
14:        return
15:    end if
16:    canLeft ← (dmin > 220) ∧ (L > 220)
17:    canRight ← (dmin > 220) ∧ (R > 220)
18:    if F > 450 ∧ (¬backedUp ∨ (¬canLeft ∧ ¬canRight)) then
19:        backedUp ← false
20:        SetMotion(FORWARD, t)
21:    else if canLeft ∨ canRight then
22:        if ¬canRight ∨ (canLeft ∧ L > R + 100) then
23:            turnLeft ← true
24:        else if ¬canLeft ∨ (canRight ∧ R > L + 100) then
25:            turnLeft ← false
26:        end if
27:        backedUp ← false
28:        SetMotion(TURNING, t)
29:    else if B > 450 then
30:        backedUp ← true
31:        SetMotion(REVERSING, t)
32:    else
33:        SetMotion(STOPPED, t)
34:    end if
35: end procedure
```

</details>

위 Algorithm 1은 34~35행에서 같은 함수 이름을 사용한다. 최종 코드의 `processPoint()`는 전체 관측 최소 거리와 방향별 최소 거리를 각각 갱신한다.

## 개발 환경

| 항목 | 사용 환경 |
| --- | --- |
| 제어 보드 | ESP32 |
| 개발 도구 | Arduino IDE |
| 개발 언어 | Arduino C++ |
| 센서 | 2D LiDAR (UART 통신) |
| 구동 방식 | 4개의 모터, PWM 제어 |
| 최종 코드 | [project1_demo6.ino](./project_code/project1_demo6/project1_demo6.ino) |

## 최종 코드 동작 원리

### LiDAR 데이터 처리

LiDAR에서 받은 47바이트 패킷의 CRC를 검사한 뒤, 패킷에 포함된 12개 측정점의 각도와 거리를 계산한다. 한 바퀴의 스캔 데이터를 이용해 전방, 좌측, 우측, 후방의 최소 거리를 구한다.

| 방향 | 각도 범위 |
| --- | --- |
| 전방 | 145° ~ 215° |
| 좌측 | 55° ~ 125° |
| 우측 | 235° ~ 305° |
| 후방 | 325° ~ 360° 미만, 0° ~ 35° |

각 방향을 다시 3개의 구간으로 나누고, 모든 구간에서 유효한 거리값을 얻었을 때 해당 방향의 거리 정보를 사용한다. 거리값이 없거나 유효하지 않으면 해당 방향은 확인되지 않은 것으로 판단한다.

### 상태 머신 (State Machine)

최종 코드는 로봇의 상태를 4개로 나누었다.

| 상태 | 동작 |
| --- | --- |
| `STOPPED` | 정지하고 새 스캔으로 다음 동작 판단 |
| `FORWARD` | 전진, 전방 장애물이 350 mm 이하이면 정지 |
| `TURNING` | 좌회전 또는 우회전, 최대 350 ms |
| `REVERSING` | 후진, 최대 400 ms |

```mermaid
flowchart TD
    A[정지 후 새 LiDAR 스캔] --> B{전방 데이터 유효?}
    B -- 아니오 --> A
    B -- 예 --> C{전진 조건 충족?}
    C -- 예 --> D[전진]
    C -- 아니오 --> E{회전 공간 확보?}
    E -- 예 --> F[좌회전 또는 우회전]
    E -- 아니오 --> G{후방 450mm 초과?}
    G -- 예 --> H[후진]
    G -- 아니오 --> A
    D -- 장애물 감지 또는 데이터 오류 --> A
    F -- 회전 종료 또는 안전 정지 --> A
    H -- 후진 종료 또는 안전 정지 --> A
```

전방 거리가 450 mm를 초과하면 전진할 수 있다. 다만 후진 직후에는 다시 같은 장애물로 이동하지 않도록 회전이 가능하면 회전을 우선한다. 회전할 때에는 전체 관측 최소 거리와 회전 방향의 최소 거리가 모두 220 mm를 초과해야 한다. 좌우 모두 회전할 수 있다면 거리 차이가 100 mm를 초과할 때 더 넓은 방향을 선택하고, 그렇지 않으면 이전 회전 방향을 유지한다. LiDAR 데이터가 일정 시간 들어오지 않으면 모터를 정지시킨다.

### PWM 및 거리 설정

| 변수 | 설정값 | 의미 |
| --- | ---: | --- |
| `START_PWM` | 200 | 출발 시 160 ms 동안 적용 |
| `DRIVE_PWM` | 160 | 전진 속도 제어 |
| `TURN_PWM` | 175 | 회전 속도 제어 |
| `REVERSE_PWM` | 150 | 후진 속도 제어 |
| `STOP_MM` | 350 mm | 전진·후진 중 정지 기준 |
| `CLEAR_MM` | 450 mm | 전진·후진 시작 판단 기준 (초과) |
| `TURN_GUARD_MM` | 220 mm | 회전 가능 판단 및 회전 중 정지 기준 |
| `PACKET_TIMEOUT_MS` | 150 ms | 패킷 수신 중단 시 정지 |
| `SCAN_TIMEOUT_MS` | 400 ms | 스캔 지연 시 정지 |

## 코드 수정 과정

| 버전 | 구현 내용 | 실험 결과 |
| --- | --- | --- |
| [1차](./project_code/project1_demo/project1_demo.ino) | 전방 장애물 감지 및 정지 | 장애물이 있으면 정지하지만 피하지 못함 |
| [2차](./project_code/project1_demo2/project1_demo2.ino) | 좌우 회전 및 후진 추가 | 공중에서는 모터가 돌아가지만 바닥에서는 주행하지 못함 |
| [3차](./project_code/project1_demo3/project1_demo3.ino) | 주변 거리 판단과 회피 로직 수정 | 2차와 같은 문제 발생 |
| [4차](./project_code/project1_demo4/project1_demo4.ino) | 초기 PWM 증가 및 스캔 방식 수정 | 첫 번째 장애물은 피했지만 이후 회피하지 못함 |
| [5차](./project_code/project1_demo5/project1_demo5.ino) | 반복 회피 문제 개선 시도 | 컴파일 오류, 중괄호 수정 후에도 실행 실패 |
| [6차](./project_code/project1_demo6/project1_demo6.ino) | 상태 전환 및 거리 판단 방식 단순화 | 최종 장애물 회피 주행 성공 |

### 1차 — 장애물 감지 및 정지

먼저 LiDAR에서 전방 거리를 받아와 장애물이 있는지 판단하도록 하였다. 전방에 350 mm 이하의 장애물이 있으면 모터를 정지시키고, 전방 공간이 450 mm를 초과하면 다시 전진하도록 하였다. 장애물 앞에서 정지하는 것은 가능했지만 방향을 바꾸는 기능이 없어서 장애물을 피해 갈 수 없었다.

### 2차 — 좌우 회전 및 후진 추가

정지만 하는 문제를 해결하기 위해 전방뿐만 아니라 왼쪽, 오른쪽, 후방의 거리도 확인하도록 수정하였다. 장애물이 있으면 공간이 더 넓은 방향으로 회전하거나 후진하도록 하였다. 하지만 로봇을 공중에 들었을 때는 모터가 돌아갔고, 바닥에 내려놓으면 제대로 움직이지 않았다. PWM 값이 100이었기 때문에 바닥의 마찰과 로봇의 무게를 이기기에 구동력이 부족했을 가능성이 있다고 생각하였다.

### 3차 — 장애물 판단 방식 수정

주변 360도를 12개 구간으로 나누어 거리를 확인하도록 수정하고, 회전과 후진 PWM 값을 높였다. 하지만 전진 PWM은 여전히 100이었고, 실제 실험에서도 2차와 동일하게 바닥에서 주행하지 못하였다. 당시 전류나 전압을 측정하지 않았기 때문에 PWM이 정확한 원인이라고 단정할 수는 없다.

### 4차 — 초기 구동력 개선

모터가 출발할 때 PWM을 200으로 설정하고, 160 ms 이후에는 전진 PWM을 160으로 낮추도록 수정하였다. 이 방식으로 초기 구동력을 높였고, 첫 번째 장애물을 회피하는 데 성공하였다. 그러나 그 이후에는 장애물을 제대로 피하지 못하였다.

코드를 다시 확인해 보니 한 방향의 70도 범위를 14개 구간으로 나누고 모든 구간에서 측정값이 있어야 유효한 거리로 판단하고 있었다. 또한 회피 후 회전을 기다리는 상태에서 조건을 충족하지 못하면 대기할 수 있는 구조였다. 이러한 조건이 반복 회피를 어렵게 했을 가능성이 있다고 판단하였다.

### 5차 — 컴파일 오류 및 수정 실패

4차에서 발생한 문제를 해결하기 위해 LiDAR의 거리 데이터 유효성 검사 조건을 완화하려고 하였다. 하지만 코드 실행 전 컴파일 과정에서 `applyPwm()` 함수의 중괄호 누락 오류가 발생하였다.

```text
error: expected '}' at end of input
```

중괄호를 수정한 뒤 다시 실행을 시도하였지만 정상적으로 동작하지 않았다. 남아 있는 5차 코드를 기준으로 중괄호 두 개를 추가하여 재검증한 결과, 문법 오류는 해결되었으나 다음과 같은 링크 오류가 발생하였다.

```text
undefined reference to `setup()'
undefined reference to `loop()'
```

5차 코드에는 Arduino의 초기 설정을 담당하는 `setup()`과 반복 실행을 담당하는 `loop()`가 없었고, LiDAR 데이터를 받아 장애물을 판단하는 나머지 함수들도 누락되어 있었다. 따라서 중괄호만 수정하는 것으로는 전체 프로그램을 실행할 수 없었다. 이에 5차 코드를 계속 수정하기보다 제어 구조를 정리한 6차 코드로 다시 실행하였다.

※ 위 링크 오류는 남아 있는 5차 원본 코드에서 재현한 결과이며, 당시 중괄호를 수정한 파일과 실제 Arduino IDE 오류 로그는 따로 남아 있지 않아 정확히 같은 오류였는지는 확인하지 못하였다.

### 6차 — 최종 장애물 회피 주행 성공

4차에서 사용한 초기 PWM 설정은 유지하고, 장애물을 판단하는 방법과 상태 전환을 단순하게 수정하였다. 방향별로 14개 구간을 확인하는 대신 3개 구간에서 각각 유효한 거리 데이터가 있는지 확인하였다. 또한 회전이나 후진이 끝나면 다시 정지한 상태에서 LiDAR 데이터를 새로 받아 다음 행동을 결정하도록 하였다.

이전 코드의 회피 횟수 제한을 없애고 같은 판단 과정을 반복하도록 하였다. 최종 실험에서는 장애물을 피해 주행하는 데 성공하였다.

## 코드 검증

현재 5차 파일은 4차의 스캔 처리와 5차에 남아 있던 PWM 설정을 바탕으로 누락된 함수를 복원한 버전이다. 아래 실패 기록은 복원 전 원본에 해당한다. 복원한 5차의 실물 주행은 확인하지 않았다.

실물 실험 결과와 별도로 Arduino 기능을 모의 구현한 PC의 C++ 환경에서 코드를 확인하였다. 1~4차 및 6차는 컴파일과 링크에 성공하였고, 5차는 중괄호 오류 및 필수 함수 누락으로 전체 빌드에 실패하였다.

6차 코드에 가상의 LiDAR 패킷을 넣어 다음 동작도 확인하였다.

| 확인한 동작 | 결과 |
| --- | --- |
| 전방에 장애물이 없을 때 전진 | 성공 |
| 출발 PWM 200에서 전진 PWM 160으로 변경 | 성공 |
| 첫 번째 장애물 회피 후 다시 전진 | 성공 |
| 두 번째 장애물 회피 후 다시 전진 | 성공 |
| 회전할 공간이 없을 때 후진 및 이후 회전 | 성공 |
| LiDAR 패킷 수신 중단 시 정지 및 복구 후 전진 | 성공 |
| CRC 오류 패킷 거부 및 전방 유효 데이터 부재 시 정지 | 성공 |

위 결과는 PC에서 모의 입력으로 확인한 결과이며, ESP32 전용 컴파일러를 이용한 펌웨어 빌드를 별도로 수행한 것은 아니다. 실제 주행 성공은 실물 실험과 첨부 영상에 근거한다.

### 5차 코드 복원 후 확인한 결과

Arduino CLI로 WEMOS D1 R32(ESP32 코어 4.0.0)를 선택해 1~6차를 각각 컴파일했다. 누락된 함수를 추가한 5차 코드도 컴파일되었다. 실제 주행에는 6차 코드를 사용하였다.

## 실행 방법

1. Arduino IDE에서 ESP32 보드 패키지를 설치하고 실제 사용하는 ESP32 보드와 포트를 선택한다.
2. [최종 스케치](./project_code/project1_demo6/project1_demo6.ino)를 `project1_demo6/` 폴더에서 연다.
3. LiDAR의 UART 연결(RX GPIO16, TX GPIO17)과 모터 드라이버, 전원 및 공통 GND를 확인한다.
4. Arduino IDE에서 Verify로 컴파일한 뒤 Upload하여 ESP32에 코드를 업로드한다.
5. Serial Monitor를 115200 baud로 설정하여 로봇의 상태와 거리값을 확인한다.
6. 바퀴를 띄운 상태에서 모터 방향을 확인한 후 넓은 공간에서 주행한다. 모터는 GPIO에 직접 연결하지 않고 드라이버를 사용한다.

여러 버전의 `.ino` 파일을 같은 스케치 폴더에 넣으면 함수나 변수 이름이 중복될 수 있다. ESP32의 정확한 세부 모델과 보드 코어 버전은 실제 사용 환경에 맞춰 확인해야 한다.

## 느낀 점 및 개선할 점

처음에는 장애물을 감지하면 정지하거나 방향만 바꾸면 된다고 생각하였다. 하지만 직접 실험해 보니 공중에서 모터가 돌아가는 것과 바닥에서 실제로 주행하는 것은 달랐고, 장애물을 한 번 피하는 것과 계속 피하면서 주행하는 것에도 차이가 있었다. 이번 프로젝트를 통해 모터의 초기 구동력과 LiDAR 데이터의 유효성, 그리고 회피 후 상태를 다시 판단하는 과정이 중요하다는 것을 알게 되었다.

최종 코드에서는 회전 시간을 350 ms로 고정했기 때문에 바닥의 마찰이나 배터리 상태에 따라 실제 회전 각도가 달라질 수 있다. 이후에는 IMU나 엔코더를 활용해 회전 각도를 확인하고, 다양한 장애물 배치에서 반복 실험을 진행해 보고 싶다.
