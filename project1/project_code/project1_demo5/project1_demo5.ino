// 5차 실습의 남아 있던 PWM 코드와 4차 스캔 처리를 바탕으로 누락된 함수를 복원했다.
// 70°를 5°씩 나눠 측정 지점의 개수와 연속으로 비어 있는 구간을 함께 확인한다.

#include <Arduino.h>

#define LIDAR_RX 16
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

const uint8_t motorPins[] = {
    FR_IN1, FR_IN2, FL_IN1, FL_IN2,
    RR_IN1, RR_IN2, RL_IN1, RL_IN2
};
const bool reverseMotor[] = {false, false, false, false};  // FR, FL, RR, RL

// PWM은 0~255. 출발할 때만 잠깐 높이고 이후에는 각 동작의 PWM으로 내린다.
const int START_PWM = 200;
const int DRIVE_PWM = 160;
const int REVERSE_PWM = 150;
const int TURN_PWM = 175;
const uint32_t START_PWM_MS = 160;

const int STOP_MM = 350;
const int CLEAR_MM = 450;
const int TURN_GUARD_MM = 220;
const uint32_t REVERSE_MS = 400;
const uint32_t SHORT_TURN_MS = 350;
const uint32_t ESCAPE_TURN_MS = 800;
const int SHORT_TURN_LIMIT = 2;
const uint32_t RESET_TURNS_MS = 1000;
const uint32_t PACKET_TIMEOUT = 150;
const uint32_t SCAN_TIMEOUT = 400;

enum Direction { FRONT, LEFT, RIGHT, REAR, DIRECTION_COUNT };
const int centerAngle[] = {180, 90, 270, 0};
const int SECTOR_BIN_DEG = 5;
const int SECTOR_BINS = 70 / SECTOR_BIN_DEG;
const int MIN_MEASURED_BINS = 8;
const int MAX_EMPTY_BINS_IN_ROW = 2;

struct Sector {
    int closest = 0;
    int sum = 0;
    int count = 0;
    bool measured[SECTOR_BINS] = {false};
};

Sector currentScan[DIRECTION_COUNT];
Sector completedScan[DIRECTION_COUNT];
int currentClosest = 0;
int completedClosest = 0;
float previousAngle = -1.0f;
bool scanning = false;
uint32_t scanStartedMs = 0;
uint32_t lastScanMs = 0;
uint32_t lastPacketMs = 0;

enum Motion { STOP, FORWARD, TURN, REVERSE, WAIT_ESCAPE_TURN, ESCAPE_TURN };
const char *motionName[] = {"STOP", "FORWARD", "TURN", "REVERSE", "WAIT_TURN", "ESCAPE_TURN"};
Motion motion = STOP;
uint32_t motionStartedMs = 0;
bool turnLeft = false;
int turnCount = 0;
int appliedPwm = 0;

const int PACKET_SIZE = 47;
uint8_t packet[PACKET_SIZE];

void setMotion(Motion next, uint32_t now);

void setDrive(int leftPwm, int rightPwm) {
    for (int i = 0; i < 8; i++) {
        analogWrite(motorPins[i], 0);
    }

    for (int i = 0; i < 4; i++) {
        int pwm = (i % 2 == 0) ? rightPwm : leftPwm;
        if (reverseMotor[i]) pwm = -pwm;
        if (pwm > 0) analogWrite(motorPins[2 * i], pwm);
        if (pwm < 0) analogWrite(motorPins[2 * i + 1], -pwm);
    }
}
void applyPwm(int pwm) {
    if (motion == FORWARD) {
        setDrive(pwm, pwm);
    } else if (motion == REVERSE) {
        setDrive(-pwm, -pwm);
    } else if (motion == TURN || motion == ESCAPE_TURN) {
        int leftPwm = turnLeft ? -pwm : pwm;
        setDrive(leftPwm, -leftPwm);
    } else {
        setDrive(0, 0);
    }
    appliedPwm = pwm;
}

void setMotion(Motion next, uint32_t now) {
    if (motion == next) return;
    motion = next;
    motionStartedMs = now;
    applyPwm(next == STOP || next == WAIT_ESCAPE_TURN ? 0 : START_PWM);
    Serial.printf("%s pwm=%d\n", motionName[motion], appliedPwm);
}

bool hasDistance(int direction) {
    // 거리값이 충분하고 연속해서 비어 있는 구간이 작을 때 사용한다.
    int measuredBins = 0;
    int emptyInRow = 0;
    for (int i = 0; i < SECTOR_BINS; i++) {
        if (completedScan[direction].measured[i]) {
            measuredBins++;
            emptyInRow = 0;
        } else if (++emptyInRow > MAX_EMPTY_BINS_IN_ROW) {
            return false;
        }
    }
    return measuredBins >= MIN_MEASURED_BINS;
}

bool canTurn() {
    for (int d = 0; d < DIRECTION_COUNT; d++) {
        if (!hasDistance(d)) return false;
    }
    return completedClosest > TURN_GUARD_MM;
}

void chooseTurnDirection() {
    int leftAvg = completedScan[LEFT].sum / completedScan[LEFT].count;
    int rightAvg = completedScan[RIGHT].sum / completedScan[RIGHT].count;
    if (abs(leftAvg - rightAvg) < 100) {
        turnLeft = !turnLeft;
    } else {
        turnLeft = leftAvg > rightAvg;
    }
}

// 한 바퀴를 다 읽은 시점에만 결과를 교체한다. 다음 바퀴에서 아직 읽지 않은 방향이 섞이지 않게 한다.
void finishScan(uint32_t now) {
    for (int d = 0; d < DIRECTION_COUNT; d++) {
        completedScan[d] = currentScan[d];
    }
    completedClosest = currentClosest;
    lastScanMs = now;

    if (motion == FORWARD) {
        if (!hasDistance(FRONT) || completedScan[FRONT].closest <= STOP_MM) {
            setMotion(STOP, now);
        }
        return;
    }
    if (motion == REVERSE) {
        if (!hasDistance(REAR) || completedScan[REAR].closest <= STOP_MM) {
            setMotion(WAIT_ESCAPE_TURN, now);
        }
        return;
    }
    if (motion == TURN || motion == ESCAPE_TURN) {
        if (!canTurn()) setMotion(STOP, now);
        return;
    }

    // 멈춘 뒤 시작한 새 스캔으로 다음 동작을 정한다.
    if (now - scanStartedMs >= now - motionStartedMs) return;

    if (motion == WAIT_ESCAPE_TURN) {
        if (canTurn()) {
            chooseTurnDirection();
            setMotion(ESCAPE_TURN, now);
        }
        return;
    }

    if (!hasDistance(FRONT)) return;
    if (completedScan[FRONT].closest > CLEAR_MM) {
        setMotion(FORWARD, now);
    } else if (turnCount >= SHORT_TURN_LIMIT || !canTurn()) {
        if (hasDistance(REAR) && completedScan[REAR].closest > CLEAR_MM) {
            turnCount = 0;
            setMotion(REVERSE, now);
        }
    } else {
        chooseTurnDirection();
        turnCount++;
        setMotion(TURN, now);
    }
}

void processPoint(float angle, int distance, uint32_t now) {
    // 360도에서 0도로 넘어오면 한 바퀴가 끝난다.
    if (previousAngle > 300.0f && angle < 60.0f) {
        if (scanning) finishScan(now);
        for (int d = 0; d < DIRECTION_COUNT; d++) {
            currentScan[d] = Sector();
        }
        currentClosest = 0;
        scanning = true;
        scanStartedMs = now;
    }
    previousAngle = angle;

    if (!scanning || distance == 0 || distance > 12000) return;
    if (currentClosest == 0 || distance < currentClosest) currentClosest = distance;

    for (int d = 0; d < DIRECTION_COUNT; d++) {
        float offset = angle - centerAngle[d];
        if (offset > 180.0f) offset -= 360.0f;
        if (offset < -180.0f) offset += 360.0f;
        if (offset < -35.0f || offset > 35.0f) continue;

        int bin = int((offset + 35.0f) / SECTOR_BIN_DEG);
        if (bin == SECTOR_BINS) bin--;
        Sector &sector = currentScan[d];
        sector.measured[bin] = true;
        sector.sum += distance;
        sector.count++;
        if (sector.closest == 0 || distance < sector.closest) {
            sector.closest = distance;
        }

        // 가까운 장애물은 한 바퀴가 끝나기 전에 바로 확인한다.
        if (motion == FORWARD && d == FRONT && distance <= STOP_MM) {
            setMotion(STOP, now);
        }
        if (motion == REVERSE && d == REAR && distance <= STOP_MM) {
            setMotion(WAIT_ESCAPE_TURN, now);
        }
        break;
    }

    if ((motion == TURN || motion == ESCAPE_TURN) && distance <= TURN_GUARD_MM) {
        setMotion(STOP, now);
    }
}

uint16_t readUInt16(int index) {
    return uint16_t(packet[index] | (uint16_t(packet[index + 1]) << 8));
}

// UART 바이트에서 패킷 시작 위치를 찾는다. 잘못된 데이터를 새 거리로 인정하면 통신이 끊겨도 계속 움직일 수 있다.
bool readPacket() {
    if (Serial2.available() < PACKET_SIZE) return false;
    if (Serial2.read() != 0x54 || Serial2.peek() != 0x2C) return false;

    packet[0] = 0x54;
    for (int i = 1; i < PACKET_SIZE; i++) {
        packet[i] = uint8_t(Serial2.read());
    }

    uint8_t crc = 0;
    for (int i = 0; i < PACKET_SIZE - 1; i++) {
        crc ^= packet[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = uint8_t((crc & 0x80) ? (crc << 1) ^ 0x4D : crc << 1);
        }
    }
    return crc == packet[PACKET_SIZE - 1];
}

void processPacket(uint32_t now) {
    float start = readUInt16(4) / 100.0f;
    float end = readUInt16(42) / 100.0f;
    if (start >= 360.0f || end >= 360.0f) return;
    if (end < start) end += 360.0f;
    if (end <= start || end - start > 30.0f) return;

    lastPacketMs = now;
    float step = (end - start) / 11.0f;
    for (int i = 0; i < 12; i++) {
        float angle = start + step * i;
        if (angle >= 360.0f) angle -= 360.0f;
        processPoint(angle, readUInt16(6 + 3 * i), now);
    }
}

// 회피 시간을 millis()로 비교하면 후진·회전 도중에도 loop()에서 UART 데이터를 계속 받을 수 있다.
void updateMotion(uint32_t now) {
    if (now - lastPacketMs >= PACKET_TIMEOUT ||
        (scanning && now - scanStartedMs >= SCAN_TIMEOUT)) {
        setMotion(STOP, now);
        scanning = false;
        previousAngle = -1.0f;
        return;
    }
    if (motion != STOP && now - lastScanMs >= SCAN_TIMEOUT) {
        setMotion(STOP, now);
        return;
    }

    uint32_t elapsed = now - motionStartedMs;
    if (motion == REVERSE && elapsed >= REVERSE_MS) {
        setMotion(WAIT_ESCAPE_TURN, now);
    } else if ((motion == TURN && elapsed >= SHORT_TURN_MS) ||
               (motion == ESCAPE_TURN && elapsed >= ESCAPE_TURN_MS)) {
        setMotion(STOP, now);
    } else if (appliedPwm == START_PWM && elapsed >= START_PWM_MS) {
        if (motion == FORWARD) applyPwm(DRIVE_PWM);
        if (motion == REVERSE) applyPwm(REVERSE_PWM);
        if (motion == TURN || motion == ESCAPE_TURN) applyPwm(TURN_PWM);
    }
    if (motion == FORWARD && elapsed >= RESET_TURNS_MS) turnCount = 0;
}

void printStatus(uint32_t now) {
    static uint32_t lastPrintMs = 0;
    if (now - lastPrintMs < 500) return;
    lastPrintMs = now;

    if (now - lastPacketMs >= PACKET_TIMEOUT) {
        Serial.println("STOP | NO_LIDAR");
    } else if (now - lastScanMs >= SCAN_TIMEOUT || !scanning) {
        Serial.println("STOP | WAITING_FOR_SCAN");
    } else {
        Serial.printf("%s pwm=%d | F=%d L=%d R=%d B=%d mm | turns=%d\n",
                      motionName[motion], appliedPwm,
                      hasDistance(FRONT) ? completedScan[FRONT].closest : -1,
                      hasDistance(LEFT) ? completedScan[LEFT].closest : -1,
                      hasDistance(RIGHT) ? completedScan[RIGHT].closest : -1,
                      hasDistance(REAR) ? completedScan[REAR].closest : -1,
                      turnCount);
    }
}

void setup() {
    for (int i = 0; i < 8; i++) {
        pinMode(motorPins[i], OUTPUT);
        digitalWrite(motorPins[i], LOW);
    }
    Serial.begin(115200);
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, 17);  // GPIO17은 비워 둔다.
    Serial.println("STOP | project1_demo5");
}

void loop() {
    uint32_t now = millis();
    updateMotion(now);
    if (readPacket()) processPacket(now);
    printStatus(now);
}
