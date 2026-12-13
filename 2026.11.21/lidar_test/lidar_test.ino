#include <Arduino.h>

const int LIDAR_RX = 16;
const size_t PACKET_SIZE = 47;
uint8_t packet[PACKET_SIZE];
size_t bytesRead = 0;
uint16_t distances[360] = {};
uint16_t completedDistances[360] = {};
int nextPrint = 361;
float previousAngle = -1.0f;
bool scanStarted = false;

uint16_t readUInt16(size_t index) {
    // UART 패킷에서는 하위 바이트가 먼저 온다. IMU의 I²C 레지스터 순서와 반대다.
    return uint16_t(packet[index] | (uint16_t(packet[index + 1]) << 8));
}

uint8_t packetCrc() {
    uint8_t crc = 0;
    for (size_t i = 0; i < PACKET_SIZE - 1; i++) {
        crc ^= packet[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = uint8_t((crc & 0x80) ? (crc << 1) ^ 0x4D : crc << 1);
        }
    }
    return crc;
}

void printNextDistance() {
    if (nextPrint > 360) return;

    char line[32];
    int length;
    if (nextPrint == 360) {
        length = snprintf(line, sizeof(line), "----------------\n");
    } else {
        length = snprintf(line, sizeof(line), "%d deg : %u mm\n",
                          nextPrint, unsigned(completedDistances[nextPrint]));
    }
    if (Serial.availableForWrite() >= length) {
        Serial.write(reinterpret_cast<const uint8_t *>(line), length);
        nextPrint++;
    }
}

void processPacket() {
    const float start = readUInt16(4) / 100.0f;
    float end = readUInt16(42) / 100.0f;
    if (start >= 360.0f || end >= 360.0f) return;
    if (end < start) end += 360.0f;
    if (end <= start || end - start > 30.0f) return;

    // 첫 점과 마지막 점을 포함한 12점 사이에는 11개 간격이 있다. 359°에서 1°까지는 2° 차이다.
    const float step = (end - start) / 11.0f;
    for (int i = 0; i < 12; i++) {
        float angle = start + step * i;
        if (angle >= 360.0f) angle -= 360.0f;

        // 한 바퀴가 끝날 때만 출력하고 이전 바퀴의 거리값은 비운다.
        if (previousAngle > 300.0f && angle < 60.0f) {
            // 시리얼 출력이 끝났을 때 새 스캔을 복사한다.
            if (scanStarted && nextPrint > 360) {
                memcpy(completedDistances, distances, sizeof(distances));
                nextPrint = 0;
            }
            for (uint16_t &distance : distances) distance = 0;
            scanStarted = true;
        }
        previousAngle = angle;

        const uint16_t distance = readUInt16(6 + 3 * i);
        if (scanStarted && distance != 0) {
            const int degree = int(angle + 0.5f) % 360;
            distances[degree] = distance;
        }
    }
}

void setup() {
    Serial.begin(115200);
    Serial2.setRxBufferSize(4096);
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, -1);
}

void loop() {
    while (Serial2.available() > 0) {
        const uint8_t value = uint8_t(Serial2.read());
        if (bytesRead == 0 && value != 0x54) continue;
        if (bytesRead == 1 && value != 0x2C) {
            bytesRead = value == 0x54 ? 1 : 0;
            continue;
        }

        packet[bytesRead++] = value;
        if (bytesRead == PACKET_SIZE) {
            bytesRead = 0;
            // 손상된 패킷의 거리를 스캔에 섞지 않도록 앞 46바이트로 계산한 CRC를 마지막 바이트와 비교한다.
            if (packetCrc() == packet[PACKET_SIZE - 1]) processPacket();
        }
    }
    printNextDistance();
}
